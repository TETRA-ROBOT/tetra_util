"""One camera frame -> step / drop-off obstacle points for Nav2 (no ROS imports, unit tested).

drop_node.py only does the ROS plumbing (TF, messages); everything that decides what becomes an
obstacle is here so it can be tested with ray-cast clouds and frame sequences.
"""

import math
from dataclasses import dataclass
from typing import Callable, Optional, Tuple

import numpy as np

from tetra_drop_detection.edge_memory import EdgeMemory
from tetra_drop_detection.ground_plane import (
    PlaneFit, fit_ground_plane, nominal_plane, transform_points, voxel_centroids,
)
from tetra_drop_detection.step_edges import CameraView, Intrinsics, StepParams, detect_steps

Pose = Tuple[np.ndarray, np.ndarray]  # rotation (3, 3), translation (3,)
MAX_FIT_POINTS = 3000  # RANSAC cost bound (same as the Husky slope guard)


@dataclass(frozen=True)
class DetectorConfig:
    """Frame preprocessing, ground plane and memory settings (thresholds are in StepParams)."""

    floor_z: float = 0.0            # floor in the base frame (base_footprint: 0)
    voxel: float = 0.05             # one point per voxel: the Husky tuning used a 5 cm voxel cloud
    fit_max_range: float = 2.0      # ground fit: horizontal range from the camera ...
    fit_half_width: float = 0.6     # ... |y| in the base frame ...
    fit_band: float = 0.15          # ... and |z - floor_z| (indoor floors; a step top is outside)
    max_tilt_deg: float = 10.0      # steeper "floors" are boxes or ramps, not the floor under the robot
    max_floor_offset: float = 0.05  # a fit this far from the nominal floor at the camera is a box top
    recheck_margin: float = 0.30    # see in_view()
    mark_spread: float = 0.025      # each remembered 10 cm mark is published as 4 points this far apart


class DropDetector:
    """Detection + odom memory for one camera; feed frames with process()."""

    def __init__(self, config: DetectorConfig, params: StepParams, memory: EdgeMemory,
                 intrinsics: Intrinsics, rng_seed: int = 0) -> None:
        self.config, self.params, self.memory = config, params, memory
        self.intrinsics = intrinsics
        self.rng = np.random.default_rng(rng_seed)

    def ground_plane(self, points: np.ndarray, camera: np.ndarray) -> PlaneFit:
        """RANSAC floor ahead of the camera; the nominal floor when the fit is missing or implausible."""
        cfg = self.config
        nominal = nominal_plane(cfg.floor_z)
        ranges = np.hypot(points[:, 0] - camera[0], points[:, 1] - camera[1])
        box = points[(ranges <= cfg.fit_max_range) & (np.abs(points[:, 1]) <= cfg.fit_half_width)
                     & (np.abs(points[:, 2] - cfg.floor_z) <= cfg.fit_band)]
        if box.shape[0] > MAX_FIT_POINTS:
            box = box[self.rng.choice(box.shape[0], MAX_FIT_POINTS, replace=False)]
        fit = fit_ground_plane(box, max_tilt_deg=cfg.max_tilt_deg, rng=self.rng)
        if fit is None:
            return nominal
        under_camera = -(fit.normal[0] * camera[0] + fit.normal[1] * camera[1] + fit.offset) / fit.normal[2]
        return fit if abs(under_camera - cfg.floor_z) <= cfg.max_floor_offset else nominal

    def preprocess(self, optical_points: np.ndarray, mount: Pose) -> np.ndarray:
        """Optical-frame cloud -> base-frame voxel cloud within max_depth (the view test assumes that limit)."""
        depth = optical_points[:, 2]
        kept = optical_points[np.isfinite(optical_points).all(axis=1) & (depth > 0.0)
                              & (depth <= self.params.max_depth)]
        return voxel_centroids(transform_points(kept, mount[0], mount[1]), self.config.voxel)

    def process(self, optical_points: np.ndarray, mount: Pose, odom_from_base: Optional[Pose],
                now: float) -> np.ndarray:
        """Obstacle points (base frame, (N, 3)) for one frame: this frame's marks merged with the memory.

        Args:
            optical_points: the camera cloud in its own (optical) frame.
            mount: base <- camera optical frame.
            odom_from_base: odom <- base at the frame time; None = no memory (this frame only).
        """
        points = self.preprocess(optical_points, mount)
        camera = np.asarray(mount[1], dtype=np.float64)
        plane = self.ground_plane(points, camera)
        marks, ground_xy = detect_steps(points, plane, mount[0], camera, self.params, self.intrinsics)
        if odom_from_base is None:
            return self.spread(marks)
        rotation, translation = odom_from_base
        ground = np.column_stack([ground_xy, np.zeros(len(ground_xy))]) if len(ground_xy) else np.zeros((0, 3))
        in_view = self.in_view(points, plane, mount, odom_from_base)
        remembered = self.memory.update(
            transform_points(marks, rotation, translation), transform_points(ground, rotation, translation)[:, :2],
            translation[:2], in_view, now)
        return self.spread(transform_points(remembered, rotation.T, -rotation.T @ translation))

    def in_view(self, points: np.ndarray, plane: PlaneFit, mount: Pose,
                odom_from_base: Pose) -> Callable[[np.ndarray], np.ndarray]:
        """odom (x, y) -> could this frame have detected a mark there again.

        Only then may the memory forget a mark that was not detected again. Inside the image is not
        enough: an edge is only found with floor in front of it, so the nearest recheck_margin of the
        visible floor counts as blind too. Otherwise marks behind an edge that is close to the blind zone
        (robot stopped in front of it) could be forgotten after memory_s while the empty stretch behind
        it is still in the image (ray-cast sequence: 84 of 108 marks left after 4 s without the margin,
        100-108 with it). The nearest visible floor is measured in this frame: an obstacle or the
        robot's own pitch moves it.
        """
        camera = np.asarray(mount[1], dtype=np.float64)
        heights = points @ plane.normal + plane.offset
        floor = points[np.abs(heights) <= self.params.ground_band]
        if floor.shape[0] == 0:
            return lambda xy: np.zeros(len(xy), dtype=bool)
        near = float(np.hypot(floor[:, 0] - camera[0], floor[:, 1] - camera[1]).min()) + self.config.recheck_margin
        view = CameraView.from_intrinsics(mount[0], camera, self.intrinsics, self.params)
        rotation, translation = odom_from_base

        def check(xy_odom: np.ndarray) -> np.ndarray:
            base = transform_points(np.column_stack([xy_odom, np.zeros(len(xy_odom))]),
                                    rotation.T, -rotation.T @ translation)
            normal = plane.normal
            base[:, 2] = -(base[:, 0] * normal[0] + base[:, 1] * normal[1] + plane.offset) / normal[2]
            ranges = np.hypot(base[:, 0] - camera[0], base[:, 1] - camera[1])
            return view.sees(base) & (ranges >= near) & (ranges <= self.params.max_range)
        return check

    def spread(self, marks: np.ndarray) -> np.ndarray:
        """4 points per mark: collision_monitor polygons need min_points (H·MH 6) and a 30 cm step is 3 marks."""
        if marks.shape[0] == 0:
            return np.zeros((0, 3))
        d = self.config.mark_spread
        offsets = np.array([[d, d, 0.0], [d, -d, 0.0], [-d, d, 0.0], [-d, -d, 0.0]])
        return (marks[:, None, :] + offsets[None, :, :]).reshape(-1, 3)


def camera_height_ok(mount: Pose, floor_z: float, minimum: float = 0.1) -> bool:
    """The drop-off geometry divides by the camera height; a mount near the floor is a TF error."""
    return math.isfinite(float(mount[1][2])) and float(mount[1][2]) - floor_z >= minimum

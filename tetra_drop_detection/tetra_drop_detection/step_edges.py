"""Steps up and drop-offs (curbs, stairs, cliffs) from the front depth cloud (no ROS imports).

Shared by the Husky front_obstacles node and the TETRA drop_detector (moved from tetra_husky 2026-12-09).
The thresholds below were tuned on the Husky (camera 0.29 m above the floor, 10 deg down); the TETRA
node overrides the camera-specific ones (see drop_node.py).

The rock detector (ground_obstacles.py) only looks above the fitted ground and needs 15 cm, and the
slope guard only notices a missing ground plane when nothing of the box ahead is left. A 15 cm stair
step, up or down, must stop the robot (requirement 2026-12-09), so two local checks are added:

1. Step up (and visible step down): the ground surface is gridded in surface_cell cells, each
   cell's height being its highest point above the fitted plane (the highest point, not the
   median: a cell straddling the edge then shows the whole step instead of half of it). Adjacent
   cells (8-neighbourhood) whose heights differ by >= max_step_height are a step; the cell further
   from the plane is marked. Comparing neighbours, not the absolute height, keeps ramps drivable:
   a 15 deg ramp rises <= 3.8 cm to the next cell (+ up to 5 cm of voxel rounding), a step all at
   once. Two cells apart the rounding pushed a 15 deg ramp over 10 cm in the unit test.

2. Drop-off: an edge hides the lower ground behind it, so along the camera ray the ground stops
   and an empty stretch follows. With the camera H above the ground, an edge at horizontal range d
   and an empty stretch L, the drop is H * L / d. A drop >= max_step_height is marked on the empty
   cells behind the edge. Decimated depth rows thin out with range (spacing ~ d^2 * ray_angle_step
   / H, ~0.2 m at 2.5 m), so L must also be gap_factor times that spacing; otherwise every far
   floor row would look like an edge. The march stops where the spot leaves the camera image (or
   its max depth): the camera is pitched down, so an image column is not a fixed bearing on the
   ground and a bearing march from a side-column ground point soon runs out of the image. That
   unseen stretch looked like a drop-off on every frame of the first real-camera test.
   An empty stretch alone is not enough either: the glossy warehouse floor returns no depth under
   ceiling-light reflections and at grazing angles (radial holes from ~1.5 m, 2026-12-09). So a
   drop-off also needs evidence: the stretch ends on lower ground (>= lower_ground_depth below the
   plane: a 15 cm step down shows its lower floor at ~1.5x the edge range), or the stretch runs out
   of the view (a deep cliff hides its bottom) while the edge is within cliff_range, where the floor
   returns stay dense even on that floor. That floor also mirrors light into points 5-13 cm "below"
   it, which passed for lower ground. So the lower ground must also match the shadow geometry (the
   drop H * L / d predicts its depth, within lower_ground_tolerance) and continue for
   lower_ground_support voxels, and a drop-off edge must be min_edge_cells (~0.3 m) wide: reflection
   holes are narrow radial streaks, stair edges and cliffs are wide. Narrower holes are missed.

Both checks only run within max_range (D455 noise grows with range); edge_memory.EdgeMemory keeps
marks that leave the camera view (the ~0.75 m blind zone ahead) so collision_monitor still stops there.
"""

import math
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

import numpy as np

from tetra_drop_detection.ground_plane import PlaneFit, label_components

Cell = Tuple[int, int]
Intrinsics = Tuple[float, float, float, float, int, int]  # fx, fy, cx, cy, width, height
# D455 depth 640x480 on this Husky (camera_info 2026-12-09), until the node has received camera_info
D455_640X480: Intrinsics = (387.523, 387.523, 322.173, 243.244, 640, 480)


@dataclass(frozen=True)
class StepParams:
    """Thresholds of the step / drop-off detector (see the module docstring)."""

    # 10 cm: a 15 cm step must stop the robot; the margin covers cells that straddle the edge
    max_step_height: float = 0.10
    surface_cell: float = 0.10
    neighbor_cells: int = 1
    min_cell_points: int = 2
    surface_max_height: float = 0.5   # higher points are walls / people (other detectors)
    ground_band: float = 0.06         # |height| of a cell that counts as ground before an edge
    max_range: float = 2.5            # edges farther away are left for later frames
    max_depth: float = 2.95           # optical z; point_cloud_xyz max_depth 3.0 m
    voxel: float = 0.05               # cloud voxel = occupancy grid of the empty-stretch march
    march_step: float = 0.02
    ray_angle_step: float = 0.0105    # decimation 4 / fy 387 px
    gap_factor: float = 2.5
    min_gap: float = 0.15
    view_margin: float = 0.02         # image bounds (tan units) shrink by this (~2 decimated pixels)
    mark_depth: float = 0.30          # marked stretch behind a drop-off edge
    lower_ground_depth: float = 0.05  # the stretch must end this far below the plane ...
    cliff_range: float = 1.3          # ... or run out of the view with the edge this close to the camera
    lower_ground_tolerance: float = 0.05  # + 30 % of the predicted drop
    lower_ground_support: int = 2     # lower voxels within lower_ground_window behind the gap
    lower_ground_window: float = 0.15
    min_edge_cells: int = 3           # connected drop-off edge cells (surface_cell each)
    mark_height: float = 0.05         # marks sit this far above the ground (inside costmap limits)


def _heights(points: np.ndarray, plane: PlaneFit) -> np.ndarray:
    return points @ plane.normal + plane.offset


def _ground_z(xy: np.ndarray, plane: PlaneFit) -> np.ndarray:
    """z of the plane under each (x, y)."""
    normal = plane.normal
    return -(xy[:, 0] * normal[0] + xy[:, 1] * normal[1] + plane.offset) / normal[2]


def _marks(xy: np.ndarray, plane: PlaneFit, params: StepParams) -> np.ndarray:
    if xy.shape[0] == 0:
        return np.zeros((0, 3))
    return np.column_stack([xy, _ground_z(xy, plane) + params.mark_height])


def surface_cells(points: np.ndarray, heights: np.ndarray, params: StepParams) -> Dict[Cell, float]:
    """Highest point above the plane per surface cell with enough points."""
    keep = heights <= params.surface_max_height
    cells = np.floor(points[keep, :2] / params.surface_cell).astype(np.int64)
    if cells.shape[0] == 0:
        return {}
    unique, inverse, counts = np.unique(cells, axis=0, return_inverse=True, return_counts=True)
    inverse = inverse.reshape(-1)
    order = np.argsort(inverse, kind='stable')
    split = np.split(heights[keep][order], np.cumsum(counts)[:-1])
    return {(int(c[0]), int(c[1])): float(np.max(h))
            for c, h, n in zip(unique, split, counts) if n >= params.min_cell_points}


def step_cells(surface: Dict[Cell, float], params: StepParams) -> List[Cell]:
    """Cells on the far side (from the plane) of a height jump >= max_step_height."""
    radius = params.neighbor_cells
    marked = set()
    for (cx, cy), height in surface.items():
        for dx in range(0, radius + 1):
            for dy in range(-radius, radius + 1):
                if dx == 0 and dy <= 0:
                    continue  # each pair once
                other = surface.get((cx + dx, cy + dy))
                if other is None or abs(other - height) < params.max_step_height:
                    continue
                marked.add((cx, cy) if abs(height) > abs(other) else (cx + dx, cy + dy))
    return sorted(marked)


@dataclass(frozen=True)
class CameraView:
    """Where the camera looks: base_link <- optical rotation, position and the image bounds.

    The bounds come from the intrinsics, not from the frame's points: behind a cliff there are no
    points, and bounds taken from the data ended the view at the edge and hid every cliff.
    """

    rotation: np.ndarray
    position: np.ndarray
    tan_x: Tuple[float, float]
    tan_y: Tuple[float, float]
    max_depth: float

    @classmethod
    def from_intrinsics(cls, rotation: np.ndarray, position: np.ndarray, intrinsics: 'Intrinsics',
                        params: StepParams) -> 'CameraView':
        fx, fy, cx, cy, width, height = intrinsics
        margin = params.view_margin
        return cls(rotation, position, (-cx / fx + margin, (width - cx) / fx - margin),
                   (-cy / fy + margin, (height - cy) / fy - margin), params.max_depth)

    def sees(self, points: np.ndarray) -> np.ndarray:
        """Per base_link point: inside the image and depth range."""
        optical = (points - self.position) @ self.rotation
        depth = optical[:, 2]
        safe = np.maximum(depth, 1e-6)
        tx, ty = optical[:, 0] / safe, optical[:, 1] / safe
        return ((depth > 0.0) & (depth <= self.max_depth) & (tx >= self.tan_x[0]) & (tx <= self.tan_x[1])
                & (ty >= self.tan_y[0]) & (ty <= self.tan_y[1]))


def drop_off_marks(points: np.ndarray, heights: np.ndarray, view: CameraView, plane: PlaneFit,
                   camera_height: float, params: StepParams) -> np.ndarray:
    """(x, y) marks behind ground edges whose shadow means a drop >= max_step_height."""
    if points.shape[0] == 0 or camera_height <= 0.05:
        return np.zeros((0, 2))
    camera = view.position
    # lowest height above the plane per occupied voxel column: is the far end of a gap lower ground
    lowest: Dict[Cell, float] = {}
    for cell, height in zip(map(tuple, np.floor(points[:, :2] / params.voxel).astype(np.int64).tolist()),
                            heights.tolist()):
        if height < lowest.get(cell, math.inf):
            lowest[cell] = height
    offset = points[:, :2] - camera[:2]
    ranges = np.hypot(offset[:, 0], offset[:, 1])
    bearings = np.arctan2(offset[:, 1], offset[:, 0])

    # the farthest ground point of each surface cell is where the ground may end
    index = np.flatnonzero((np.abs(heights) <= params.ground_band) & (ranges <= params.max_range))
    if index.size == 0:
        return np.zeros((0, 2))
    cells = np.floor(points[index, :2] / params.surface_cell).astype(np.int64)
    farthest: Dict[Cell, int] = {}
    for i, cell in zip(index.tolist(), map(tuple, cells.tolist())):
        if cell not in farthest or ranges[i] > ranges[farthest[cell]]:
            farthest[cell] = i

    edges: Dict[Cell, np.ndarray] = {}
    for cell, i in farthest.items():
        start, direction = ranges[i], np.array([math.cos(bearings[i]), math.sin(bearings[i])])
        gap, lower = _empty_stretch(view, plane, direction, start, lowest, params)
        if _is_drop_off(start, gap, lower, camera_height, params):
            along = np.arange(params.voxel, min(gap, params.mark_depth) + 1e-9, params.voxel)
            edges[cell] = camera[:2] + np.outer(start + along, direction)
    return _wide_edges(edges, params)


def _is_drop_off(start: float, gap: float, lower: Optional[List[float]], camera_height: float,
                 params: StepParams) -> bool:
    """Does an empty stretch of length gap behind ground at range start mean a drop >= max_step_height."""
    spacing = start * start * params.ray_angle_step / camera_height
    if gap < max(params.min_gap, params.gap_factor * spacing):
        return False  # thinning floor rows
    predicted_drop = camera_height * gap / start
    if predicted_drop < params.max_step_height:
        return False
    if lower is None:
        return start <= params.cliff_range  # out of view: a deep cliff only when close
    tolerance = params.lower_ground_tolerance + 0.3 * predicted_drop
    matching = [h for h in lower if abs(-h - predicted_drop) <= tolerance and h <= -params.lower_ground_depth]
    return len(matching) >= params.lower_ground_support


def _wide_edges(edges: Dict[Cell, np.ndarray], params: StepParams) -> np.ndarray:
    """Marks of drop-off edges at least min_edge_cells wide (reflection holes are narrow)."""
    if not edges:
        return np.zeros((0, 2))
    cells = np.array(list(edges), dtype=np.int64)
    labels = label_components(cells, 1)
    keep = [cell for cell, label in zip(edges, labels.tolist())
            if np.count_nonzero(labels == label) >= params.min_edge_cells]
    return np.vstack([edges[cell] for cell in keep]) if keep else np.zeros((0, 2))


def _empty_stretch(view: CameraView, plane: PlaneFit, direction: np.ndarray, start: float,
                   lowest: Dict[Cell, float], params: StepParams) -> Tuple[float, Optional[List[float]]]:
    """Empty stretch behind start along the ray and what lies right behind it.

    Returns:
        (length, lowest heights above the plane of the occupied voxels within lower_ground_window after
        the stretch), the heights being None when the stretch runs out of the camera view (image bounds
        or max depth) instead.
    """
    origin = view.position[:2]
    distances = np.arange(start + params.march_step, start + 4.0, params.march_step)
    xy = origin + np.outer(distances, direction)
    visible = view.sees(np.column_stack([xy, _ground_z(xy, plane)]))
    leave = (math.floor((origin[0] + start * direction[0]) / params.voxel),
             math.floor((origin[1] + start * direction[1]) / params.voxel))
    gap: Optional[float] = None
    behind: Dict[Cell, float] = {}
    for distance, (x, y), is_visible in zip(distances.tolist(), xy.tolist(), visible.tolist()):
        cell = (math.floor(x / params.voxel), math.floor(y / params.voxel))
        if gap is None:
            if not is_visible:
                return distance - start - params.march_step, None
            if cell != leave and cell in lowest:
                gap = distance - start
        if gap is not None:
            if distance - start - gap > params.lower_ground_window or not is_visible:
                break
            if cell in lowest:
                behind[cell] = lowest[cell]
    if gap is None:
        return float(distances[-1] - start), None
    return gap, list(behind.values())


def detect_steps(points: np.ndarray, plane: PlaneFit, camera_rotation: np.ndarray, camera: np.ndarray,
                 params: StepParams, intrinsics: Intrinsics = D455_640X480) -> Tuple[np.ndarray, np.ndarray]:
    """Step / drop-off marks and the ground cells seen this frame, both base_link.

    Args:
        camera_rotation: base_link <- optical frame rotation; camera: optical origin in base_link.
    Returns:
        (marks (M, 3), ground cell centres (G, 2)): the ground cells let EdgeMemory forget old marks
        where the camera now sees plain ground.
    """
    if points.shape[0] == 0:
        return np.zeros((0, 3)), np.zeros((0, 2))
    heights = _heights(points, plane)
    near = np.hypot(points[:, 0] - camera[0], points[:, 1] - camera[1]) <= params.max_range
    surface = surface_cells(points[near], heights[near], params)
    steps = step_cells(surface, params)
    step_xy = (np.array(steps, dtype=float) + 0.5) * params.surface_cell if steps else np.zeros((0, 2))
    camera_height = float(_heights(camera.reshape(1, 3), plane)[0])
    view = CameraView.from_intrinsics(camera_rotation, camera, intrinsics, params)
    drop_xy = drop_off_marks(points, heights, view, plane, camera_height, params)
    marks = _marks(np.vstack([step_xy, drop_xy]), plane, params)
    flat = [cell for cell, height in surface.items() if abs(height) <= params.ground_band]
    ground_xy = (np.array(flat, dtype=float) + 0.5) * params.surface_cell if flat else np.zeros((0, 2))
    return marks, ground_xy

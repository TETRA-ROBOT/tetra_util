"""DropDetector frame sequences: a robot (H and S mounts) driving towards edges, memory in odom (plain pytest)."""

import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from tetra_drop_detection.edge_memory import EdgeMemory  # noqa: E402
from tetra_drop_detection.pipeline import DetectorConfig, DropDetector  # noqa: E402
from tetra_drop_detection.raycast import D455_DECIMATED, cast, optical_rotation, to_optical  # noqa: E402
from tetra_drop_detection.step_edges import StepParams  # noqa: E402

# camera (base_footprint), footprint front, collision_monitor forward_fast stop polygon front (navigation_<model>.yaml)
MOUNTS = {
    'h': (np.array([0.397, 0.0, 0.195]), 0.434, 1.15),
    's': (np.array([0.1347, 0.0, 0.2344]), 0.1675, 0.87),
}
ROTATION = optical_rotation(0.0)
FRAME_S = 1.0 / 15.0
STOP_DISTANCE_1MS = 0.60  # worst-case stop at 1 m/s (MH formula in navigation_s.yaml, assumed for the H too)


def detector() -> DropDetector:
    return DropDetector(DetectorConfig(), StepParams(max_depth=2.95, lower_ground_window=0.30), EdgeMemory(),
                        D455_DECIMATED)


def frame(terrain_odom, robot_x: float, model: str = 'h') -> np.ndarray:
    """Optical cloud seen by a robot at (robot_x, 0) heading +x in odom."""
    camera = MOUNTS[model][0]

    def terrain_base(x, y):
        return terrain_odom(x + robot_x, y)
    return to_optical(cast(terrain_base, camera, ROTATION, max_depth=2.95), camera, ROTATION)


def odom_at(robot_x: float):
    return np.eye(3), np.array([robot_x, 0.0, 0.0])


def ahead(points: np.ndarray, x_high: float, model: str = 'h') -> int:
    """Obstacle points between the robot front and x_high, within the robot width."""
    front = MOUNTS[model][1]
    inside = (points[:, 0] >= front) & (points[:, 0] <= x_high) & (np.abs(points[:, 1]) <= 0.45)
    return int(inside.sum())


def drive(det: DropDetector, terrain, positions, start_time: float = 0.0, model: str = 'h'):
    out, now = [], start_time
    mount = (ROTATION, MOUNTS[model][0])
    for x in positions:
        out.append(det.process(frame(terrain, x, model), mount, odom_at(x), now))
        now += FRAME_S
    return out, now


def first_marked_edge_distance(model: str, terrain, edge: float) -> float:
    """Edge distance from base when the first frame puts >= 6 points (stop polygon min_points) ahead."""
    det = detector()
    clouds, _ = drive(det, terrain, np.arange(0.0, edge - 0.6, 0.05), model=model)
    first = next(i for i, points in enumerate(clouds) if ahead(points, 3.0, model) >= 6)
    return edge - first * 0.05


@pytest.mark.parametrize('model', sorted(MOUNTS))
def test_cliff_stays_marked_while_the_robot_waits_in_front_of_it(model: str) -> None:
    """Stopped with the edge in the blind zone: the marks must outlive memory_s (2 s)."""
    edge = 3.0
    stop_reach = MOUNTS[model][2]
    def cliff(x, y): return np.where(x >= edge, -1.0, 0.0)  # noqa: E704
    det = detector()
    approach = np.arange(0.0, edge - 0.80 + 1e-9, 0.05)  # 0.75 m/s at 15 Hz, stop with the edge 0.8 m ahead
    clouds, now = drive(det, cliff, approach, model=model)
    assert ahead(clouds[-1], stop_reach, model) >= 6, 'stop polygon must see the edge'
    waiting, _ = drive(det, cliff, [approach[-1]] * 75, now, model)  # 5 s standing still
    assert all(ahead(points, stop_reach, model) >= 6 for points in waiting)


@pytest.mark.parametrize('model', sorted(MOUNTS))
def test_step_down_is_marked_before_the_stop_polygon_reaches_it(model: str) -> None:
    edge = 3.0
    def drop(x, y): return np.where(x >= edge, -0.15, 0.0)  # noqa: E704
    # first published while the edge is still farther than the fast stop polygon + 1 m/s stopping distance
    assert first_marked_edge_distance(model, drop, edge) >= MOUNTS[model][2] + STOP_DISTANCE_1MS


@pytest.mark.parametrize('model', sorted(MOUNTS))
def test_cliff_and_step_up_are_marked_before_the_stop_polygon(model: str) -> None:
    """The stop polygon must contain marks as soon as the edge enters it (H cliff 1.70 m, S 1.40 m; polygons 1.15 / 0.87)."""
    edge = 3.0
    def cliff(x, y): return np.where(x >= edge, -1.0, 0.0)  # noqa: E704
    def step_up(x, y): return np.where(x >= edge, 0.15, 0.0)  # noqa: E704
    stop_reach = MOUNTS[model][2]
    assert first_marked_edge_distance(model, cliff, edge) >= stop_reach + 0.3
    assert first_marked_edge_distance(model, step_up, edge) >= stop_reach + STOP_DISTANCE_1MS


def test_flat_floor_drive_publishes_nothing() -> None:
    det = detector()
    clouds, _ = drive(det, lambda x, y: np.zeros_like(x), np.arange(0.0, 2.0, 0.1))
    assert all(points.shape[0] == 0 for points in clouds)


def test_marks_are_forgotten_when_the_floor_is_seen_again() -> None:
    """A false mark (e.g. a moved box) disappears once plain floor is seen there."""
    det = detector()
    def box(x, y): return np.where((x >= 2.0) & (x < 2.3) & (np.abs(y) < 0.4), 0.15, 0.0)  # noqa: E704
    clouds, now = drive(det, box, [0.0] * 3)
    assert ahead(clouds[-1], 3.0) >= 6
    clouds, _ = drive(det, lambda x, y: np.zeros_like(x), [0.0] * 3, now)
    assert clouds[-1].shape[0] == 0


def test_without_odometry_only_this_frame_is_published() -> None:
    det = detector()
    def drop(x, y): return np.where(x >= 1.5, -0.15, 0.0)  # noqa: E704
    points = det.process(frame(drop, 0.0), (ROTATION, MOUNTS['h'][0]), None, 0.0)
    assert ahead(points, 3.0) >= 6

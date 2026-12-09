"""DropDetector frame sequences: a robot (H mount) driving towards edges, memory in odom (plain pytest)."""

import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from tetra_drop_detection.edge_memory import EdgeMemory  # noqa: E402
from tetra_drop_detection.pipeline import DetectorConfig, DropDetector  # noqa: E402
from tetra_drop_detection.raycast import D455_DECIMATED, cast, optical_rotation, to_optical  # noqa: E402
from tetra_drop_detection.step_edges import StepParams  # noqa: E402

CAMERA = np.array([0.397, 0.0, 0.195])
ROTATION = optical_rotation(0.0)
MOUNT = (ROTATION, CAMERA)
FRONT = 0.434          # H footprint front (navigation_h.yaml)
STOP_REACH = 1.15      # H collision_monitor forward_fast stop polygon front
FRAME_S = 1.0 / 15.0


def detector() -> DropDetector:
    return DropDetector(DetectorConfig(), StepParams(max_depth=2.95, lower_ground_window=0.30), EdgeMemory(),
                        D455_DECIMATED)


def frame(terrain_odom, robot_x: float) -> np.ndarray:
    """Optical cloud seen by a robot at (robot_x, 0) heading +x in odom."""
    def terrain_base(x, y):
        return terrain_odom(x + robot_x, y)
    return to_optical(cast(terrain_base, CAMERA, ROTATION, max_depth=2.95), CAMERA, ROTATION)


def odom_at(robot_x: float):
    return np.eye(3), np.array([robot_x, 0.0, 0.0])


def ahead(points: np.ndarray, x_high: float) -> int:
    """Obstacle points between the robot front and x_high, within the robot width."""
    inside = (points[:, 0] >= FRONT) & (points[:, 0] <= x_high) & (np.abs(points[:, 1]) <= 0.45)
    return int(inside.sum())


def drive(det: DropDetector, terrain, positions, start_time: float = 0.0):
    out, now = [], start_time
    for x in positions:
        out.append(det.process(frame(terrain, x), MOUNT, odom_at(x), now))
        now += FRAME_S
    return out, now


def test_cliff_stays_marked_while_the_robot_waits_in_front_of_it() -> None:
    """Stopped with the edge in the blind zone: the marks must outlive memory_s (2 s)."""
    edge = 3.0
    def cliff(x, y): return np.where(x >= edge, -1.0, 0.0)  # noqa: E704
    det = detector()
    approach = np.arange(0.0, edge - 0.80 + 1e-9, 0.05)  # 0.75 m/s at 15 Hz, stop with the edge 0.8 m ahead
    clouds, now = drive(det, cliff, approach)
    assert ahead(clouds[-1], STOP_REACH) >= 6, 'stop polygon must see the edge'
    waiting, _ = drive(det, cliff, [approach[-1]] * 75, now)  # 5 s standing still
    assert all(ahead(points, STOP_REACH) >= 6 for points in waiting)


def test_step_down_is_marked_before_the_stop_polygon_reaches_it() -> None:
    edge = 3.0
    def drop(x, y): return np.where(x >= edge, -0.15, 0.0)  # noqa: E704
    det = detector()
    clouds, _ = drive(det, drop, np.arange(0.0, edge - 0.6, 0.05))
    first = next(i for i, points in enumerate(clouds) if ahead(points, 3.0) >= 6)
    robot_x = first * 0.05
    # first published while the edge is still farther than the fast stop polygon + 1 m/s stopping distance
    assert edge - robot_x >= STOP_REACH + 0.6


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
    points = det.process(frame(drop, 0.0), MOUNT, None, 0.0)
    assert ahead(points, 3.0) >= 6

"""Step / drop-off detection on ray-cast clouds of the TETRA front RealSense mounts (plain pytest, no ROS).

Mounts from tetra_description (and the live H TF, 2026-12-09): the D455 depth origin is level, so the
nearest visible floor is ~0.31 m ahead of the camera and the floor is seen at grazing angles.
The cloud is the decimated 160x120 depth (fy 97 px) cut at 2.95 m, voxelised like drop_node does.
"""

import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from tetra_drop_detection.ground_plane import nominal_plane, voxel_centroids  # noqa: E402
from tetra_drop_detection.raycast import D455_DECIMATED, cast, optical_rotation  # noqa: E402
from tetra_drop_detection.step_edges import StepParams, detect_steps  # noqa: E402

# camera1 depth optical origin in base_footprint (URDF camera1_link; H confirmed on the live TF)
MOUNTS = {
    'h': np.array([0.397, 0.0, 0.195]),
    'mh': np.array([0.366, 0.02, 0.203]),
    # S (2026-12-09): base_link 0.1 + camera1_link (0.1347, 0, 0.1344). Not measured on a real S yet
    's': np.array([0.1347, 0.0, 0.2344]),
}
# M is not supported: base_link 0.1005 + camera1_link (0.1749, 0, 0) = 0.10 m above the floor, grazing it at 4-7 deg
# at 1-1.5 m. Noise-free ray-casts pass, but with depth noise one frame misses the 15 cm step up (riser above the camera)
# and real D455 depth at such angles has holes the ray-cast does not model (README model table).
ROTATION = optical_rotation(0.0)
# drop_node.py defaults (the camera-specific ones differ from the Husky)
PARAMS = StepParams(max_depth=2.95, lower_ground_window=0.30)
FLOOR = nominal_plane(0.0)


def flat(x, y):
    return np.zeros_like(x)


def step(height: float, at: float):
    return lambda x, y: np.where(x >= at, height, 0.0)


def block(height: float, at: float, length: float = 0.20):
    return lambda x, y: np.where((x >= at) & (x < at + length), height, 0.0)


def ramp(deg: float, at: float = 1.2):
    return lambda x, y: np.clip(x - at, 0.0, None) * math.tan(math.radians(deg))


def threshold(height: float, at: float = 1.4, length: float = 0.05):
    """Door threshold / cable cover: a thin low bump."""
    return lambda x, y: np.where((x >= at) & (x < at + length), height, 0.0)


def cloud(terrain, camera: np.ndarray, noise: float = 0.0, seed: int = 0) -> np.ndarray:
    points = cast(terrain, camera, ROTATION, D455_DECIMATED, max_depth=2.95)
    if noise > 0.0:
        rays = points - camera
        depth = np.linalg.norm(rays, axis=1)
        # D455 depth error grows ~ with depth^2 (noise * z^2 metres)
        points = camera + rays * (1.0 + np.random.default_rng(seed).normal(0.0, 1.0, len(depth)) * noise * depth)[:, None]
    return voxel_centroids(points, 0.05)


def marks_between(marks: np.ndarray, x_low: float, x_high: float, half_width: float = 0.3) -> int:
    inside = (marks[:, 0] >= x_low) & (marks[:, 0] <= x_high) & (np.abs(marks[:, 1]) <= half_width)
    return int(inside.sum())


DRIVABLE = [
    ('flat', flat), ('ramp 8 deg', ramp(8.0)), ('ramp 15 deg', ramp(15.0)),
    ('5 cm step up', step(0.05, 1.5)), ('5 cm step down', step(-0.05, 1.5)),
    ('3 cm threshold', threshold(0.03)),
]
EDGES = [
    ('15 cm step up', step(0.15, 1.5), 1.5),
    ('15 cm step up near', step(0.15, 1.0), 1.0),
    ('20 cm long 15 cm block', block(0.15, 1.5), 1.5),
    ('15 cm step down', step(-0.15, 1.5), 1.5),
    ('15 cm step down near', step(-0.15, 1.0), 1.0),
    ('1 m cliff', step(-1.0, 1.5), 1.5),
    ('1 m cliff near', step(-1.0, 0.9), 0.9),
]


@pytest.mark.parametrize('model', sorted(MOUNTS))
@pytest.mark.parametrize('name,terrain', DRIVABLE)
def test_drivable_ground_is_not_marked(model, name, terrain) -> None:
    camera = MOUNTS[model]
    marks, _ = detect_steps(cloud(terrain, camera), FLOOR, ROTATION, camera, PARAMS, D455_DECIMATED)
    assert marks_between(marks, 0.0, 4.0, half_width=3.0) == 0, f'{model} {name}'


# S camera sits 0.26 m further back than the H one: a 1 m cliff 1.5 m ahead of base is 1.37 m from the camera,
# beyond cliff_range (1.3 m) with no lower floor in view, so it is found from base 1.4 m (frame sequences in test_pipeline.py)
EDGE_CASES = [(model, *edge) for model in sorted(MOUNTS) for edge in EDGES if (model, edge[0]) != ('s', '1 m cliff')]
EDGE_CASES.append(('s', '1 m cliff at the S cliff range', step(-1.0, 1.35), 1.35))


@pytest.mark.parametrize('model,name,terrain,edge', EDGE_CASES)
def test_steps_and_drop_offs_are_marked_at_the_edge(model, name, terrain, edge) -> None:
    camera = MOUNTS[model]
    marks, _ = detect_steps(cloud(terrain, camera), FLOOR, ROTATION, camera, PARAMS, D455_DECIMATED)
    assert marks_between(marks, edge - 0.15, edge + 0.35) >= 3, f'{model} {name}'
    assert marks_between(marks, 0.0, edge - 0.2, half_width=1.0) == 0, f'{model} {name}: marks before the edge'


@pytest.mark.parametrize('seed', range(5))
@pytest.mark.parametrize('model', ['h', 's'])
def test_depth_noise_keeps_flat_floor_clean_and_edges_found(model: str, seed: int) -> None:
    camera = MOUNTS[model]
    for terrain in (flat, ramp(8.0), step(0.05, 1.5), step(-0.05, 1.5)):
        marks, _ = detect_steps(cloud(terrain, camera, 0.008, seed), FLOOR, ROTATION, camera, PARAMS, D455_DECIMATED)
        assert marks.shape[0] == 0
    for terrain, edge in ((step(0.15, 1.5), 1.5), (step(-0.15, 1.5), 1.5)):
        marks, _ = detect_steps(cloud(terrain, camera, 0.008, seed), FLOOR, ROTATION, camera, PARAMS, D455_DECIMATED)
        assert marks_between(marks, edge - 0.15, edge + 0.35) >= 3


def _polar(points: np.ndarray, camera: np.ndarray):
    offset = points[:, :2] - camera[:2]
    return np.hypot(offset[:, 0], offset[:, 1]), np.degrees(np.arctan2(offset[:, 1], offset[:, 0]))


@pytest.mark.parametrize('model', ['h', 's'])
def test_narrow_floor_holes_are_not_drop_offs(model: str) -> None:
    """No depth under light reflections / at grazing angles (radial streaks, like the Husky's floor)."""
    camera = MOUNTS[model]
    points = cloud(flat, camera)
    ranges, bearings = _polar(points, camera)
    streaks = np.zeros(len(points), dtype=bool)
    for centre in (-25.0, -8.0, 5.0, 18.0, 30.0):
        streaks |= (np.abs(bearings - centre) < 2.5) & (ranges > 0.6)
    holes = streaks | (ranges > 2.0)
    marks, _ = detect_steps(points[~holes], FLOOR, ROTATION, camera, PARAMS, D455_DECIMATED)
    assert marks.shape[0] == 0


@pytest.mark.parametrize('model', ['h', 's'])
def test_mirror_points_below_a_glossy_floor_are_not_lower_ground(model: str) -> None:
    rng = np.random.default_rng(3)
    camera = MOUNTS[model]
    points = cloud(flat, camera)
    ranges, bearings = _polar(points, camera)
    hole = (ranges > 1.2) & (ranges < 1.6) & (np.abs(bearings) < 15.0)
    mirror = points[(ranges > 1.6) & (np.abs(bearings) < 15.0)].copy()
    mirror = mirror[rng.random(len(mirror)) < 0.3]
    mirror[:, 2] -= rng.uniform(0.05, 0.13, len(mirror))
    marks, _ = detect_steps(np.vstack([points[~hole], mirror]), FLOOR, ROTATION, camera, PARAMS, D455_DECIMATED)
    assert marks.shape[0] == 0


@pytest.mark.parametrize('model', ['h', 's'])
def test_wall_right_ahead_is_not_a_drop_off(model: str) -> None:
    """The H on its charger sees the station / wall 0.2-0.4 m ahead and almost no floor (live 2026-12-09)."""
    camera = MOUNTS[model]
    for at in (0.7, 1.0, 1.6):
        marks, _ = detect_steps(cloud(step(1.5, at), camera), FLOOR, ROTATION, camera, PARAMS, D455_DECIMATED)
        assert marks_between(marks, 0.0, at - 0.1, half_width=3.0) == 0, at

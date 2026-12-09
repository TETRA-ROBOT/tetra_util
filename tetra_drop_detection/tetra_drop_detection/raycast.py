"""Synthetic depth clouds: a pinhole camera ray-cast onto a height field (no ROS imports).

Used by the unit tests and the domain-77 smoke test. Ray-casting (rather than sampling the terrain)
reproduces what matters for edge detection: the shadow behind an edge, the thinning of far floor rows
and the blind zone right in front of the camera.
"""

import math
from typing import Callable, Tuple

import numpy as np

Terrain = Callable[[np.ndarray, np.ndarray], np.ndarray]  # (x, y) base frame -> ground z
Intrinsics = Tuple[float, float, float, float, int, int]  # fx, fy, cx, cy, width, height

# H / MH D455 depth as published with decimation 4 (camera_info of the H, 2026-12-09)
D455_DECIMATED: Intrinsics = (97.027, 97.027, 79.809, 58.701, 160, 120)


def optical_rotation(pitch_down: float) -> np.ndarray:
    """base <- optical (x right, y down, z forward) for a forward camera pitched down by pitch_down [rad]."""
    c, s = math.cos(pitch_down), math.sin(pitch_down)
    pitch = np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])
    level = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])
    return pitch @ level


def cast(terrain: Terrain, camera: np.ndarray, rotation: np.ndarray, intrinsics: Intrinsics = D455_DECIMATED,
         max_depth: float = 4.0, min_depth: float = 0.0, step: float = 0.005) -> np.ndarray:
    """Points (base frame) where each pixel's ray first hits the terrain, optical depth in [min_depth, max_depth]."""
    fx, fy, cx, cy, width, height = intrinsics
    u, v = np.meshgrid(np.arange(width) + 0.5, np.arange(height) + 0.5)
    optical = np.column_stack([(u.ravel() - cx) / fx, (v.ravel() - cy) / fy, np.ones(u.size)])
    direction = optical @ rotation.T
    hit = np.full(direction.shape[0], np.nan)
    for depth in np.arange(0.05, max_depth + step, step):
        open_rays = np.isnan(hit)
        if not open_rays.any():
            break
        p = camera + depth * direction[open_rays]
        below = p[:, 2] <= terrain(p[:, 0], p[:, 1])
        hit[np.flatnonzero(open_rays)[below]] = depth
    ok = np.isfinite(hit) & (hit <= max_depth) & (hit >= min_depth)
    return camera + hit[ok, None] * direction[ok]


def to_optical(points: np.ndarray, camera: np.ndarray, rotation: np.ndarray) -> np.ndarray:
    """Base frame points into the camera optical frame (what the driver publishes)."""
    return (points - camera) @ rotation

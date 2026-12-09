"""Ground plane fit and small geometry helpers shared by the step / drop-off detector (no ROS imports).

Moved here from tetra_husky (slope_math.py, ground_obstacles.py) so the Husky front camera nodes and the
TETRA drop_detector use one implementation; tetra_husky re-exports these names.
"""

import math
from collections import deque
from dataclasses import dataclass
from typing import Optional, Sequence, Tuple

import numpy as np

Quaternion = Tuple[float, float, float, float]  # x, y, z, w


def quaternion_to_matrix(quaternion: Quaternion) -> np.ndarray:
    """Rotation matrix of a (x, y, z, w) quaternion (normalised here)."""
    x, y, z, w = quaternion
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm == 0.0:
        return np.eye(3)
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def transform_points(points: np.ndarray, rotation: np.ndarray, translation: Sequence[float]) -> np.ndarray:
    """Apply p' = R p + t to an (N, 3) array."""
    return points @ rotation.T + np.asarray(translation, dtype=np.float64)


@dataclass(frozen=True)
class PlaneFit:
    """Plane n . p + d = 0 with unit normal n pointing up (n_z > 0)."""

    normal: np.ndarray
    offset: float
    inliers: int


def nominal_plane(floor_z: float) -> PlaneFit:
    """Horizontal floor at floor_z in the base frame (fallback when no fit is available)."""
    return PlaneFit(normal=np.array([0.0, 0.0, 1.0]), offset=-floor_z, inliers=0)


def fit_ground_plane(points: np.ndarray, distance_threshold: float = 0.03, iterations: int = 60,
                     max_tilt_deg: float = 40.0, min_inliers: int = 30,
                     rng: Optional[np.random.Generator] = None) -> Optional[PlaneFit]:
    """RANSAC plane + least-squares refinement on the inliers.

    Hypotheses tilted more than max_tilt_deg from horizontal are skipped, so a wall or a car in the
    box is not taken for the ground (obstacles are the lidar's job; a "ground" that steep is an
    obstacle, not a slope).

    Returns:
        the fit, or None with fewer than min_inliers supporting points.
    """
    if points.shape[0] < max(3, min_inliers):
        return None
    rng = rng if rng is not None else np.random.default_rng(0)
    min_normal_z = math.cos(math.radians(max_tilt_deg))
    best_mask, best_count = None, 0
    for _ in range(iterations):
        sample = points[rng.choice(points.shape[0], 3, replace=False)]
        normal = np.cross(sample[1] - sample[0], sample[2] - sample[0])
        length = np.linalg.norm(normal)
        if length < 1e-9:
            continue
        normal /= length
        if abs(normal[2]) < min_normal_z:
            continue
        inlier_mask = np.abs(points @ normal - normal @ sample[0]) <= distance_threshold
        count = int(inlier_mask.sum())
        if count > best_count:
            best_mask, best_count = inlier_mask, count
    if best_mask is None or best_count < min_inliers:
        return None
    return refine_plane(points[best_mask])


def refine_plane(inliers: np.ndarray) -> Optional[PlaneFit]:
    """Total least squares plane through the inliers (smallest singular vector)."""
    centroid = inliers.mean(axis=0)
    _, _, vt = np.linalg.svd(inliers - centroid, full_matrices=False)
    normal = vt[-1]
    if normal[2] < 0.0:
        normal = -normal
    if normal[2] <= 1e-6:
        return None
    return PlaneFit(normal=normal, offset=float(-normal @ centroid), inliers=int(inliers.shape[0]))


def label_components(cells: np.ndarray, link_cells: int = 1) -> np.ndarray:
    """Connected component label per row of an (N, 2) integer cell array.

    Cells up to link_cells apart (Chebyshev distance) are connected; 1 = plain 8-connectivity.
    """
    unique_cells, inverse = np.unique(cells, axis=0, return_inverse=True)
    index_of = {tuple(cell): i for i, cell in enumerate(unique_cells.tolist())}
    cell_labels = np.full(len(unique_cells), -1, dtype=np.int64)
    next_label = 0
    for start in range(len(unique_cells)):
        if cell_labels[start] >= 0:
            continue
        cell_labels[start] = next_label
        queue = deque([start])
        while queue:
            cx, cy = unique_cells[queue.popleft()]
            for dx in range(-link_cells, link_cells + 1):
                for dy in range(-link_cells, link_cells + 1):
                    neighbour = index_of.get((int(cx + dx), int(cy + dy)))
                    if neighbour is not None and cell_labels[neighbour] < 0:
                        cell_labels[neighbour] = next_label
                        queue.append(neighbour)
        next_label += 1
    return cell_labels[inverse.reshape(-1)]


def voxel_centroids(points: np.ndarray, voxel: float) -> np.ndarray:
    """One point (the centroid) per occupied voxel, like PCL VoxelGrid / rtabmap point_cloud_xyz.

    The step detector's thresholds were tuned on the Husky's 5 cm voxel cloud; a raw D455 cloud has
    many points per voxel near the camera, and the per-cell maximum height would then follow the noise.
    """
    if points.shape[0] == 0:
        return points.reshape(0, 3)
    _, inverse, counts = np.unique(np.floor(points / voxel).astype(np.int64), axis=0,
                                   return_inverse=True, return_counts=True)
    inverse = inverse.reshape(-1)
    sums = np.zeros((counts.shape[0], 3))
    np.add.at(sums, inverse, points)
    return sums / counts[:, None]

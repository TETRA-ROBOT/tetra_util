"""평면(2D) 자세와 3D 회전 계산. ROS 없이 시험하려고 노드와 나눴다.

Pose2D 는 '부모 프레임에서 본 자식 프레임' 자세(x, y, yaw)다. apply 는 자식 프레임 점을 부모 프레임으로 옮긴다.
"""

import math
from dataclasses import dataclass
from typing import Sequence, Tuple

import numpy as np


@dataclass(frozen=True)
class Pose2D:
    x: float
    y: float
    yaw: float

    def apply(self, px: float, py: float) -> Tuple[float, float]:
        cos_yaw, sin_yaw = math.cos(self.yaw), math.sin(self.yaw)
        return (self.x + cos_yaw * px - sin_yaw * py, self.y + sin_yaw * px + cos_yaw * py)

    def inverse(self) -> 'Pose2D':
        cos_yaw, sin_yaw = math.cos(self.yaw), math.sin(self.yaw)
        return Pose2D(-(cos_yaw * self.x + sin_yaw * self.y), sin_yaw * self.x - cos_yaw * self.y, -self.yaw)

    def compose(self, child: 'Pose2D') -> 'Pose2D':
        x, y = self.apply(child.x, child.y)
        return Pose2D(x, y, normalize_angle(self.yaw + child.yaw))


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_quaternion(qx: float, qy: float, qz: float, qw: float) -> float:
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


def quaternion_from_yaw(yaw: float) -> Tuple[float, float, float, float]:
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def rotation_matrix(qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    """단위 쿼터니언 → 3x3 회전 행렬 (카메라 광학 프레임 → base 처럼 기울어진 변환에 쓴다)."""
    return np.array([
        [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
        [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
        [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)],
    ])


@dataclass(frozen=True)
class RigidTransform:
    """3D 강체 변환 (부모 ← 자식). 카메라 광학 프레임 점·광선을 base 로 옮길 때 쓴다."""
    rotation: np.ndarray
    translation: np.ndarray

    def point(self, xyz: Sequence[float]) -> np.ndarray:
        return self.rotation @ np.asarray(xyz, dtype=float) + self.translation

    def direction(self, xyz: Sequence[float]) -> np.ndarray:
        return self.rotation @ np.asarray(xyz, dtype=float)


def bearing_of_direction(direction: np.ndarray) -> float:
    """base 프레임 방향 벡터의 수평 방위 (+ 왼쪽). 카메라가 기울어 있어도 바닥 평면 방위만 본다."""
    return math.atan2(float(direction[1]), float(direction[0]))

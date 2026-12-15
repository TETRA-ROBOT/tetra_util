"""TF 읽기 (ROS)."""

import math
from typing import Optional, Tuple

import numpy as np
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from tetra_line_follow.floor_geometry import CameraPose


def _rotation(x: float, y: float, z: float, w: float) -> np.ndarray:
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


class FrameLookup:
    def __init__(self, node: Node) -> None:
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, node)

    def _lookup(self, parent: str, child: str, stamp: Optional[Time]):  # -> Optional[TransformStamped]
        if not parent or not child:
            return None
        # 영상 시각의 TF 를 먼저 찾고, 없으면(아직 안 옴·너무 오래됨) 가장 최근 값을 쓴다
        for when in ((stamp,) if stamp is not None else ()) + (Time(),):
            try:
                return self.buffer.lookup_transform(parent, child, when, timeout=Duration(seconds=0.0))
            except TransformException:
                continue
        return None

    def camera_pose(self, base: str, optical: str) -> Optional[CameraPose]:
        """base ← 카메라 광학 프레임 (카메라는 몸체에 고정이라 가장 최근 값)"""
        stamped = self._lookup(base, optical, None)
        if stamped is None:
            return None
        t, r = stamped.transform.translation, stamped.transform.rotation
        return CameraPose(_rotation(r.x, r.y, r.z, r.w), np.array([t.x, t.y, t.z]))

    def pose2d(self, parent: str, child: str, stamp: Optional[Time] = None) -> Optional[Tuple[float, float, float]]:
        """parent 에서 본 child (x, y, yaw)"""
        stamped = self._lookup(parent, child, stamp)
        if stamped is None:
            return None
        t, r = stamped.transform.translation, stamped.transform.rotation
        yaw = math.atan2(2.0 * (r.w * r.z + r.x * r.y), 1.0 - 2.0 * (r.y * r.y + r.z * r.z))
        return t.x, t.y, yaw

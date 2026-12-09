"""TF 읽기 (ROS). 사람 위치는 시각을 맞춘 TF 보다 '가장 최근 TF'로 옮긴다:
스캔·영상은 10~15 Hz 라 시각을 맞추려 기다리면 따라가기가 늦어지고, 그 사이 로봇이 움직인 오차(수 cm)는 추적 gate 보다 훨씬 작다.
"""

from typing import Optional

import numpy as np
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from tetra_person_follow.geometry import Pose2D, RigidTransform, rotation_matrix, yaw_from_quaternion


class FrameLookup:
    def __init__(self, node: Node) -> None:
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, node)

    def _lookup(self, parent: str, child: str):  # -> Optional[TransformStamped]
        if not parent or not child:
            return None
        try:
            return self.buffer.lookup_transform(parent, child, Time())
        except TransformException:
            return None

    def pose2d(self, parent: str, child: str) -> Optional[Pose2D]:
        """parent 에서 본 child 자세 (바닥 평면)."""
        stamped = self._lookup(parent, child)
        if stamped is None:
            return None
        translation, rotation = stamped.transform.translation, stamped.transform.rotation
        return Pose2D(translation.x, translation.y, yaw_from_quaternion(rotation.x, rotation.y, rotation.z, rotation.w))

    def rigid(self, parent: str, child: str) -> Optional[RigidTransform]:
        """parent ← child 3D 변환 (카메라 광학 프레임처럼 기울어진 프레임용)."""
        stamped = self._lookup(parent, child)
        if stamped is None:
            return None
        translation, rotation = stamped.transform.translation, stamped.transform.rotation
        return RigidTransform(rotation_matrix(rotation.x, rotation.y, rotation.z, rotation.w),
                              np.array([translation.x, translation.y, translation.z]))

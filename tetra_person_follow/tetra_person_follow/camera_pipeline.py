"""카메라 한 프레임 → base 프레임 사람 관측 (CameraFrame). ROS 메시지·TF 를 받아 camera_people·fusion 의 순수 함수로 넘긴다."""

import time
from typing import List, Optional, Tuple

import numpy as np
from cv_bridge import CvBridge, CvBridgeError
from sensor_msgs.msg import CameraInfo, Image

from tetra_person_follow.camera_people import (
    Intrinsics, PersonBox, PersonDetector, box_center_ray, box_depth, box_edge_rays, depth_in_meters, torso_histogram)
from tetra_person_follow.fusion import CameraFrame, CameraObservation
from tetra_person_follow.geometry import RigidTransform, bearing_of_direction
from tetra_person_follow.ros_frames import FrameLookup

# 컬러와 짝지을 깊이 영상은 이만큼 안에 받은 것만 쓴다 (오래된 깊이로 거리를 재면 걷는 사람이 뒤처진다)
MAX_DEPTH_AGE_S = 0.3


class CameraPipeline:
    def __init__(self, detector: PersonDetector, frames: FrameLookup, base_frame: str) -> None:
        self.detector = detector
        self.frames = frames
        self.base_frame = base_frame
        self.bridge = CvBridge()
        self.color_intrinsics: Optional[Intrinsics] = None
        self.depth_intrinsics: Optional[Intrinsics] = None
        self.color_frame_id = ''
        self._depth: Optional[Tuple[float, np.ndarray]] = None

    def on_color_info(self, message: CameraInfo) -> None:
        if message.k[0] > 0.0:
            self.color_intrinsics = Intrinsics.from_k(message.k, message.width, message.height)
            self.color_frame_id = message.header.frame_id

    def on_depth_info(self, message: CameraInfo) -> None:
        if message.k[0] > 0.0:
            self.depth_intrinsics = Intrinsics.from_k(message.k, message.width, message.height)

    def on_depth(self, message: Image) -> None:
        try:
            raw = self.bridge.imgmsg_to_cv2(message, desired_encoding='passthrough')
        except CvBridgeError:
            return
        # 참조 하나를 바꿔 끼우는 것이라 컬러 스레드가 읽는 중에도 반쯤 바뀐 값을 보지 않는다
        self._depth = (time.monotonic(), depth_in_meters(np.asarray(raw)))

    def camera_transform(self) -> Optional[RigidTransform]:
        return self.frames.rigid(self.base_frame, self.color_frame_id) if self.color_frame_id else None

    def _fresh_depth(self) -> Optional[np.ndarray]:
        depth = self._depth
        if depth is None or self.depth_intrinsics is None or time.monotonic() - depth[0] > MAX_DEPTH_AGE_S:
            return None
        return depth[1]

    def _observation(self, box: PersonBox, bgr: np.ndarray, to_base: RigidTransform,
                     depth_m: Optional[np.ndarray]) -> CameraObservation:
        color = self.color_intrinsics
        left_ray, right_ray = box_edge_rays(box, color)
        point = None
        if depth_m is not None:
            range_z = box_depth(box, color, depth_m, self.depth_intrinsics)
            if range_z is not None:
                ray = np.asarray(box_center_ray(box, color))
                xyz = to_base.point(ray * range_z)
                point = (float(xyz[0]), float(xyz[1]))
        return CameraObservation(bearing_of_direction(to_base.direction(left_ray)),
                                 bearing_of_direction(to_base.direction(right_ray)),
                                 point, torso_histogram(bgr, box), box.score)

    def fov_bearings(self, to_base: RigidTransform) -> Tuple[float, float]:
        color = self.color_intrinsics
        left = color.normalized(0.0, color.cy)
        right = color.normalized(float(color.width), color.cy)
        return (bearing_of_direction(to_base.direction((left[0], left[1], 1.0))),
                bearing_of_direction(to_base.direction((right[0], right[1], 1.0))))

    def process(self, message: Image) -> Optional[CameraFrame]:
        """사람 상자를 찾아 base 방위·깊이 점으로. 내부 파라미터·TF·모델이 없으면 None."""
        if self.color_intrinsics is None or not self.detector.available:
            return None
        to_base = self.camera_transform()
        if to_base is None:
            return None
        try:
            bgr = self.bridge.imgmsg_to_cv2(message, desired_encoding='bgr8')
        except CvBridgeError:
            return None
        boxes: List[PersonBox] = self.detector.detect(bgr)
        depth_m = self._fresh_depth()
        observations = tuple(self._observation(box, bgr, to_base, depth_m) for box in boxes)
        fov_left, fov_right = self.fov_bearings(to_base)
        return CameraFrame(observations, fov_left, fov_right)

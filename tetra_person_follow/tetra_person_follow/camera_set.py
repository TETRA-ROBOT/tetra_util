"""고른 카메라들을 한 묶음으로 다룬다 (ROS). 카메라마다 구독·내부 파라미터·깊이·TF 가 따로이고, 사람 검출 모델은 하나를 같이 쓴다.

추론은 콜백 묶음 하나에서 차례로 한다: cv2.dnn 네트워크는 여러 스레드에서 함께 부를 수 없고, 카메라가 늘어도 CPU 가 한 줄로 묶인다.
"""

import math
import time
from typing import Callable, List, Optional, Sequence

from rclpy.callback_groups import CallbackGroup
from rclpy.node import Node
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

from tetra_person_follow.camera_people import PersonDetector
from tetra_person_follow.camera_pipeline import CameraPipeline
from tetra_person_follow.camera_topics import CameraTopics
from tetra_person_follow.fusion import CameraFrame
from tetra_person_follow.ros_frames import FrameLookup
from tetra_person_follow.sensor_hub import CameraFacts, SensorHub

# 카메라 결과는 이만큼 안의 것만 라이다와 묶는다 (사람이 걸으면 0.5 초에 수십 cm 움직인다)
CAMERA_FRAME_MAX_AGE_S = 0.5
# TF 가 이만큼 안에 한 번이라도 됐으면 살아 있다고 본다
TF_OK_WINDOW_S = 2.0


class FollowCamera:
    """카메라 하나: 토픽·처리기·마지막 결과."""

    def __init__(self, index: int, topics: CameraTopics, pipeline: CameraPipeline) -> None:
        self.index = index
        self.topics = topics
        self.pipeline = pipeline
        self.frame: Optional[CameraFrame] = None
        self.frame_at = -math.inf
        self.processed_at = -math.inf
        self.tf_at = -math.inf

    def facts(self, now: float) -> CameraFacts:
        if self.pipeline.camera_transform() is not None:
            self.tf_at = now
        frame = self.fresh_frame(now)
        return CameraFacts(
            color_info=self.pipeline.color_intrinsics is not None,
            depth_info=self.pipeline.depth_intrinsics is not None,
            tf=now - self.tf_at <= TF_OK_WINDOW_S,
            people=len(frame.observations) if frame else 0,
            feet=sum(len(foot.feet) for foot in frame.feet) if frame else 0)

    def fresh_frame(self, now: float) -> Optional[CameraFrame]:
        return self.frame if now - self.frame_at <= CAMERA_FRAME_MAX_AGE_S else None


class CameraSet:
    def __init__(self, cameras: Sequence[CameraTopics], detector: PersonDetector, frames: FrameLookup,
                 base_frame: str, floor_frame: str, rate_hz: float) -> None:
        self.cameras: List[FollowCamera] = [
            FollowCamera(index, topics, CameraPipeline(detector, frames, base_frame, floor_frame))
            for index, topics in enumerate(cameras)]
        self.rate_hz = rate_hz

    def subscribe(self, node: Node, hub: SensorHub, wants_images: Callable[[], bool],
                  on_frame: Callable[[CameraFrame, float], None],
                  infer_group: CallbackGroup, light_group: CallbackGroup) -> None:
        # 밀린 프레임은 지연만 늘리므로 최신 하나만 받는다
        latest = QoSProfile(depth=1, reliability=qos_profile_sensor_data.reliability,
                            durability=qos_profile_sensor_data.durability, history=qos_profile_sensor_data.history)

        def attach(camera: FollowCamera) -> None:
            topics, pipeline = camera.topics, camera.pipeline

            def on_color(message: Image) -> None:
                now = time.monotonic()
                hub.mark(f'color:{camera.index}', now)
                # 카메라를 쓰는 모드일 때만, rate_hz 까지만 추론한다 (CPU)
                if not wants_images() or now - camera.processed_at < 1.0 / self.rate_hz:
                    return
                camera.processed_at = now
                frame = pipeline.process(message)
                if frame is None:
                    return
                camera.frame, camera.frame_at = frame, time.monotonic()
                on_frame(frame, camera.frame_at)

            def on_depth(message: Image) -> None:
                hub.mark(f'depth:{camera.index}', time.monotonic())
                if wants_images():
                    pipeline.on_depth(message)

            node.create_subscription(Image, topics.color, on_color, latest, callback_group=infer_group)
            node.create_subscription(CameraInfo, topics.color_info, pipeline.on_color_info,
                                     qos_profile_sensor_data, callback_group=light_group)
            if topics.depth:
                node.create_subscription(Image, topics.depth, on_depth, latest, callback_group=light_group)
                node.create_subscription(CameraInfo, topics.depth_info, pipeline.on_depth_info,
                                         qos_profile_sensor_data, callback_group=light_group)

        for camera in self.cameras:
            attach(camera)

    def fresh_frames(self, now: float) -> List[CameraFrame]:
        return [frame for frame in (camera.fresh_frame(now) for camera in self.cameras) if frame is not None]

    def facts(self, now: float) -> List[CameraFacts]:
        return [camera.facts(now) for camera in self.cameras]

"""바닥 선 인식 노드 (tetra_line_follower).

관제 API 가 '선 따라가기' 창을 열거나 따라갈 때 ros2 run 으로 띄우고 끝나면 끈다 (브링업에 넣지 않음).
이 노드는 선을 보고 경로만 낸다. 로봇을 움직이는 것은 API 다 (Nav2 FollowPath, 움직임 관문을 거침).

- /line_follow/status (String JSON): 처리한 영상마다, 영상이 없어도 2 Hz
- /line_follow/path (nav_msgs/Path, global_frame): 선을 찾은 영상마다, 가까운 끝 → 먼 끝
- /line_follow/debug_image (Image bgr8, 처리 크기): 구독자가 있을 때만 debug_rate_hz 까지
"""

import json
import math
import threading
import time
from collections import deque
from typing import List, Optional

import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from tetra_line_follow.debug_overlay import draw_overlay
from tetra_line_follow.floor_geometry import Intrinsics
from tetra_line_follow.node_params import apply_updates, read_config, result_of, runtime_updates
from tetra_line_follow.pipeline import FrameOutput, detect
from tetra_line_follow.ros_frames import FrameLookup
from tetra_line_follow.status_report import build_status

IMAGE_ALIVE_S = 1.0
# 이만큼 선을 못 보면 '지난 선 옆 거리'를 잊는다 (다시 찾을 때는 로봇 가운데에 가까운 선부터)
TRACK_FORGET_S = 1.0


class LineFollowerNode(Node):
    def __init__(self) -> None:
        super().__init__('tetra_line_follower')
        self.config, self.settings = read_config(self)
        self.frames = FrameLookup(self)
        self.bridge = CvBridge()
        self._lock = threading.Lock()
        self._camera: Optional[Intrinsics] = None
        self._optical_frame = ''
        self._image_times: deque = deque(maxlen=60)
        self._last_processed = -math.inf
        self._last_debug = -math.inf
        self._last_found = -math.inf
        self._previous_offset: Optional[float] = None
        self._frame: Optional[FrameOutput] = None
        self._tf_ok = False
        self.add_on_set_parameters_callback(self.on_parameters)
        latest = QoSProfile(depth=1, reliability=qos_profile_sensor_data.reliability,
                            durability=qos_profile_sensor_data.durability, history=qos_profile_sensor_data.history)
        self.create_subscription(Image, self.config.image_topic, self.on_image, latest)
        self.create_subscription(CameraInfo, self.config.camera_info_topic, self.on_info, qos_profile_sensor_data)
        reliable = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
        self.status_publisher = self.create_publisher(String, '/line_follow/status', reliable)
        self.path_publisher = self.create_publisher(Path, '/line_follow/path', reliable)
        self.debug_publisher = self.create_publisher(Image, '/line_follow/debug_image', 1)
        self.create_timer(0.5, self.on_idle_timer)
        self.get_logger().info(f'image {self.config.image_topic}, info {self.config.camera_info_topic}, '
                               f'color {self.settings.color}, width {self.settings.width_m} m')

    # --- 입력 ---

    def on_parameters(self, parameters: List) -> object:
        updates = runtime_updates(parameters)
        with self._lock:
            settings, error = apply_updates(self.settings, updates)
            if error is None:
                self.settings = settings
                self._previous_offset = None
        if error is None and updates:
            self.get_logger().info(f'settings {settings}')
        return result_of(error)

    def on_info(self, message: CameraInfo) -> None:
        k = message.k
        if k[0] <= 0 or message.width == 0:
            return
        self._camera = Intrinsics(k[0], k[4], k[2], k[5], int(message.width), int(message.height), tuple(message.d))
        self._optical_frame = message.header.frame_id

    def on_image(self, message: Image) -> None:
        now = time.monotonic()
        self._image_times.append(now)
        if now - self._last_processed < 1.0 / self.config.process_rate_hz or self._camera is None:
            return
        self._last_processed = now
        pose = self.frames.camera_pose(self.config.base_frame, self._optical_frame or message.header.frame_id)
        self._tf_ok = pose is not None
        if pose is None:
            self.publish_status()
            return
        image = self.bridge.imgmsg_to_cv2(message, 'bgr8')
        with self._lock:
            settings = self.settings
            if now - self._last_found > TRACK_FORGET_S:
                self._previous_offset = None
            frame = detect(image, self._camera, pose, settings, self._previous_offset)
            if frame.result.found and frame.result.line is not None:
                self._last_found = now
                self._previous_offset = frame.result.line.offset()
            self._frame = frame
        if frame.result.found:
            self.publish_path(frame, message.header.stamp)
        self.publish_status()
        self.publish_debug(frame, pose, now)

    # --- 출력 ---

    def _sensors(self, now: float) -> dict:
        recent = [t for t in self._image_times if now - t <= 2.0]
        rate = (len(recent) - 1) / (recent[-1] - recent[0]) if len(recent) >= 2 and recent[-1] > recent[0] else 0.0
        alive = bool(self._image_times) and now - self._image_times[-1] <= IMAGE_ALIVE_S
        return {
            'image': {'topic': self.config.image_topic, 'alive': alive, 'rate_hz': round(rate, 1)},
            'camera_info': self._camera is not None,
            'tf_ok': self._tf_ok,
        }

    def publish_status(self) -> None:
        now = time.monotonic()
        with self._lock:
            # 영상이 끊기면 지난 결과를 '찾음'으로 내지 않는다
            frame = self._frame if now - self._last_processed <= IMAGE_ALIVE_S else None
            status = build_status(frame.result if frame else None, self.settings, self._sensors(now), time.time())
        self.status_publisher.publish(String(data=json.dumps(status)))

    def on_idle_timer(self) -> None:
        # 영상이 오면 처리할 때마다 내므로, 영상이 없을 때만 살아 있다고 알린다
        if time.monotonic() - self._last_processed > 0.5:
            self.publish_status()

    def publish_path(self, frame: FrameOutput, stamp) -> None:
        base = self.frames.pose2d(self.config.global_frame, self.config.base_frame, Time.from_msg(stamp))
        if base is None or frame.result.line is None:
            return
        bx, by, byaw = base
        cos_yaw, sin_yaw = math.cos(byaw), math.sin(byaw)
        path = Path()
        path.header.frame_id = self.config.global_frame
        path.header.stamp = self.get_clock().now().to_msg()
        for x, y, yaw in frame.result.line.samples(0.05):
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x = bx + cos_yaw * x - sin_yaw * y
            pose.pose.position.y = by + sin_yaw * x + cos_yaw * y
            heading = byaw + yaw
            pose.pose.orientation.z, pose.pose.orientation.w = math.sin(heading / 2), math.cos(heading / 2)
            path.poses.append(pose)
        self.path_publisher.publish(path)

    def publish_debug(self, frame: FrameOutput, pose, now: float) -> None:
        if self.debug_publisher.get_subscription_count() == 0 or now - self._last_debug < 1.0 / self.config.debug_rate_hz:
            return
        self._last_debug = now
        overlay = draw_overlay(frame, pose)
        message = self.bridge.cv2_to_imgmsg(overlay, 'bgr8')
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = self._optical_frame
        self.debug_publisher.publish(message)


def main(args: Optional[List[str]] = None) -> None:
    rclpy.init(args=args)
    node = LineFollowerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

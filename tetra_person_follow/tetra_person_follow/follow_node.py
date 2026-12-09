"""사람 따라가기 인식 노드 (tetra_person_follower).

관제 API 가 '사람 따라가기' 창을 열거나 시작할 때 ros2 run 으로 띄우고 끝나면 끈다 (브링업에 넣지 않음).
이 노드는 사람을 보고 위치만 낸다. 로봇을 움직이는 것은 API 다 (Nav2 NavigateToPose + goal_update, 움직임 관문을 거침).

- /person_follow/status (String JSON, 5 Hz): 상태·고른 모드와 이유·센서·대상
- /person_follow/target (PoseStamped, global_frame, 10 Hz): 잠근 사람이 보일 때만
- /person_follow/lock, /person_follow/release (std_srvs/Trigger)
"""

import json
import math
import threading
import time
from typing import List, Optional

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger

from tetra_person_follow.camera_pipeline import CameraPipeline
from tetra_person_follow.camera_people import PersonDetector
from tetra_person_follow.fusion import CameraFrame, Detection, camera_detections, fusion_detections, lidar_detections
from tetra_person_follow.geometry import quaternion_from_yaw
from tetra_person_follow.mode_select import ModeDecision, ModeSelector
from tetra_person_follow.node_params import read_config
from tetra_person_follow.ros_frames import FrameLookup
from tetra_person_follow.scan_people import PersonCandidate, ScanSpec, detect_people_in_scan
from tetra_person_follow.sensor_hub import SensorHub, StaticFacts, TopicNames
from tetra_person_follow.status_report import build_status, target_json
from tetra_person_follow.tracker import PersonTracker, TrackInput

# 카메라 결과는 이만큼 안의 것만 라이다와 묶는다 (사람이 걸으면 0.5 초에 수십 cm 움직인다)
CAMERA_FRAME_MAX_AGE_S = 0.5
# 잠금 요청 때 쓸 검출이 이보다 오래됐으면 '사람 없음' (센서가 막 멈췄을 수 있다)
LOCK_INPUT_MAX_AGE_S = 0.5
# TF 가 이만큼 안에 한 번이라도 됐으면 살아 있다고 본다
TF_OK_WINDOW_S = 2.0


class PersonFollowerNode(Node):
    def __init__(self) -> None:
        super().__init__('tetra_person_follower')
        self.config = read_config(self)
        self.frames = FrameLookup(self)
        self.detector = PersonDetector(self.config.model_files)
        self.camera = CameraPipeline(self.detector, self.frames, self.config.base_frame)
        self.selector = ModeSelector(self.config.mode)
        self.tracker = PersonTracker(self.config.tracker)
        self.hub = SensorHub(TopicNames(self.config.scan_topic, self.config.color_topic, self.config.depth_topic))
        self.decision = ModeDecision('none', 'no_sensor', None)
        self._lock = threading.Lock()
        self._inputs: List[TrackInput] = []
        self._inputs_at = -math.inf
        self._candidates: List[PersonCandidate] = []
        self._camera_frame: Optional[CameraFrame] = None
        self._camera_frame_at = -math.inf
        self._last_color_processed = -math.inf
        self._lidar_tf_at = -math.inf
        self._camera_tf_at = -math.inf
        self._last_state = ''
        self._create_interfaces()
        self.get_logger().info(
            f'scan {self.config.scan_topic}, color {self.config.color_topic}, depth {self.config.depth_topic}, '
            f'mode {self.config.mode}, detector {"ok" if self.detector.available else self.detector.detail}')

    def _create_interfaces(self) -> None:
        scan_group, camera_group, misc_group = (MutuallyExclusiveCallbackGroup() for _ in range(3))
        # 밀린 프레임은 지연만 늘리므로 최신 하나만 받는다
        latest = QoSProfile(depth=1, reliability=qos_profile_sensor_data.reliability,
                            durability=qos_profile_sensor_data.durability, history=qos_profile_sensor_data.history)
        config = self.config
        self.create_subscription(LaserScan, config.scan_topic, self.on_scan, latest, callback_group=scan_group)
        self.create_subscription(Image, config.color_topic, self.on_color, latest, callback_group=camera_group)
        self.create_subscription(Image, config.depth_topic, self.on_depth, latest, callback_group=misc_group)
        self.create_subscription(CameraInfo, config.color_info_topic, self.camera.on_color_info,
                                 qos_profile_sensor_data, callback_group=misc_group)
        self.create_subscription(CameraInfo, config.depth_info_topic, self.camera.on_depth_info,
                                 qos_profile_sensor_data, callback_group=misc_group)
        reliable = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
        self.status_publisher = self.create_publisher(String, '/person_follow/status', reliable)
        self.target_publisher = self.create_publisher(PoseStamped, '/person_follow/target', reliable)
        self.create_service(Trigger, '/person_follow/lock', self.on_lock, callback_group=misc_group)
        self.create_service(Trigger, '/person_follow/release', self.on_release, callback_group=misc_group)
        self.create_timer(1.0, self.evaluate_mode, callback_group=misc_group)
        self.create_timer(0.2, self.publish_status, callback_group=misc_group)
        self.create_timer(0.1, self.publish_target, callback_group=misc_group)

    # --- 입력 ---

    def on_scan(self, message: LaserScan) -> None:
        now = time.monotonic()
        self.hub.mark('scan', now)
        sensor_in_base = self.frames.pose2d(self.config.base_frame, message.header.frame_id)
        if sensor_in_base is None:
            return
        self._lidar_tf_at = now
        spec = ScanSpec(message.angle_min, message.angle_increment, message.range_min, message.range_max)
        candidates = detect_people_in_scan(message.ranges, spec, sensor_in_base, self.config.max_range)
        self._candidates = candidates
        mode = self.decision.mode
        if mode == 'lidar':
            self._step(lidar_detections(candidates), now)
        elif mode == 'fusion':
            fresh = now - self._camera_frame_at <= CAMERA_FRAME_MAX_AGE_S
            self._step(fusion_detections(candidates, self._camera_frame if fresh else None), now)

    def on_depth(self, message: Image) -> None:
        self.hub.mark('depth', time.monotonic())
        # fusion 도 라이다가 못 본 사람의 거리에 깊이를 쓴다
        if self.decision.mode in ('camera', 'fusion'):
            self.camera.on_depth(message)

    def on_color(self, message: Image) -> None:
        now = time.monotonic()
        self.hub.mark('color', now)
        mode = self.decision.mode
        # 카메라를 쓰는 모드일 때만, camera_rate_hz 까지만 추론한다 (CPU)
        if mode not in ('fusion', 'camera') or now - self._last_color_processed < 1.0 / self.config.camera_rate_hz:
            return
        self._last_color_processed = now
        frame = self.camera.process(message)
        if frame is None:
            return
        self._camera_frame, self._camera_frame_at = frame, time.monotonic()
        if mode == 'camera':
            self._step(camera_detections(frame), self._camera_frame_at)

    def _step(self, detections: List[Detection], now: float) -> None:
        base_in_track = self.frames.pose2d(self.config.track_frame, self.config.base_frame)
        if base_in_track is None:
            return
        inputs = [TrackInput(*base_in_track.apply(d.bx, d.by), d) for d in detections]
        with self._lock:
            self._inputs, self._inputs_at = inputs, now
            self.tracker.update(inputs, now)

    # --- 모드·서비스 ---

    def _facts(self, now: float) -> StaticFacts:
        if self.camera.camera_transform() is not None:
            self._camera_tf_at = now
        return StaticFacts(
            color_info=self.camera.color_intrinsics is not None,
            depth_info=self.camera.depth_intrinsics is not None,
            detector=self.detector.available,
            detector_detail=self.detector.detail or '',
            lidar_tf=now - self._lidar_tf_at <= TF_OK_WINDOW_S,
            camera_tf=now - self._camera_tf_at <= TF_OK_WINDOW_S)

    def evaluate_mode(self) -> None:
        now = time.monotonic()
        decision = self.selector.update(self.hub.health(self._facts(now), now), now)
        if decision.mode != self.decision.mode:
            self.get_logger().info(f'mode {self.decision.mode} -> {decision.mode} ({decision.reason})')
        self.decision = decision
        if decision.mode == 'none':
            with self._lock:
                self.tracker.mark_lost('sensor_lost')

    def on_lock(self, _request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        now = time.monotonic()
        with self._lock:
            if self.decision.mode == 'none':
                result = 'no_sensor'
            elif now - self._inputs_at > LOCK_INPUT_MAX_AGE_S:
                result = 'no_person'
            else:
                result = self.tracker.lock(self._inputs, now)
        response.success, response.message = result == 'locked', result
        self.get_logger().info(f'lock request: {result}')
        self.publish_status()
        return response

    def on_release(self, _request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        with self._lock:
            self.tracker.release()
        response.success, response.message = True, 'released'
        self.publish_status()
        return response

    # --- 출력 ---

    def _target(self, now: float) -> Optional[dict]:
        snapshot = self.tracker.snapshot()
        if snapshot is None:
            return None
        track_in_base = self.frames.pose2d(self.config.base_frame, self.config.track_frame)
        if track_in_base is None:
            return None
        track_in_global = self.frames.pose2d(self.config.global_frame, self.config.track_frame)
        return target_json(snapshot, track_in_base, track_in_global, now)

    def publish_status(self) -> None:
        now = time.monotonic()
        with self._lock:
            self.tracker.check_timeout(now)
            state, lost_reason = self.tracker.state, self.tracker.lost_reason
            target = self._target(now) if state in ('locked', 'lost') else None
        if state != self._last_state:
            self.get_logger().info(f'state {self._last_state or "-"} -> {state} {lost_reason or ""}')
            self._last_state = state
        report = self.hub.report(self._facts(now), now)
        status = build_status(state, self.selector.requested, self.decision, lost_reason, report, target,
                              len(self._candidates), time.time())
        self.status_publisher.publish(String(data=json.dumps(status)))

    def publish_target(self) -> None:
        now = time.monotonic()
        with self._lock:
            snapshot = self.tracker.snapshot()
            fresh = self.tracker.state == 'locked' and snapshot is not None \
                and now - snapshot.last_seen <= self.config.tracker.lost_timeout
        if not fresh:
            return
        track_in_global = self.frames.pose2d(self.config.global_frame, self.config.track_frame)
        base_in_global = self.frames.pose2d(self.config.global_frame, self.config.base_frame)
        if track_in_global is None or base_in_global is None:
            return
        px, py = track_in_global.apply(snapshot.x, snapshot.y)
        message = PoseStamped()
        message.header.frame_id = self.config.global_frame
        message.header.stamp = self.get_clock().now().to_msg()
        message.pose.position.x, message.pose.position.y = px, py
        # 로봇에서 사람을 바라보는 방향 (API 가 이 방향으로 거리만큼 앞에 목표를 둔다)
        yaw = math.atan2(py - base_in_global.y, px - base_in_global.x)
        _, _, qz, qw = quaternion_from_yaw(yaw)
        message.pose.orientation.z, message.pose.orientation.w = qz, qw
        self.target_publisher.publish(message)


def main(args: Optional[List[str]] = None) -> None:
    rclpy.init(args=args)
    node = PersonFollowerNode()
    # 카메라 추론(수십 ms)이 스캔 처리를 막지 않게 콜백 묶음마다 다른 스레드에서 돈다
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

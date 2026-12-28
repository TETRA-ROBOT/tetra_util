"""AMCL 이 위치를 잃으면 스캔을 지도에 맞춰 찾은 자세로 /initialpose 를 보내 바로잡는다.

매 check_period 마다 지금 자세에서 스캔이 지도와 맞는 비율을 재 ~/scan_match_ratio 로 낸다.
비율이 낮게 이어지면 근처(local_*)를, 거기서 못 찾으면 넓게(wide_*) 찾고, policy.decide 가 허락할 때만 바로잡는다.
결과는 ~/event 에 JSON 으로 낸다. apply 를 false 로 두면 찾기만 하고 바로잡지 않는다 (현장 시험용).
찾기는 수 초 걸려 실행기 밖 스레드(search_worker)에서 돌린다. 그동안 지도·/initialpose·AMCL 상태가 바뀌면 결과를 버린다.
"""

from __future__ import annotations

import json
import math
import threading
from collections import deque

import numpy as np
import rclpy
from builtin_interfaces.msg import Time as TimeMessage
from geometry_msgs.msg import Point, PoseWithCovarianceStamped, Quaternion, Vector3
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32, String
from std_srvs.srv import Empty
from tf2_ros import Buffer, TransformException, TransformListener

from .policy import Decision, LostDetector, PolicyConfig, find_correction
from .restore_check import RestoreCheckConfig
from .restore_verifier import RestoreVerifier, ScanSample
from .scan_matcher import (MapMatcher, Pose2D, SearchResult, SearchWindow, base_pose_from_sensor,
                           scan_to_points)
from .scan_picker import SkipWatch, pick_scan
from .search_worker import SearchWorker

NOMOTION_UPDATES = 3
# 15 Hz 라이다로 약 0.7 초. 바쁠 때 odom TF 는 0.34 초까지 늦었다 (실기 M)
RECENT_SCANS = 10
SKIP_WARN_S = 10.0


def _pose_from_parts(t: Vector3 | Point, q: Quaternion) -> Pose2D:
    return Pose2D(t.x, t.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))


def _pose_json(pose: Pose2D) -> dict:
    return {'x': round(pose.x, 3), 'y': round(pose.y, 3), 'yaw_deg': round(math.degrees(pose.yaw), 1)}


class Relocalizer(Node):
    def __init__(self) -> None:
        super().__init__('auto_relocalizer')
        self._declare_parameters()
        self._config = PolicyConfig(**{name: self._param(name) for name in PolicyConfig.__dataclass_fields__})
        self._detector = LostDetector(self._config)
        # 실행기 콜백과 찾기 스레드가 같이 쓰는 값(_detector, _generation, _pending_nomotion)을 지킨다
        self._state_lock = threading.Lock()
        # 지도·/initialpose·AMCL 활성이 바뀔 때마다 올린다. 찾는 동안 바뀌었으면 그 결과는 이미 맞지 않는다
        self._generation = 0
        self._worker: SearchWorker[tuple[Decision, SearchResult]] = SearchWorker(
            lambda error: self.get_logger().error(f'위치 찾기 실패: {error!r}'))
        self._matcher: MapMatcher | None = None
        self._recent_scans: deque[LaserScan] = deque(maxlen=RECENT_SCANS)
        self._skip_watch = SkipWatch(SKIP_WARN_S)
        self._odom: Odometry | None = None
        self._pending_nomotion = 0
        self._amcl_active = False
        self._own_initial_pose: Pose2D | None = None
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, self._param('map_topic'), self._on_map, latched)
        self.create_subscription(LaserScan, self._param('scan_topic'), self._on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, self._param('odom_topic'), self._on_odom, 10)
        self.create_subscription(PoseWithCovarianceStamped, 'initialpose', self._on_initial_pose, 10)
        self._initial_pose_pub = self.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)
        self._ratio_pub = self.create_publisher(Float32, '~/scan_match_ratio', 10)
        self._event_pub = self.create_publisher(String, '~/event', 10)
        verify_result_pub = self.create_publisher(String, '~/verify_result', 10)
        self._verifier = RestoreVerifier(
            RestoreCheckConfig(**{name: self._param(name) for name in RestoreCheckConfig.__dataclass_fields__}),
            self._windows()[0], (self._param('ambiguity_distance'), math.radians(self._param('ambiguity_yaw_deg'))),
            verify_result_pub.publish, self._correct_restored_pose, lambda text: self.get_logger().info(text))
        self.create_subscription(String, '~/verify_request', self._verifier.on_request, 10)
        self._nomotion_client = self.create_client(Empty, 'request_nomotion_update')
        # 맵핑으로 바꿀 때 관제는 Nav2 를 끄지 않고 lifecycle 로 멈춘다. 그동안 /map 은 SLAM 지도라 여기서 손대지 않는다
        self._amcl_state_client = self.create_client(GetState, f"{self._param('amcl_node')}/get_state")
        self.create_timer(2.0, self._poll_amcl_state)
        self.create_timer(self._param('check_period'), self._check)
        self.create_timer(0.3, self._request_nomotion_update)

    def _declare_parameters(self) -> None:
        defaults = {
            'apply': True, 'amcl_node': 'amcl', 'map_topic': 'map', 'scan_topic': 'scan', 'odom_topic': 'odom',
            'global_frame': 'map', 'base_frame': 'base_footprint', 'check_period': 1.0,
            'max_points': 180, 'max_range': 15.0, 'hit_tolerance': 0.10, 'scan_max_age': 1.0,
            # 빨리 돌 때는 스캔이 휘어 일치율이 낮게 나온다
            'max_linear_speed': 0.8, 'max_angular_speed': 0.4,
            'local_radius': 1.0, 'local_yaw_range_deg': 30.0, 'local_xy_step': 0.1, 'local_yaw_step_deg': 2.0,
            # 0 이면 넓게 찾지 않는다
            'wide_radius': 3.0, 'wide_yaw_range_deg': 180.0, 'wide_xy_step': 0.1, 'wide_yaw_step_deg': 3.0,
            'ambiguity_distance': 0.5, 'ambiguity_yaw_deg': 15.0,
            'corrected_xy_stddev': 0.1, 'corrected_yaw_stddev_deg': 3.0,
        }
        defaults.update({name: field.default for name, field in PolicyConfig.__dataclass_fields__.items()})
        defaults.update({name: field.default for name, field in RestoreCheckConfig.__dataclass_fields__.items()})
        for name, value in defaults.items():
            self.declare_parameter(name, value)

    def _param(self, name: str) -> bool | int | float | str:
        return self.get_parameter(name).value

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_map(self, grid: OccupancyGrid) -> None:
        self._verifier.start_over(self._now())
        info = grid.info
        occupied = np.array(grid.data, dtype=np.int16).reshape(info.height, info.width) > 50
        self._matcher = MapMatcher(occupied, info.resolution, info.origin.position.x, info.origin.position.y,
                                   self._param('hit_tolerance'))
        self._invalidate(self._config.hold_after_initial_pose)
        self.get_logger().info(f'지도를 받았습니다 ({info.width}x{info.height}, {info.resolution:.3f} m)')

    def _on_scan(self, scan: LaserScan) -> None:
        self._recent_scans.append(scan)

    def _on_odom(self, odom: Odometry) -> None:
        self._odom = odom

    def _on_initial_pose(self, message: PoseWithCovarianceStamped) -> None:
        pose = _pose_from_parts(message.pose.pose.position, message.pose.pose.orientation)
        if pose != self._own_initial_pose:
            self._verifier.on_foreign_initial_pose(pose, self._now())
        # 사람이 웹에서 지정했든 이 노드가 보냈든 AMCL 이 수렴할 시간을 준다
        self._invalidate(self._config.hold_after_initial_pose)

    def _invalidate(self, hold_seconds: float) -> None:
        """위치 판단의 바탕이 바뀌었다. 잠깐 쉬고, 진행 중인 찾기 결과는 쓰지 않는다"""
        with self._state_lock:
            self._generation += 1
            self._detector.hold(self._now(), hold_seconds)

    def _poll_amcl_state(self) -> None:
        if not self._amcl_state_client.service_is_ready():
            self._set_amcl_active(False)
            return
        future = self._amcl_state_client.call_async(GetState.Request())
        future.add_done_callback(
            lambda done: self._set_amcl_active(done.result() is not None
                                               and done.result().current_state.id == State.PRIMARY_STATE_ACTIVE))

    def _set_amcl_active(self, active: bool) -> None:
        if active != self._amcl_active:
            # 다시 켜질 때는 보통 새 지도·새 초기 위치가 함께 온다. 꺼질 때(맵핑 전환)는 찾던 결과를 버린다
            self._invalidate(self._config.hold_after_initial_pose)
            self._verifier.start_over(self._now())
        self._amcl_active = active

    def _moving_too_fast(self) -> bool:
        if self._odom is None:
            return False
        twist = self._odom.twist.twist
        return abs(twist.linear.x) > self._param('max_linear_speed') or abs(twist.angular.z) > self._param('max_angular_speed')

    def _lookup(self, target: str, source: str, stamp: Time) -> Pose2D | None:
        # 기다리지 않는다: /tf 콜백도 이 실행기에서 돌아 기다리는 동안에는 들어오지 않는다 (scan_picker.py)
        try:
            transform = self._tf_buffer.lookup_transform(target, source, stamp).transform
            return _pose_from_parts(transform.translation, transform.rotation)
        except TransformException:
            return None

    def _place_recent_scan(self) -> tuple[LaserScan, Pose2D, Pose2D] | None:
        """:return: 쓸 스캔, 지도에서 본 센서 자세, 로봇에서 본 센서 자세"""
        picked = pick_scan(reversed(self._recent_scans),
                           lambda scan: self._now() - Time.from_msg(scan.header.stamp).nanoseconds * 1e-9,
                           self._param('scan_max_age'),
                           lambda scan: self._lookup(self._param('global_frame'), scan.header.frame_id,
                                                     Time.from_msg(scan.header.stamp)))
        if picked is None:
            return None
        scan, sensor = picked
        mount = self._lookup(self._param('base_frame'), scan.header.frame_id, Time())
        return None if mount is None else (scan, sensor, mount)

    def _check(self) -> None:
        if not self._amcl_active or self._matcher is None or self._moving_too_fast():
            self._skip_watch.reset()
            return
        placed = self._place_recent_scan()
        if placed is None:
            if self._skip_watch.skipped(self._now()):
                self.get_logger().warn(f'{SKIP_WARN_S:.0f}초 동안 위치를 점검하지 못했습니다: 새 스캔이 없거나 스캔 시각의 TF'
                                       f"({self._param('global_frame')} → 라이다)가 없습니다")
            return
        self._skip_watch.reset()
        scan, sensor, mount = placed
        points = scan_to_points(np.asarray(scan.ranges, dtype=float), scan.angle_min, scan.angle_increment,
                                max(scan.range_min, 0.05), min(scan.range_max, self._param('max_range')),
                                self._param('max_points'))
        if len(points) < 30:
            return
        ratio = self._matcher.ratio(points, sensor)
        self._ratio_pub.publish(Float32(data=float(ratio)))
        # 찾는 중에도 일치율은 계속 낸다 (관제 기록). 새 찾기는 지금 찾기가 끝난 뒤에만
        if self._worker.busy():
            return
        if self._verifier.active() and self._odom is not None:
            # 재시작 뒤 확인하는 동안은 평소 규칙 대신 이쪽이 먼저 찾는다. 찾지 않는 주기에는 아래 평소 규칙도 돈다
            odom = self._odom.pose.pose
            self._verifier.on_sample(ScanSample(self._now(), points, sensor, mount,
                                                _pose_from_parts(odom.position, odom.orientation)), self._matcher, self._worker)
            if self._worker.busy():
                return
        with self._state_lock:
            lost = self._detector.update(self._now(), ratio)
            generation = self._generation
        if lost:
            self._start_relocalize(points, sensor, mount, ratio, scan, generation)

    def _start_relocalize(self, points: np.ndarray, sensor: Pose2D, mount: Pose2D, ratio: float, scan: LaserScan,
                          generation: int) -> None:
        # 콜백이 지도를 바꿔도 이 찾기는 시작할 때의 지도로 끝낸다 (MapMatcher 는 읽기만 한다)
        matcher, windows = self._matcher, self._windows()
        ambiguity_distance = self._param('ambiguity_distance')
        ambiguity_yaw = math.radians(self._param('ambiguity_yaw_deg'))
        self._worker.start(
            lambda: find_correction(matcher, points, sensor, ratio, windows, self._config, ambiguity_distance,
                                    ambiguity_yaw),
            lambda outcome: self._finish_relocalize(outcome, sensor, mount, ratio, scan, generation))

    def _finish_relocalize(self, outcome: tuple[Decision, SearchResult], sensor: Pose2D, mount: Pose2D, ratio: float,
                           scan: LaserScan, generation: int) -> None:
        """찾기 스레드에서 불린다"""
        if not rclpy.ok():
            return
        decision, result = outcome
        with self._state_lock:
            # 찾는 동안 사람이 위치를 지정했거나 지도·AMCL 이 바뀌었으면 이 결과로 덮어쓰지 않는다
            stale = generation != self._generation or not self._amcl_active
        current = base_pose_from_sensor(sensor, mount)
        found = base_pose_from_sensor(result.pose, mount)
        applied = decision is Decision.CORRECT and self._param('apply') and not stale
        self._report(decision, applied, current, found, ratio, result, stale)
        if applied:
            self._verifier.start_over(self._now())
            self._publish_initial_pose(found, scan.header.stamp)
        elif not stale:
            with self._state_lock:
                self._detector.hold(self._now(), self._config.retry_interval)

    def _windows(self) -> list[SearchWindow]:
        windows = [SearchWindow(self._param('local_radius'), math.radians(self._param('local_yaw_range_deg')),
                                self._param('local_xy_step'), math.radians(self._param('local_yaw_step_deg')))]
        if self._param('wide_radius') > 0.0:
            windows.append(SearchWindow(self._param('wide_radius'), math.radians(self._param('wide_yaw_range_deg')),
                                        self._param('wide_xy_step'), math.radians(self._param('wide_yaw_step_deg'))))
        return windows

    def _report(self, decision: Decision, applied: bool, current: Pose2D, found: Pose2D, ratio: float,
                result: SearchResult, stale: bool) -> None:
        event = {'decision': decision.value, 'applied': applied, 'from': _pose_json(current), 'to': _pose_json(found),
                 'ratio_before': round(ratio, 3), 'ratio_after': round(result.ratio, 3),
                 'runner_up_ratio': round(result.runner_up_ratio, 3)}
        if stale:
            event['discarded'] = 'state_changed_while_searching'

        self._event_pub.publish(String(data=json.dumps(event)))
        message = f'위치 재추정: {json.dumps(event, ensure_ascii=False)}'
        # rclpy 는 한 호출 자리에서 로그 수준이 바뀌면 ValueError('Logger severity cannot be changed between calls.') 를 낸다.
        # 예전에는 warn·info 를 한 줄에서 번갈아 불러, 수준이 바뀌는 순간 이 예외가 보정 보내기(_publish_initial_pose)보다 먼저 나서
        # 위치 재추정이 AMCL 에 전달되지 않았다 (2026-12-03 시스템 로그 '위치 찾기 실패'). 수준마다 호출 자리를 따로 둔다
        if decision is Decision.CORRECT:
            self.get_logger().warn(message)
        else:
            self.get_logger().info(message)

    def _correct_restored_pose(self, pose: Pose2D) -> None:
        # 서 있을 때만 불리므로 시각은 지금으로 둔다
        if self._param('apply'):
            self._publish_initial_pose(pose, self.get_clock().now().to_msg())

    def _publish_initial_pose(self, pose: Pose2D, stamp: TimeMessage) -> None:
        message = PoseWithCovarianceStamped()
        # 스캔 시각의 자세다. AMCL 이 그 뒤 움직인 만큼을 odom 으로 옮겨 적용한다
        message.header.stamp = stamp
        message.header.frame_id = self._param('global_frame')
        message.pose.pose.position.x = pose.x
        message.pose.pose.position.y = pose.y
        message.pose.pose.orientation.z = math.sin(pose.yaw / 2)
        message.pose.pose.orientation.w = math.cos(pose.yaw / 2)
        xy_variance = self._param('corrected_xy_stddev') ** 2
        message.pose.covariance[0] = message.pose.covariance[7] = xy_variance
        message.pose.covariance[35] = math.radians(self._param('corrected_yaw_stddev_deg')) ** 2
        self._own_initial_pose = _pose_from_parts(message.pose.pose.position, message.pose.pose.orientation)
        self._initial_pose_pub.publish(message)
        with self._state_lock:
            self._detector.hold(self._now(), self._config.hold_after_initial_pose)
            self._pending_nomotion = NOMOTION_UPDATES

    def _request_nomotion_update(self) -> None:
        # 서 있는 로봇은 AMCL 이 갱신하지 않으므로 새 파티클을 스캔에 몇 번 맞춰 둔다 (웹 위치 추정과 같은 방식)
        if not self._nomotion_client.service_is_ready():
            return
        with self._state_lock:
            if self._pending_nomotion <= 0:
                return
            self._pending_nomotion -= 1
        self._nomotion_client.call_async(Empty.Request())


def main() -> None:
    rclpy.init()
    node = Relocalizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

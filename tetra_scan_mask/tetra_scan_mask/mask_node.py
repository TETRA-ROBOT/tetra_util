"""scan → scan_masked. 관리자가 몸체 좌표(base_link)에 그린 다각형 안의 점을 NaN 으로 바꿔 다시 낸다.

- 구역: 파라미터 regions_json(JSON, regions.py). 비어 있으면 처음에 regions_file(관제가 쓰는 PERSISTENT_DIR/lidar_masks.json),
  없으면 default_regions_file(모델 기본값)을 읽고 그 내용을 regions_json 에 넣어 보인다.
  관제 API 는 저장할 때 같은 JSON 을 set_parameters 로 넣는다 (재시작 없이 다음 스캔부터). 틀린 JSON 은 이유와 함께 거부한다.
- 외톨이 점 지우기(isolated.py, 설정은 같은 JSON 의 isolated_points, 빠지면 켬)를 구역보다 먼저 스캔 프레임에서 한다 (TF 필요 없음).
  관제 미리보기도 원본 스캔에 같은 계산을 해서 칠하므로 순서를 바꾸지 않는다.
- 로봇 외곽 안의 점도 지운다 (footprint.py). 외곽은 브링업이 모델 내비게이션 YAML 에서 읽어 `footprint` 로 넘긴다(시작 때만).
  몸체 안에는 실제 장애물이 있을 수 없고, 그 점이 costmap 장애물·작업대 도킹 여유 부족이 되었다.
- 구역·외곽이 없고 외톨이 점 지우기도 꺼졌으면 받은 메시지를 그대로 낸다 (TF 도 보지 않음).
- 스캔 프레임 → 몸체 프레임은 /tf_static 에서만 읽는다 (라이다는 고정 관절). /tf(주행 TF, 수십 Hz)를 파이썬에서 풀지 않으려는 것이다.
  관제 센서 장착 위치를 바꾸면 robot_state_publisher 가 /tf_static 을 다시 내고 그때 다시 구한다.
  아직 TF 가 없으면 지우지 않고 그대로 낸다 (스캔을 끊으면 주행·위치 추정이 멈춘다). 계산은 geometry.py.
"""

from __future__ import annotations

from typing import List, Optional, Tuple

import numpy as np
import rclpy
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException

from .footprint import FootprintError, FootprintPolygon, parse_footprint
from .geometry import PlanarTransform, beam_directions, mask_ranges
from .isolated import isolated_beams
from .regions import MaskConfig, RegionError, config_to_json, load_first_config, parse_mask_config

# 빔 방향 캐시 열쇠: (프레임, angle_min, angle_increment, 빔 수)
GeometryKey = Tuple[str, float, float, int]


class ScanMaskNode(Node):
    def __init__(self) -> None:
        super().__init__('scan_mask')
        self._base_frame_param = str(self.declare_parameter('base_frame', 'base_link').value)
        regions_file = str(self.declare_parameter('regions_file', '').value)
        default_file = str(self.declare_parameter('default_regions_file', '').value)
        initial_json = str(self.declare_parameter('regions_json', '').value)
        # 형식이 달라도(목록으로 읽힌 값) 노드가 죽지 않게 타입을 묶지 않는다. 이 노드가 죽으면 그 뒤 주행·지도 라이다가 다 멈춘다
        footprint_value = self.declare_parameter(
            'footprint', '', ParameterDescriptor(dynamic_typing=True, description='Nav2 footprint "[[x, y], ...]"')).value
        self._footprint = self._initial_footprint(footprint_value if isinstance(footprint_value, str) else f'<{type(footprint_value).__name__}>')
        self._config = self._initial_config(initial_json, [regions_file, default_file])
        self.get_logger().info(self._isolated_summary())
        self.set_parameters([Parameter('regions_json', value=config_to_json(self._config))])
        self.add_on_set_parameters_callback(self._on_set_parameters)

        self._buffer = Buffer()
        self._transform: Optional[PlanarTransform] = None
        self._transform_frame = ''
        self._directions: Optional[Tuple[np.ndarray, np.ndarray]] = None
        self._directions_key: Optional[GeometryKey] = None
        self._warned_missing_tf = False

        # 받는 쪽은 laser_filters(reliable)·costmap(best effort)·관제 등 섞여 있어 reliable 로 낸다 (best effort 구독도 받는다)
        self._publisher = self.create_publisher(LaserScan, 'scan_masked', 10)
        static_qos = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(TFMessage, '/tf_static', self._on_tf_static, static_qos)
        self.create_subscription(LaserScan, 'scan', self._on_scan, qos_profile_sensor_data)

    @property
    def _base_frame(self) -> str:
        return self._config.frame or self._base_frame_param

    def _initial_config(self, initial_json: str, paths: List[str]) -> MaskConfig:
        if initial_json.strip():
            try:
                return parse_mask_config(initial_json)
            except RegionError as error:
                self.get_logger().error(f'regions_json ignored: {error}')
        path, config, errors = load_first_config(paths)
        for error in errors:
            self.get_logger().error(f'mask file ignored: {error}')
        source = path or 'none'
        self.get_logger().info(f'{len(config.active_polygons)} active mask region(s) from {source}')
        return config

    def _initial_footprint(self, text: str) -> Optional[FootprintPolygon]:
        try:
            footprint = parse_footprint(text)
        except FootprintError as error:
            # 외곽을 못 읽어도 스캔은 계속 낸다 (구역·외톨이 점만 지운다)
            self.get_logger().error(f'footprint ignored: {error}')
            return None
        if footprint is None:
            self.get_logger().info('no robot footprint: points inside the body are kept')
        else:
            self.get_logger().info(f'points inside the robot footprint are removed: {[list(point) for point in footprint]}')
        return footprint

    def _isolated_summary(self) -> str:
        isolated = self._config.isolated
        if not isolated.enabled:
            return 'isolated points kept'
        return (f'isolated clusters <= {isolated.max_cluster_points} point(s) removed '
                f'(gap {isolated.max_gap} m, within {isolated.max_range} m)')

    def _on_set_parameters(self, parameters: List[Parameter]) -> SetParametersResult:
        for parameter in parameters:
            if parameter.name in ('base_frame', 'footprint'):
                return SetParametersResult(successful=False, reason=f'{parameter.name} is fixed at start')
            if parameter.name != 'regions_json':
                continue
            try:
                config = parse_mask_config(str(parameter.value or ''))
            except RegionError as error:
                return SetParametersResult(successful=False, reason=str(error))
            frame_changed = (config.frame or self._base_frame_param) != self._base_frame
            self._config = config
            if frame_changed:
                self._transform = None
                self._transform_frame = ''
            self.get_logger().info(f'mask regions updated: {len(config.active_polygons)} active, {self._isolated_summary()}')
        return SetParametersResult(successful=True)

    def _on_tf_static(self, message: TFMessage) -> None:
        for transform in message.transforms:
            self._buffer.set_transform_static(transform, 'tf_static')
        # 장착 위치가 바뀌었을 수 있으니 다음 스캔에서 다시 구한다
        self._transform = None
        self._transform_frame = ''

    def _scan_transform(self, frame: str) -> Optional[PlanarTransform]:
        if self._transform is not None and self._transform_frame == frame:
            return self._transform
        try:
            stamped = self._buffer.lookup_transform(self._base_frame, frame, Time())
        except TransformException as error:
            if not self._warned_missing_tf:
                self.get_logger().warning(f'no static TF {self._base_frame} <- {frame} yet, passing scans through: {error}')
                self._warned_missing_tf = True
            return None
        translation, rotation = stamped.transform.translation, stamped.transform.rotation
        self._transform = PlanarTransform.from_translation_quaternion(
            (translation.x, translation.y, translation.z), (rotation.x, rotation.y, rotation.z, rotation.w))
        self._transform_frame = frame
        self._directions_key = None
        if self._warned_missing_tf:
            self.get_logger().info(f'static TF {self._base_frame} <- {frame} found, masking')
            self._warned_missing_tf = False
        return self._transform

    def _beam_directions(self, scan: LaserScan, transform: PlanarTransform) -> Tuple[np.ndarray, np.ndarray]:
        key = (scan.header.frame_id, scan.angle_min, scan.angle_increment, len(scan.ranges))
        if self._directions is None or self._directions_key != key:
            self._directions = beam_directions(scan.angle_min, scan.angle_increment, len(scan.ranges), transform)
            self._directions_key = key
        return self._directions

    def _on_scan(self, scan: LaserScan) -> None:
        config = self._config
        ranges: Optional[np.ndarray] = None
        if config.isolated.enabled:
            removed = isolated_beams(scan.ranges, scan.angle_increment, scan.range_min, scan.range_max, config.isolated)
            if removed.any():
                ranges = np.asarray(scan.ranges, dtype=np.float32).copy()
                ranges[removed] = np.nan
        polygons = config.active_polygons + ([self._footprint] if self._footprint else [])
        transform = self._scan_transform(scan.header.frame_id) if polygons else None
        if transform is not None:
            directions = self._beam_directions(scan, transform)
            ranges, _ = mask_ranges(scan.ranges if ranges is None else ranges, directions, transform, polygons,
                                    scan.range_min, scan.range_max)
        if ranges is not None:
            scan.ranges = ranges.tolist()
        self._publisher.publish(scan)


def main() -> None:
    rclpy.init()
    node = ScanMaskNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

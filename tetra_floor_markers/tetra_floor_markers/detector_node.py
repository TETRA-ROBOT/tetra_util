"""바닥 표식 검출 노드 (tetra_floor_marker_detector).

카메라 영상에서 QR·1D 바코드·AprilTag(36h11)를 찾아 카메라 광학 프레임 기준 자세를 JSON 으로 낸다.
관제 API 가 '바닥 표식 위치 보정'을 켤 때 ros2 run 으로 띄우고, TF·등록된 지도 자세와 묶어 AMCL 을 바로잡는다.
처리한 프레임마다 검출이 없어도 한 번씩 낸다 (API 가 살아 있음과 카메라 보정 여부를 이것으로 안다).
"""

import json
import time
from typing import Dict, List, Optional, Union

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge, CvBridgeError
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from tetra_floor_markers.detection_report import CameraModel, SizeDefaults, build_report
from tetra_floor_markers.marker_detection import MarkerDetector
from tetra_floor_markers.marker_specs import MarkerSpecs, parse_kinds, parse_marker_specs
from tetra_floor_markers.topics import camera_info_topic_for

OUTPUT_TOPIC = '/floor_markers/detections'


class DetectorSettings:
    """실행 중에 바꿀 수 있는 값. 파라미터 콜백이 모두 확인한 뒤에만 통째로 바꾼다."""

    def __init__(self, kinds: List[str], marker_specs: MarkerSpecs, size_defaults: SizeDefaults,
                 max_rate_hz: float) -> None:
        self.kinds = kinds
        self.marker_specs = marker_specs
        self.size_defaults = size_defaults
        self.max_rate_hz = max_rate_hz


ParameterValue = Union[str, float, int]


def _positive(name: str, value: ParameterValue) -> float:
    # 'ros2 run ... -p default_size:=1' 처럼 정수로 와도 받는다 (dynamic_typing)
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not value > 0.0:
        raise ValueError(f'{name} must be > 0, got {value}')
    return float(value)


def settings_from_values(values: Dict[str, ParameterValue]) -> DetectorSettings:
    """파라미터 값 묶음을 확인해 설정으로 만든다. 잘못된 값이면 ValueError."""
    return DetectorSettings(
        kinds=parse_kinds(str(values['kinds'])),
        marker_specs=parse_marker_specs(str(values['marker_specs'])),
        size_defaults=SizeDefaults(_positive('default_size', values['default_size']),
                                   _positive('default_barcode_height_ratio', values['default_barcode_height_ratio'])),
        max_rate_hz=_positive('max_rate_hz', values['max_rate_hz']))


def image_to_gray(bridge: CvBridge, image_message: Image) -> np.ndarray:
    """어떤 인코딩이 와도 8 bit 흑백으로. cv_bridge 가 mono8 로 못 바꾸는 인코딩은 직접 바꾼다."""
    try:
        return bridge.imgmsg_to_cv2(image_message, desired_encoding='mono8')
    except CvBridgeError:
        raw_image = bridge.imgmsg_to_cv2(image_message, desired_encoding='passthrough')
    if raw_image.dtype != np.uint8:
        raw_image = cv2.normalize(raw_image, None, 0, 255, cv2.NORM_MINMAX).astype(np.uint8)
    if raw_image.ndim == 3 and raw_image.shape[2] == 2:
        return cv2.cvtColor(raw_image, cv2.COLOR_YUV2GRAY_YUYV)
    if raw_image.ndim == 3:
        return cv2.cvtColor(raw_image[:, :, :3], cv2.COLOR_BGR2GRAY)
    return raw_image


class FloorMarkerDetectorNode(Node):

    def __init__(self) -> None:
        super().__init__('tetra_floor_marker_detector')
        read_only = ParameterDescriptor(read_only=True)
        number = ParameterDescriptor(dynamic_typing=True)
        image_topic = self.declare_parameter('image_topic', '/camera/image_raw', read_only).value
        info_topic = self.declare_parameter('camera_info_topic', '', read_only).value or camera_info_topic_for(image_topic)
        initial_values = {
            'kinds': self.declare_parameter('kinds', 'QR,BARCODE,APRILTAG').value,
            'default_size': self.declare_parameter('default_size', 0.15, number).value,
            'default_barcode_height_ratio': self.declare_parameter('default_barcode_height_ratio', 0.4, number).value,
            'marker_specs': self.declare_parameter('marker_specs', '{}').value,
            'max_rate_hz': self.declare_parameter('max_rate_hz', 5.0, number).value,
        }
        self.settings = settings_from_values(initial_values)
        self.detector = MarkerDetector()
        for kind in self.detector.unavailable_kinds:
            self.get_logger().warning(f'{kind} detection is not available in this OpenCV build; skipping it')
        self.bridge = CvBridge()
        self.camera_model: Optional[CameraModel] = None
        self.last_processed_monotonic = -float('inf')
        self.add_on_set_parameters_callback(self.on_set_parameters)
        self.publisher = self.create_publisher(
            String, OUTPUT_TOPIC, QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE))
        # 최신 프레임만 처리하면 되므로 쌓아 두지 않는다 (밀린 프레임은 지연만 늘린다)
        sensor_qos = QoSProfile(depth=1, reliability=qos_profile_sensor_data.reliability,
                                durability=qos_profile_sensor_data.durability, history=qos_profile_sensor_data.history)
        self.create_subscription(Image, image_topic, self.on_image, sensor_qos)
        self.create_subscription(CameraInfo, info_topic, self.on_camera_info, qos_profile_sensor_data)
        self.get_logger().info(
            f'image {image_topic}, camera_info {info_topic} -> {OUTPUT_TOPIC} '
            f'(kinds {self.settings.kinds}, max {self.settings.max_rate_hz} Hz)')

    def on_set_parameters(self, parameters: List[Parameter]) -> SetParametersResult:
        """하나라도 잘못되면 아무것도 바꾸지 않고 거부한다 (반쯤 바뀐 설정으로 틀린 크기를 쓰지 않게)."""
        values = {name: self.get_parameter(name).value for name in
                  ('kinds', 'default_size', 'default_barcode_height_ratio', 'marker_specs', 'max_rate_hz')}
        for parameter in parameters:
            if parameter.name in values:
                values[parameter.name] = parameter.value
        try:
            new_settings = settings_from_values(values)
        except (ValueError, TypeError) as invalid_value:
            return SetParametersResult(successful=False, reason=str(invalid_value))
        self.settings = new_settings
        return SetParametersResult(successful=True)

    def on_camera_info(self, info_message: CameraInfo) -> None:
        # numpy 배열을 파이썬 float 목록으로 바꿔 둔다 (JSON 으로 낼 값에 numpy 형이 섞이지 않게)
        self.camera_model = CameraModel(info_message.header.frame_id, [float(value) for value in info_message.k],
                                        [float(value) for value in info_message.d])

    def on_image(self, image_message: Image) -> None:
        # CPU 를 아끼려고 max_rate_hz 보다 자주 오는 프레임은 버린다
        now_monotonic = time.monotonic()
        if now_monotonic - self.last_processed_monotonic < 1.0 / self.settings.max_rate_hz:
            return
        self.last_processed_monotonic = now_monotonic
        try:
            gray_image = image_to_gray(self.bridge, image_message)
        except (CvBridgeError, cv2.error, ValueError) as conversion_error:
            self.get_logger().warning(f'cannot convert image ({image_message.encoding}): {conversion_error}',
                                      throttle_duration_sec=10.0)
            return
        settings = self.settings
        raw_detections = self.detector.detect(gray_image, settings.kinds)
        image_stamp = image_message.header.stamp
        latency_ns = self.get_clock().now().nanoseconds - (image_stamp.sec * 1_000_000_000 + image_stamp.nanosec)
        report = build_report(
            image_message.header.frame_id, (image_stamp.sec, image_stamp.nanosec), latency_ns / 1e6,
            (gray_image.shape[1], gray_image.shape[0]), self.camera_model, raw_detections,
            settings.marker_specs, settings.size_defaults)
        self.publisher.publish(String(data=json.dumps(report)))


def main(args: Optional[List[str]] = None) -> None:
    rclpy.init(args=args)
    node = FloorMarkerDetectorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

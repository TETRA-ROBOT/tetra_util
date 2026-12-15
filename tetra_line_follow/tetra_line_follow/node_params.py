"""노드 파라미터. 관제 API 가 'ros2 run ... --ros-args -p 이름:=값' 으로 띄우고, 색·폭·허용 범위는 실행 중 set_parameters 로 바꾼다
(TetraSingleManagement line-follow-process.ts)."""

from dataclasses import dataclass
from typing import List, Optional, Tuple

from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
from rclpy.node import Node
from rclpy.parameter import Parameter

from tetra_line_follow.pipeline import DetectionSettings
from tetra_line_follow.settings_rules import RUNTIME_NAMES, apply_updates, camera_info_topic_for


@dataclass(frozen=True)
class NodeConfig:
    image_topic: str
    camera_info_topic: str
    base_frame: str
    global_frame: str
    process_rate_hz: float
    debug_rate_hz: float


def read_config(node: Node) -> Tuple[NodeConfig, DetectionSettings]:
    number = ParameterDescriptor(dynamic_typing=True)

    def text(name: str, default: str) -> str:
        return str(node.declare_parameter(name, default).value)

    def real(name: str, default: float) -> float:
        # '-p width_m:=1' 처럼 정수로 와도 받는다
        return float(node.declare_parameter(name, default, number).value)

    image_topic = text('image_topic', '/camera1/color/image_raw')
    config = NodeConfig(
        image_topic=image_topic,
        camera_info_topic=text('camera_info_topic', '') or camera_info_topic_for(image_topic),
        base_frame=text('base_frame', 'base_footprint'),
        global_frame=text('global_frame', 'map'),
        process_rate_hz=max(1.0, min(30.0, real('process_rate_hz', 10.0))),
        debug_rate_hz=max(0.5, min(15.0, real('debug_rate_hz', 5.0))))
    requested = DetectionSettings(
        color=text('color', 'yellow'), width_m=real('width_m', 0.05),
        tolerance=real('tolerance', 0.5), max_range_m=real('max_range_m', 2.5))
    settings, error = apply_updates(DetectionSettings(), _as_updates(requested))
    if error:
        node.get_logger().warn(f'start parameter ignored: {error}')
        settings = DetectionSettings()
    return config, settings


def _as_updates(settings: DetectionSettings) -> dict:
    return {'color': settings.color, 'width_m': settings.width_m, 'tolerance': settings.tolerance,
            'max_range_m': settings.max_range_m}


def runtime_updates(parameters: List[Parameter]) -> dict:
    """set_parameters 요청 중 실행 중 바꿀 수 있는 것만"""
    return {p.name: p.value for p in parameters if p.name in RUNTIME_NAMES}


def result_of(error: Optional[str]) -> SetParametersResult:
    return SetParametersResult(successful=error is None, reason=error or '')

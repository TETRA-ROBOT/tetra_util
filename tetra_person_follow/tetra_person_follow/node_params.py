"""노드 파라미터 읽기. 관제 API 가 'ros2 run ... --ros-args -p 이름:=값' 으로 넘긴다 (TetraSingleManagement person-follow-process.ts)."""

import math
import os
from dataclasses import dataclass
from typing import Optional, Tuple

from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node

from tetra_person_follow.camera_people import find_model_files
from tetra_person_follow.status_report import camera_info_topic_for
from tetra_person_follow.tracker import TrackerParams


@dataclass(frozen=True)
class FollowerConfig:
    mode: str
    scan_topic: str
    color_topic: str
    color_info_topic: str
    depth_topic: str
    depth_info_topic: str
    base_frame: str
    track_frame: str
    global_frame: str
    model_files: Optional[Tuple[str, str]]
    camera_rate_hz: float
    max_range: float
    tracker: TrackerParams


def _share_dir() -> Optional[str]:
    try:
        from ament_index_python.packages import get_package_share_directory
        return get_package_share_directory('tetra_person_follow')
    except Exception:  # noqa: BLE001 - 설치 없이(소스에서) 돌릴 때는 share 가 없다
        return None


def read_config(node: Node) -> FollowerConfig:
    number = ParameterDescriptor(dynamic_typing=True)

    def text(name: str, default: str) -> str:
        return str(node.declare_parameter(name, default).value)

    def real(name: str, default: float) -> float:
        # '-p lock_max_range:=2' 처럼 정수로 와도 받는다
        return float(node.declare_parameter(name, default, number).value)

    color_topic = text('color_topic', '/camera1/color/image_raw')
    depth_topic = text('depth_topic', '/camera1/depth/image_rect_raw')
    model_files = find_model_files(text('model_dir', ''), os.environ.get('TETRA_PERSON_MODEL_DIR'),
                                   os.path.expanduser('~'), _share_dir())
    tracker = TrackerParams(
        lock_max_range=real('lock_max_range', 1.5),
        lock_half_angle=math.radians(real('lock_half_angle_deg', 35.0)),
        ambiguity_margin=real('ambiguity_margin', 0.4),
        lost_timeout=real('lost_timeout', 1.0))
    return FollowerConfig(
        mode=text('mode', 'auto'),
        scan_topic=text('scan_topic', '/scan'),
        color_topic=color_topic,
        color_info_topic=text('color_info_topic', '') or camera_info_topic_for(color_topic),
        depth_topic=depth_topic,
        depth_info_topic=text('depth_info_topic', '') or camera_info_topic_for(depth_topic),
        base_frame=text('base_frame', 'base_link'),
        track_frame=text('track_frame', 'odom'),
        global_frame=text('global_frame', 'map'),
        model_files=model_files,
        camera_rate_hz=max(0.5, min(15.0, real('camera_rate_hz', 8.0))),
        max_range=real('max_range', 6.0),
        tracker=tracker)

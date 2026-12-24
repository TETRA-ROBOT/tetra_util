"""카메라 토픽 이름 규칙 (순수 계산). 관제는 컬러 토픽만 고르고, 깊이·camera_info 이름은 여기서 정한다."""

from dataclasses import dataclass
from typing import List

DEFAULT_COLOR_TOPIC = '/camera1/color/image_raw'


def camera_info_topic_for(image_topic: str) -> str:
    """'/camera1/color/image_raw' → '/camera1/color/camera_info' (image_transport 관례: 마지막 이름만 바꾼다)."""
    namespace, separator, _ = image_topic.rstrip('/').rpartition('/')
    return f'{namespace}/camera_info' if separator else 'camera_info'


def depth_topic_for(color_topic: str) -> str:
    """RealSense '<카메라>/color/image_raw' 의 짝 깊이. 그 모양이 아니면(usb_cam 등) 깊이가 없는 카메라로 보고 ''."""
    parts = color_topic.rstrip('/').split('/')
    if len(parts) < 3 or parts[-2] != 'color':
        return ''
    return '/'.join(parts[:-2] + ['depth', 'image_rect_raw'])


@dataclass(frozen=True)
class CameraTopics:
    color: str
    color_info: str
    depth: str
    depth_info: str


def camera_topics(color_topic: str, depth_topic: str = '', color_info: str = '', depth_info: str = '') -> CameraTopics:
    depth = depth_topic or depth_topic_for(color_topic)
    return CameraTopics(color_topic, color_info or camera_info_topic_for(color_topic), depth,
                        (depth_info or camera_info_topic_for(depth)) if depth else '')


def parse_color_topics(value: str) -> List[str]:
    """쉼표로 이은 컬러 토픽들. 비어 있으면 기본 전방 카메라, 같은 이름은 한 번만."""
    names = [name.strip() for name in value.split(',') if name.strip()]
    return list(dict.fromkeys(names)) or [DEFAULT_COLOR_TOPIC]

"""검출 설정 값 검사 (ROS 없음, test/test_status_and_params.py). 노드 시작 인자와 실행 중 set_parameters 가 같이 쓴다."""

from dataclasses import replace
from typing import Optional, Tuple

from tetra_line_follow.color_spec import is_valid_color
from tetra_line_follow.pipeline import DetectionSettings

WIDTH_RANGE = (0.005, 0.30)
RANGE_RANGE = (0.8, 4.0)
RUNTIME_NAMES = ('color', 'width_m', 'tolerance', 'max_range_m')


def camera_info_topic_for(image_topic: str) -> str:
    """/camera1/color/image_raw → /camera1/color/camera_info"""
    head, _, _ = image_topic.rpartition('/')
    return f'{head}/camera_info' if head else 'camera_info'


def apply_updates(current: DetectionSettings, updates: dict) -> Tuple[DetectionSettings, Optional[str]]:
    """
    @param updates - 이름 → 값 (RUNTIME_NAMES 만)
    @returns (새 설정, 오류 문구 또는 None). 하나라도 틀리면 아무것도 바꾸지 않는다
    """
    changes = {}
    for name, value in updates.items():
        if name == 'color':
            if not isinstance(value, str) or not is_valid_color(value):
                return current, f'color must be a preset name or #rrggbb: {value!r}'
            changes['color'] = value.strip().lower()
            continue
        try:
            number = float(value)
        except (TypeError, ValueError):
            return current, f'{name} must be a number'
        limits = {'width_m': WIDTH_RANGE, 'tolerance': (0.0, 1.0), 'max_range_m': RANGE_RANGE}[name]
        if not limits[0] <= number <= limits[1]:
            return current, f'{name} must be within {limits[0]}~{limits[1]}'
        changes[name] = number
    return replace(current, **changes), None

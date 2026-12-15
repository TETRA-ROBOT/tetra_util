"""/line_follow/status JSON (ROS 없음). 키를 바꾸면 관제 API types/line-follow.types.ts LinePerception 도 같이 고친다."""

import math
from typing import Optional

from tetra_line_follow.line_extract import LineResult
from tetra_line_follow.pipeline import DetectionSettings


def _round(value: float, digits: int = 3) -> float:
    return round(float(value), digits)


def line_json(result: LineResult) -> Optional[dict]:
    line = result.line
    if not result.found or line is None:
        return None
    return {
        'lateral_offset_m': _round(line.offset()),
        'heading_error_rad': _round(line.heading_at(line.x_near)),
        'width_m': _round(line.width_m),
        'length_m': _round(line.length_m),
        'near_m': _round(line.x_near),
        'far_m': _round(line.x_far),
        'end_ahead': bool(line.end_ahead),
    }


def build_status(result: Optional[LineResult], settings: DetectionSettings, sensors: dict, stamp: float) -> dict:
    """
    @param result - 마지막 처리 결과 (영상을 아직 못 받았으면 None)
    @param sensors - {image: {topic, alive, rate_hz}, camera_info: bool, tf_ok: bool}
    @returns found 가 거짓이면 lost_reason 에 까닭 (no_image·no_camera_info·no_tf·no_color·width_mismatch·too_short·too_far·crosswise·bad_color·no_floor_view)
    """
    reason = _sensor_reason(sensors)
    found = reason is None and result is not None and result.found
    if reason is None:
        reason = 'no_image' if result is None else (None if result.found else result.reason)
    return {
        'found': found,
        'lost_reason': reason,
        'confidence': _round(result.confidence if found and result else 0.0),
        'line': line_json(result) if found and result else None,
        'candidates': len(result.candidates) if result else 0,
        'settings': {
            'color': settings.color, 'width_m': _round(settings.width_m),
            'tolerance': _round(settings.tolerance, 2), 'max_range_m': _round(settings.max_range_m, 2),
        },
        'sensors': sensors,
        'stamp': stamp if math.isfinite(stamp) else 0.0,
    }


def _sensor_reason(sensors: dict) -> Optional[str]:
    if not sensors.get('image', {}).get('alive'):
        return 'no_image'
    if not sensors.get('camera_info'):
        return 'no_camera_info'
    if not sensors.get('tf_ok'):
        return 'no_tf'
    return None

"""/person_follow/status JSON 만들기 (순수 계산). 관제 API 가 이 모양에 기대므로 키를 바꾸면 API 도 같이 고친다."""

import math
from dataclasses import dataclass
from typing import Dict, Optional, Union

from tetra_person_follow.geometry import Pose2D
from tetra_person_follow.mode_select import ModeDecision
from tetra_person_follow.tracker import TrackSnapshot

JsonValue = Union[None, bool, int, float, str, Dict[str, object]]


def camera_info_topic_for(image_topic: str) -> str:
    """'/camera1/color/image_raw' → '/camera1/color/camera_info' (image_transport 관례: 마지막 이름만 바꾼다)."""
    namespace, separator, _ = image_topic.rstrip('/').rpartition('/')
    return f'{namespace}/camera_info' if separator else 'camera_info'


@dataclass(frozen=True)
class StreamState:
    topic: str
    alive: bool
    rate_hz: float
    has_info: Optional[bool] = None

    def to_json(self) -> Dict[str, object]:
        result: Dict[str, object] = {'topic': self.topic, 'alive': self.alive, 'rate_hz': round(self.rate_hz, 1)}
        if self.has_info is not None:
            result['has_info'] = self.has_info
        return result


@dataclass(frozen=True)
class SensorReport:
    lidar: StreamState
    color: StreamState
    depth: StreamState
    detector_available: bool
    detector_detail: Optional[str]
    tf_ok: bool

    def to_json(self) -> Dict[str, object]:
        return {
            'lidar': self.lidar.to_json(),
            'color': self.color.to_json(),
            'depth': self.depth.to_json(),
            'detector': {'available': self.detector_available,
                         'kind': 'mobilenet_ssd' if self.detector_available else None,
                         'detail': self.detector_detail},
            'tf_ok': self.tf_ok,
        }


def _rounded(value: Optional[float], digits: int = 3) -> Optional[float]:
    return None if value is None or not math.isfinite(value) else round(value, digits)


def target_json(track: TrackSnapshot, track_in_base: Pose2D, track_in_global: Optional[Pose2D],
                now: float) -> Dict[str, object]:
    """track 프레임 추적값 → 거리·방위(base)와 지도 좌표(global, TF 가 없으면 null)."""
    bx, by = track_in_base.apply(track.x, track.y)
    gx, gy = track_in_global.apply(track.x, track.y) if track_in_global is not None else (None, None)
    return {
        'id': track.track_id,
        'x': _rounded(gx), 'y': _rounded(gy),
        'distance': _rounded(math.hypot(bx, by)),
        'bearing': _rounded(math.atan2(by, bx)),
        'confidence': _rounded(min(1.0, max(0.0, track.confidence)), 2),
        'age_s': _rounded(max(0.0, now - track.last_seen), 2),
        'source': track.source,
    }


def build_status(state: str, requested_mode: str, decision: ModeDecision, lost_reason: Optional[str],
                 sensors: SensorReport, target: Optional[Dict[str, object]], candidates: int,
                 stamp: float) -> Dict[str, object]:
    return {
        'state': state,
        'mode': decision.mode,
        'requested_mode': requested_mode,
        'mode_reason': decision.reason,
        'degraded_from': decision.degraded_from,
        'lost_reason': lost_reason,
        'sensors': sensors.to_json(),
        'target': target,
        'candidates': candidates,
        'stamp': round(stamp, 3),
    }

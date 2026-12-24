"""/person_follow/status JSON 만들기 (순수 계산). 관제 API 가 이 모양에 기대므로 키를 바꾸면 API 도 같이 고친다."""

import math
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple, Union

from tetra_person_follow.geometry import Pose2D
from tetra_person_follow.mode_select import ModeDecision
from tetra_person_follow.tracker import TrackSnapshot

JsonValue = Union[None, bool, int, float, str, Dict[str, object]]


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
class CameraReport:
    """고른 카메라 한 대의 상태. people·feet 은 방금 그 카메라가 본 사람 상자·발의 수."""
    color: StreamState
    depth: StreamState
    tf_ok: bool
    people: int = 0
    feet: int = 0

    @property
    def reason(self) -> Optional[str]:
        """이 카메라로 사람을 볼 수 없는 첫 이유. 깊이는 없어도 된다 (라이다와 묶거나 발 끝을 바닥에 내려 쓴다)."""
        if not self.color.alive:
            return 'no_camera'
        if not self.color.has_info:
            return 'no_camera_info'
        return None if self.tf_ok else 'no_tf'

    @property
    def ready(self) -> bool:
        return self.reason is None

    def to_json(self) -> Dict[str, object]:
        return {'topic': self.color.topic, 'ready': self.ready, 'reason': self.reason,
                'rate_hz': round(self.color.rate_hz, 1), 'depth': self.depth.alive and bool(self.depth.has_info),
                'people': self.people, 'feet': self.feet}


@dataclass(frozen=True)
class SensorReport:
    lidar: StreamState
    color: StreamState
    depth: StreamState
    detector_available: bool
    detector_detail: Optional[str]
    tf_ok: bool
    cameras: Tuple[CameraReport, ...] = ()

    def to_json(self) -> Dict[str, object]:
        return {
            'lidar': self.lidar.to_json(),
            'color': self.color.to_json(),
            'depth': self.depth.to_json(),
            'cameras': [camera.to_json() for camera in self.cameras],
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
    feet: List[Dict[str, Optional[float]]] = []
    if track_in_global is not None:
        feet = [{'x': _rounded(fx), 'y': _rounded(fy)} for fx, fy in (track_in_global.apply(*foot) for foot in track.feet)]
    return {
        'id': track.track_id,
        'x': _rounded(gx), 'y': _rounded(gy),
        'distance': _rounded(math.hypot(bx, by)),
        'bearing': _rounded(math.atan2(by, bx)),
        'confidence': _rounded(min(1.0, max(0.0, track.confidence)), 2),
        'age_s': _rounded(max(0.0, now - track.last_seen), 2),
        'source': track.source,
        'feet': feet,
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

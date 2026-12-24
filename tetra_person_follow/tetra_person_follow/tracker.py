"""잠근 사람 한 명 따라 보기 (순수 계산).

- 잠금: 앞쪽(±lock_half_angle, lock_max_range 안)에서 잠글 수 있는 가장 가까운 후보. 비슷한 거리(ambiguity_margin 안)에
  떨어져 선 다른 사람이 있으면 누구를 따라갈지 모르므로 거절한다.
- 추적: track 프레임(odom)의 등속 칼만 필터. AMCL 보정으로 map 이 튀어도 사람 위치가 튀지 않게 odom 에서 본다.
  예측 위치 가까이(gate)의 후보 중 가장 가까운 것을 붙인다. 카메라 색 히스토그램이 있으면 다른 옷의 후보는 버린다.
- 놓침: 믿을 만한 검출이 lost_timeout 동안 없거나, 구별할 수 없는 후보 둘이 ambiguous_timeout 넘게 겹치면 lost.
  lost 는 다시 잠글 때까지 그대로다 (관제가 로봇을 세운다).
"""

import math
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

import numpy as np

from tetra_person_follow.camera_people import histogram_distance
from tetra_person_follow.fusion import Detection


@dataclass(frozen=True)
class TrackerParams:
    lock_max_range: float = 1.5
    lock_half_angle: float = math.radians(35.0)
    ambiguity_margin: float = 0.4
    lost_timeout: float = 1.0
    ambiguous_timeout: float = 0.5
    gate_base: float = 0.6
    gate_growth: float = 1.0
    gate_max: float = 1.5
    min_confident: float = 0.3
    appearance_max: float = 0.6
    appearance_decisive: float = 0.15
    distinct_separation: float = 0.5
    tie_margin: float = 0.15
    accel_sigma: float = 2.0
    max_speed: float = 2.5


@dataclass(frozen=True)
class TrackInput:
    """검출 하나 + 그 track 프레임 좌표 (잠금 판단은 base, 추적은 track 프레임)."""
    x: float
    y: float
    detection: Detection
    feet: Tuple[Tuple[float, float], ...] = ()


def select_lock_target(inputs: Sequence[TrackInput], params: TrackerParams) -> Tuple[Optional[TrackInput], str]:
    """@returns (잠글 후보, 'locked') 또는 (None, no_person | not_confirmed | ambiguous)."""
    in_front = [item for item in inputs
                if item.detection.distance <= params.lock_max_range
                and abs(item.detection.bearing) <= params.lock_half_angle]
    lockable = sorted((item for item in in_front if item.detection.lockable), key=lambda item: item.detection.distance)
    if not lockable:
        return None, ('not_confirmed' if in_front else 'no_person')
    nearest = lockable[0]
    for other in lockable[1:]:
        separated = math.dist((other.x, other.y), (nearest.x, nearest.y)) > params.distinct_separation
        if separated and other.detection.distance - nearest.detection.distance < params.ambiguity_margin:
            return None, 'ambiguous'
    return nearest, 'locked'


class ConstantVelocityKalman:
    def __init__(self, x: float, y: float, position_sigma: float) -> None:
        self.state = np.array([x, y, 0.0, 0.0])
        self.covariance = np.diag([position_sigma ** 2, position_sigma ** 2, 1.0, 1.0])

    def predict(self, dt: float, accel_sigma: float) -> None:
        if dt <= 0.0:
            return
        transition = np.eye(4)
        transition[0, 2] = transition[1, 3] = dt
        g = np.array([dt * dt / 2.0, dt * dt / 2.0, dt, dt])
        noise = np.zeros((4, 4))
        for axis in (0, 1):
            idx = [axis, axis + 2]
            gv = np.array([g[axis], g[axis + 2]])
            noise[np.ix_(idx, idx)] = np.outer(gv, gv) * accel_sigma ** 2
        self.state = transition @ self.state
        self.covariance = transition @ self.covariance @ transition.T + noise

    def update(self, x: float, y: float, sigma: float, max_speed: float) -> None:
        observe = np.array([[1.0, 0, 0, 0], [0, 1.0, 0, 0]])
        innovation = np.array([x, y]) - observe @ self.state
        innovation_cov = observe @ self.covariance @ observe.T + np.eye(2) * sigma ** 2
        gain = self.covariance @ observe.T @ np.linalg.inv(innovation_cov)
        self.state = self.state + gain @ innovation
        self.covariance = (np.eye(4) - gain @ observe) @ self.covariance
        speed = math.hypot(self.state[2], self.state[3])
        # 한 번 잘못 붙은 검출로 속도가 튀면 예측이 엉뚱한 곳으로 가 gate 밖으로 놓친다. 사람 걸음으로 자른다
        if speed > max_speed:
            self.state[2:] *= max_speed / speed


@dataclass
class TrackSnapshot:
    track_id: int
    x: float
    y: float
    vx: float
    vy: float
    confidence: float
    last_seen: float
    source: str
    # 마지막으로 본 발 자리 (track 프레임, 0~2 개)
    feet: Tuple[Tuple[float, float], ...] = ()


@dataclass
class _Track:
    track_id: int
    filter: ConstantVelocityKalman
    last_update: float
    last_seen: float
    confidence: float
    source: str
    appearance: Optional[np.ndarray] = None
    ambiguous_since: Optional[float] = None
    feet: Tuple[Tuple[float, float], ...] = ()


def _measurement_sigma(detection: Detection) -> float:
    # 라이다는 cm 단위, 깊이의 발은 수 cm, 상체 깊이는 1 m 에서도 10 cm 남짓 흔들린다
    if detection.source == 'feet':
        return 0.08
    return 0.05 if detection.source in ('lidar', 'fusion') else 0.15


class PersonTracker:
    def __init__(self, params: TrackerParams) -> None:
        self.params = params
        self.state = 'idle'
        self.lost_reason: Optional[str] = None
        self._track: Optional[_Track] = None
        self._next_id = 1

    def release(self) -> None:
        self.state, self.lost_reason, self._track = 'idle', None, None

    def lock(self, inputs: Sequence[TrackInput], now: float) -> str:
        target, reason = select_lock_target(inputs, self.params)
        if target is None:
            return reason
        detection = target.detection
        self._track = _Track(self._next_id, ConstantVelocityKalman(target.x, target.y, _measurement_sigma(detection)),
                             now, now, detection.confidence, detection.source, detection.appearance,
                             feet=target.feet)
        self._next_id += 1
        self.state, self.lost_reason = 'locked', None
        return 'locked'

    def mark_lost(self, reason: str) -> None:
        if self.state == 'locked':
            self.state, self.lost_reason = 'lost', reason

    def check_timeout(self, now: float) -> None:
        """스캔이 아예 안 와 update 가 불리지 않아도 놓침을 알 수 있게 타이머가 부른다."""
        track = self._track
        if self.state == 'locked' and track is not None and now - track.last_seen > self.params.lost_timeout:
            self.mark_lost('not_seen')

    def snapshot(self) -> Optional[TrackSnapshot]:
        track = self._track
        if track is None:
            return None
        x, y, vx, vy = (float(value) for value in track.filter.state)
        return TrackSnapshot(track.track_id, x, y, vx, vy, track.confidence, track.last_seen, track.source,
                             track.feet)

    def _gated(self, inputs: Sequence[TrackInput], track: _Track, now: float) -> List[Tuple[float, TrackInput]]:
        gate = min(self.params.gate_max, self.params.gate_base + self.params.gate_growth * (now - track.last_seen))
        px, py = track.filter.state[0], track.filter.state[1]
        gated = []
        for item in inputs:
            distance = math.hypot(item.x - px, item.y - py)
            if distance > gate:
                continue
            appearance = item.detection.appearance
            if track.appearance is not None and appearance is not None \
                    and histogram_distance(track.appearance, appearance) > self.params.appearance_max:
                continue
            gated.append((distance, item))
        return sorted(gated, key=lambda pair: pair[0])

    def _is_tie(self, gated: List[Tuple[float, TrackInput]], track: _Track) -> bool:
        if len(gated) < 2:
            return False
        (d0, first), (d1, second) = gated[0], gated[1]
        if math.dist((first.x, first.y), (second.x, second.y)) <= self.params.distinct_separation:
            return False
        if d1 - d0 >= self.params.tie_margin:
            return False
        a0, a1 = first.detection.appearance, second.detection.appearance
        if track.appearance is not None and a0 is not None and a1 is not None:
            # 둘 다 옷 색이 보이면 더 닮은 쪽이 분명할 때 고른다
            h0, h1 = histogram_distance(track.appearance, a0), histogram_distance(track.appearance, a1)
            return abs(h0 - h1) < self.params.appearance_decisive
        return True

    def update(self, inputs: Sequence[TrackInput], now: float) -> None:
        track = self._track
        if self.state != 'locked' or track is None:
            return
        track.filter.predict(now - track.last_update, self.params.accel_sigma)
        track.last_update = max(track.last_update, now)
        gated = self._gated(inputs, track, now)
        if self._is_tie(gated, track):
            track.ambiguous_since = track.ambiguous_since if track.ambiguous_since is not None else now
            if now - track.ambiguous_since > self.params.ambiguous_timeout:
                self.mark_lost('ambiguous')
            return
        if gated:
            track.ambiguous_since = None
            self._apply(track, gated[0][1], now)
        self.check_timeout(now)

    def _apply(self, track: _Track, item: TrackInput, now: float) -> None:
        detection = item.detection
        confident = detection.confidence >= self.params.min_confident
        # 낮은 신뢰(시야 안인데 사람 상자가 없는 라이다 후보)는 위치만 살짝 반영하고 '봤음'으로 치지 않는다
        sigma = _measurement_sigma(detection) * (1.0 if confident else 3.0)
        track.filter.update(item.x, item.y, sigma, self.params.max_speed)
        track.confidence = 0.7 * track.confidence + 0.3 * detection.confidence
        if not confident:
            return
        track.last_seen, track.source, track.feet = now, detection.source, item.feet
        if detection.appearance is not None:
            track.appearance = detection.appearance if track.appearance is None \
                else 0.9 * track.appearance + 0.1 * detection.appearance

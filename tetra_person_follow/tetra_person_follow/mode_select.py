"""어떤 센서로 사람을 볼지 고르기 (순수 계산).

자동(auto)은 지금 실제로 들어오는 입력으로 정한다: fusion > camera > lidar.
- fusion: 라이다 + 컬러 영상 + 컬러 내부 파라미터 + 검출 모델 + TF. 위치는 라이다, 사람 확인은 카메라.
- camera: 컬러 + 깊이 + 두 내부 파라미터 + 모델 + TF (라이다가 없을 때만 뽑힌다).
- lidar: 스캔 + TF.
라이다와 카메라가 다 살아 있으면 늘 fusion 이 되므로 camera 와 lidar 의 순서는 '한쪽만 살아 있을 때'만 뜻이 있다.

올리기(lidar → fusion)는 입력이 3 초 넘게 이어서 살아 있어야 한다: 깜박이는 카메라로 모드가 오가지 않게.
내리기는 바로 하고 degraded_from 에 원래 모드를 남긴다. 관리자가 정한 모드(forced)가 안 되면 몰래 바꾸지 않고 none.
"""

from collections import deque
from dataclasses import dataclass
from typing import Deque, Dict, List, Optional, Tuple

MODES_BY_PRIORITY: Tuple[str, ...] = ('fusion', 'camera', 'lidar')
VALID_REQUESTS = ('auto',) + MODES_BY_PRIORITY
RATE_WINDOW_S = 2.0
MAX_SILENCE_S = 1.0
MIN_SCAN_HZ = 3.0
MIN_IMAGE_HZ = 2.0
UPGRADE_HOLD_S = 3.0


class RateMeter:
    """최근 2 초 도착 횟수로 주기를 잰다 (메시지 시각이 아니라 받은 시각: 시계가 다른 센서도 같게 본다)."""

    def __init__(self) -> None:
        self._arrivals: Deque[float] = deque()

    def mark(self, now: float) -> None:
        self._arrivals.append(now)
        self._trim(now)

    def _trim(self, now: float) -> None:
        while self._arrivals and now - self._arrivals[0] > RATE_WINDOW_S:
            self._arrivals.popleft()

    def rate(self, now: float) -> float:
        self._trim(now)
        return len(self._arrivals) / RATE_WINDOW_S

    def alive(self, now: float, min_hz: float) -> bool:
        self._trim(now)
        return bool(self._arrivals) and now - self._arrivals[-1] <= MAX_SILENCE_S and self.rate(now) >= min_hz


@dataclass(frozen=True)
class SensorHealth:
    lidar: bool
    color: bool
    color_info: bool
    depth: bool
    depth_info: bool
    detector: bool
    lidar_tf: bool
    camera_tf: bool


def missing_for(mode: str, health: SensorHealth) -> Optional[str]:
    """그 모드에 없는 첫 입력의 이유 코드. 다 있으면 None."""
    checks: Dict[str, List[Tuple[bool, str]]] = {
        'fusion': [(health.lidar, 'no_lidar'), (health.color, 'no_camera'), (health.color_info, 'no_camera_info'),
                   (health.detector, 'no_detector'), (health.lidar_tf and health.camera_tf, 'no_tf')],
        'camera': [(health.color, 'no_camera'), (health.depth, 'no_depth'),
                   (health.color_info and health.depth_info, 'no_camera_info'), (health.detector, 'no_detector'),
                   (health.camera_tf, 'no_tf')],
        'lidar': [(health.lidar, 'no_lidar'), (health.lidar_tf, 'no_tf')],
    }
    for ok, reason in checks[mode]:
        if not ok:
            return reason
    return None


def auto_reason(mode: Optional[str], health: SensorHealth) -> str:
    """자동으로 고른 모드를 왜 골랐는지. lidar 면 fusion 이 안 된 까닭을 준다 (화면이 '카메라 없음' 등을 보인다)."""
    if mode == 'fusion':
        return 'fusion_ready'
    if mode == 'camera':
        return 'no_lidar'
    if mode == 'lidar':
        return missing_for('fusion', health) or 'fusion_ready'
    if not health.lidar and not health.color:
        return 'no_sensor'
    lidar_missing = missing_for('lidar', health)
    return 'no_sensor' if lidar_missing == 'no_lidar' else (lidar_missing or 'no_sensor')


@dataclass(frozen=True)
class ModeDecision:
    mode: str  # fusion | camera | lidar | none
    reason: str
    degraded_from: Optional[str]


def _rank(mode: Optional[str]) -> int:
    return MODES_BY_PRIORITY.index(mode) if mode in MODES_BY_PRIORITY else len(MODES_BY_PRIORITY)


class ModeSelector:
    def __init__(self, requested: str) -> None:
        if requested not in VALID_REQUESTS:
            raise ValueError(f'mode must be one of {VALID_REQUESTS}, got {requested!r}')
        self.requested = requested
        self.current: Optional[str] = None
        self.degraded_from: Optional[str] = None
        self._available_since: Dict[str, Optional[float]] = {mode: None for mode in MODES_BY_PRIORITY}

    def update(self, health: SensorHealth, now: float) -> ModeDecision:
        for mode in MODES_BY_PRIORITY:
            if missing_for(mode, health) is None:
                self._available_since[mode] = self._available_since[mode] if self._available_since[mode] is not None else now
            else:
                self._available_since[mode] = None
        if self.requested != 'auto':
            return self._forced(health)
        chosen = self._choose_auto(now)
        self._switch(chosen)
        return ModeDecision(chosen or 'none', auto_reason(chosen, health), self.degraded_from)

    def _choose_auto(self, now: float) -> Optional[str]:
        for mode in MODES_BY_PRIORITY:
            since = self._available_since[mode]
            if since is None:
                continue
            # 처음 고를 때와 지금 모드 이하로 내려갈 때는 바로, 더 좋은 모드로 올라갈 때만 기다린다
            if self.current is None or _rank(mode) >= _rank(self.current) or now - since >= UPGRADE_HOLD_S:
                return mode
        return None

    def _switch(self, chosen: Optional[str]) -> None:
        if self.current is not None and _rank(chosen) > _rank(self.current):
            self.degraded_from = self.degraded_from or self.current
        if self.degraded_from is not None and _rank(chosen) <= _rank(self.degraded_from):
            self.degraded_from = None
        self.current = chosen

    def _forced(self, health: SensorHealth) -> ModeDecision:
        if missing_for(self.requested, health) is None:
            self.current, self.degraded_from = self.requested, None
            return ModeDecision(self.requested, 'forced', None)
        if self.current == self.requested:
            self.degraded_from = self.requested
        self.current = None
        return ModeDecision('none', 'forced_unavailable', self.degraded_from)

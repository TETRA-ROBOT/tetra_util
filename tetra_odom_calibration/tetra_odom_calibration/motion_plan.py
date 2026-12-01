"""시험 주행 속도와 안전 거리. 느리게 움직여야 바퀴가 미끄러지지 않아 순수한 바퀴 오차만 잰다.

안전 거리는 로봇 외곽(Nav2 footprint)에서 구한다. 예전에는 모든 모델에 base 원점 기준 고정값(앞 0.45 m, 통로 반폭 0.35 m,
회전 반경 0.45 m)을 써서, H(앞 끝 0.434 m, 반폭 0.434 m, 꼭짓점 0.66 m)는 범퍼 1.6 cm 앞에서야 서고, 옆 0.35~0.43 m 의
물체는 통로 밖으로 보고, 제자리 회전 때 꼭짓점이 그리는 원을 보지 않았다.
"""
from dataclasses import dataclass
import json
import math
from typing import Optional, Sequence, Tuple

import numpy as np

Footprint = Tuple[Tuple[float, float], ...]

# 외곽을 못 받았을 때 쓰는 가장 큰 모델(H) 외곽. 작은 모델에는 지나치게 조심스럽지만 어느 모델에서도 닿지 않는다
DEFAULT_FOOTPRINT: Footprint = ((0.434, 0.434), (-0.504, 0.434), (-0.504, -0.434), (0.434, -0.434))


@dataclass(frozen=True)
class MotionLimits:
    linear_speed: float = 0.15     # m/s
    min_linear_speed: float = 0.04
    angular_speed: float = 0.4     # rad/s
    min_angular_speed: float = 0.1
    slow_distance: float = 0.2     # 목표까지 이만큼 남으면 줄인다 (m)
    slow_angle: float = 0.4        # (rad)


@dataclass(frozen=True)
class Clearances:
    """base 원점 기준 안전 거리 (m). footprint_clearances 가 외곽에서 구한다."""
    front_stop: float       # 직진 통로 안 장애물이 이보다 가까우면 멈춘다 (앞 끝 + stop_margin)
    half_width: float       # 직진 통로 반폭 (가장 넓은 옆 + margin)
    rotation_start: float   # 제자리 회전을 시작하려면 이 반지름 안이 비어 있어야 한다 (꼭짓점이 그리는 원 + margin)
    rotation_abort: float   # 도는 중 이 안에 들어오면 멈춘다 (원 + margin/2). 시작 문턱 근처 잡음에 바로 멈추지 않게 낮춘다


def straight_speed(traveled: float, target: float, limits: MotionLimits) -> float:
    """@return 앞으로 보낼 속도. 목표에 닿았으면 0"""
    remaining = target - traveled
    if remaining <= 0.0:
        return 0.0
    scale = min(1.0, remaining / limits.slow_distance)
    return max(limits.min_linear_speed, limits.linear_speed * scale)


def rotation_speed(turned: float, target: float, limits: MotionLimits) -> float:
    """@param turned 지금까지 돈 크기 (부호 없음). @return 각속도 크기. 목표에 닿았으면 0"""
    remaining = target - turned
    if remaining <= 0.0:
        return 0.0
    scale = min(1.0, remaining / limits.slow_angle)
    return max(limits.min_angular_speed, limits.angular_speed * scale)


def parse_footprint(text: str) -> Footprint:
    """Nav2 footprint 문자열 "[[x, y], [x, y], ...]" (base_footprint 기준). 다각형이 아니면 ValueError"""
    try:
        parsed = json.loads(text)
    except (TypeError, ValueError) as error:
        raise ValueError(f'footprint is not a list: {text!r}') from error
    if not isinstance(parsed, list) or len(parsed) < 3:
        raise ValueError(f'footprint needs at least 3 points: {text!r}')
    points = []
    for pair in parsed:
        if not isinstance(pair, list) or len(pair) != 2:
            raise ValueError(f'footprint point is not [x, y]: {pair!r}')
        x, y = float(pair[0]), float(pair[1])
        if not (math.isfinite(x) and math.isfinite(y)):
            raise ValueError(f'footprint point is not finite: {pair!r}')
        points.append((x, y))
    return tuple(points)


def footprint_clearances(footprint: Sequence[Tuple[float, float]], margin: float, stop_margin: float) -> Clearances:
    """외곽 다각형에서 안전 거리를 구한다. 다각형에서 원점에 가장 먼 점은 꼭짓점이라 꼭짓점만 보면 된다.

    @param margin 옆·회전 때 외곽과 장애물 사이에 남길 거리 (m)
    @param stop_margin 직진 중 앞 끝과 장애물 사이에 남길 거리 (m). 스캔 주기·제동 거리만큼 margin 보다 크게 둔다
    """
    margin, stop_margin = max(0.0, margin), max(0.0, stop_margin)
    front = max(0.0, max(x for x, _ in footprint))
    half_width = max(abs(y) for _, y in footprint)
    swept_radius = max(math.hypot(x, y) for x, y in footprint)
    # 로그·상태에 0.6839999 처럼 보이지 않게 0.1 mm 로 자른다
    return Clearances(front_stop=round(front + stop_margin, 4), half_width=round(half_width + margin, 4),
                      rotation_start=round(swept_radius + margin, 4), rotation_abort=round(swept_radius + margin / 2.0, 4))


def load_clearances(footprint_text: str, margin: float, stop_margin: float) -> Tuple[Clearances, str]:
    """노드 파라미터에서 안전 거리를 구한다.

    @return (안전 거리, 경고). 외곽이 없거나 잘못됐으면 가장 큰 모델(H) 외곽으로 조심스럽게 구하고 그 이유를 경고로 돌려준다
    """
    if not footprint_text:
        return footprint_clearances(DEFAULT_FOOTPRINT, margin, stop_margin), 'footprint 를 받지 못해 가장 큰 모델(H) 외곽을 씁니다'
    try:
        footprint = parse_footprint(footprint_text)
    except ValueError as error:
        return footprint_clearances(DEFAULT_FOOTPRINT, margin, stop_margin), f'footprint 를 읽지 못해 H 외곽을 씁니다: {error}'
    return footprint_clearances(footprint, margin, stop_margin), ''


def front_clearance(points: np.ndarray, half_width: float) -> float:
    """로봇 앞 폭 2 * half_width 통로에서 가장 가까운 장애물까지의 앞쪽 거리 (base 기준). 없으면 inf"""
    if points.size == 0:
        return math.inf
    ahead = points[(points[:, 0] > 0.0) & (np.abs(points[:, 1]) < half_width)]
    return float(ahead[:, 0].min()) if ahead.size else math.inf


def nearest_obstacle(points: np.ndarray) -> float:
    """제자리 회전할 때 닿을 수 있는 가장 가까운 점까지 거리 (base 중심 기준)"""
    if points.size == 0:
        return math.inf
    return float(np.hypot(points[:, 0], points[:, 1]).min())


def straight_blocked(points: np.ndarray, clearances: Clearances, distance_ahead: float) -> bool:
    """@param distance_ahead 앞으로 더 갈 거리. 출발 전에는 목표 거리, 가는 중에는 0 (새로 들어온 것만 본다)"""
    return front_clearance(points, clearances.half_width) < clearances.front_stop + distance_ahead


def rotation_blocked(points: np.ndarray, clearances: Clearances, rotating: bool) -> bool:
    limit = clearances.rotation_abort if rotating else clearances.rotation_start
    return nearest_obstacle(points) < limit


def scan_age(received_at: Optional[float], now: float) -> float:
    """마지막 스캔을 받은 뒤 지난 시간 (s). 받은 적이 없으면 inf"""
    return math.inf if received_at is None else now - received_at


def scan_is_stale(received_at: Optional[float], now: float, timeout: float) -> bool:
    """라이다가 멈추면 마지막 스캔이 그대로 남는다. 그걸로 계속 판단하면 최대 3 m 를 눈을 감고 간다"""
    return scan_age(received_at, now) > timeout

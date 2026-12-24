"""2D 라이다 스캔에서 사람 후보 찾기 (순수 계산).

TETRA 라이다는 바닥에서 20~35 cm 높이라 사람은 보통 다리 두 개(폭 5~25 cm)로 보인다.
- 다리 둘이 10~60 cm 사이에 있으면 사람 하나(가운데)로 본다 (가장 믿을 만함).
- 두 다리가 붙어 하나로 보이거나 긴 옷이면 25~70 cm 덩어리 하나 → 사람 (중간).
- 짝 없는 다리 하나는 한쪽 다리가 가려진 사람일 수도, 책상·의자 다리일 수도 있어 신뢰를 낮춘다.
곧은 덩어리(벽·상자 모서리)는 사람 다리 단면(둥근 호)이 아니라서 버린다.
"""

import math
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

from tetra_person_follow.geometry import Pose2D

Point = Tuple[float, float]

LEG_MIN_WIDTH = 0.05
LEG_MAX_WIDTH = 0.25
PAIR_MIN_GAP = 0.10
PAIR_MAX_GAP = 0.60
WIDE_MAX_WIDTH = 0.70
MIN_POINTS = 3
# 점들이 양 끝을 잇는 직선에서 폭의 이 비율보다 덜 벗어나면 곧은 면(벽·상자)으로 본다
STRAIGHT_RATIO = 0.04

CONFIDENCE_PAIR = 0.9
CONFIDENCE_WIDE = 0.7
CONFIDENCE_LONE_LEG = 0.4


@dataclass(frozen=True)
class ScanSpec:
    angle_min: float
    angle_increment: float
    range_min: float
    range_max: float


@dataclass(frozen=True)
class PersonCandidate:
    """base 프레임의 사람 후보. kind: pair | wide | leg"""
    x: float
    y: float
    width: float
    kind: str
    confidence: float
    # 발(다리) 하나하나의 자리. wide 는 나눌 수 없어 비어 있다
    feet: Tuple[Point, ...] = ()

    @property
    def distance(self) -> float:
        return math.hypot(self.x, self.y)

    @property
    def bearing(self) -> float:
        return math.atan2(self.y, self.x)


def scan_segments(ranges: Sequence[float], spec: ScanSpec, max_range: float) -> List[List[Point]]:
    """유효한 점을 이웃 점과의 거리(jump)로 나눈다. 센서 프레임 좌표.

    거리 문턱은 멀수록 넓힌다: 같은 물체라도 먼 곳은 점 사이가 벌어진다.
    """
    segments: List[List[Point]] = []
    current: List[Point] = []
    previous: Optional[Point] = None
    for index, value in enumerate(ranges):
        if not (math.isfinite(value) and spec.range_min <= value <= min(spec.range_max, max_range)):
            # 잘못 읽은 점 하나로 다리가 둘로 쪼개지지 않게 끊지 않고 건너뛴다. 거리 문턱이 대신 가른다
            continue
        angle = spec.angle_min + index * spec.angle_increment
        point = (value * math.cos(angle), value * math.sin(angle))
        # 7 cm: 다리 사이 틈(안쪽 10 cm 남짓)은 가르고, 한 다리 안의 점 간격(1 m 에서 1 cm 미만)은 잇는다
        threshold = 0.07 + 3.0 * value * abs(spec.angle_increment)
        if previous is not None and math.dist(point, previous) > threshold:
            segments.append(current)
            current = []
        current.append(point)
        previous = point
    if current:
        segments.append(current)
    return segments


def _max_chord_deviation(points: Sequence[Point]) -> float:
    (x0, y0), (x1, y1) = points[0], points[-1]
    length = math.hypot(x1 - x0, y1 - y0)
    if length < 1e-6:
        return 0.0
    return max(abs((x1 - x0) * (y0 - py) - (x0 - px) * (y1 - y0)) / length for px, py in points)


def _centroid(points: Sequence[Point]) -> Point:
    return (sum(p[0] for p in points) / len(points), sum(p[1] for p in points) / len(points))


def classify_segment(points: Sequence[Point], leg_max_width: float = LEG_MAX_WIDTH) -> Optional[Tuple[str, Point, float]]:
    """덩어리 하나 → ('leg'|'wide', 중심, 폭). 사람 다리 모양이 아니면 None."""
    if len(points) < MIN_POINTS:
        return None
    width = math.dist(points[0], points[-1])
    if width < LEG_MIN_WIDTH or width > WIDE_MAX_WIDTH:
        return None
    if width > leg_max_width and _max_chord_deviation(points) < STRAIGHT_RATIO * width:
        return None
    kind = 'leg' if width <= leg_max_width else 'wide'
    return kind, _centroid(points), width


def _pair_legs(legs: List[Tuple[Point, float]]) -> Tuple[List[Tuple[int, int]], List[int]]:
    """가까운 다리끼리 먼저 짝짓는다 (한 다리는 한 사람에게만)."""
    pairs = sorted(
        (math.dist(legs[i][0], legs[j][0]), i, j)
        for i in range(len(legs)) for j in range(i + 1, len(legs)))
    used: set = set()
    chosen: List[Tuple[int, int]] = []
    for gap, i, j in pairs:
        if PAIR_MIN_GAP <= gap <= PAIR_MAX_GAP and i not in used and j not in used:
            chosen.append((i, j))
            used.update((i, j))
    return chosen, [i for i in range(len(legs)) if i not in used]


def find_people(segments_base: Sequence[Sequence[Point]], leg_max_width: float = LEG_MAX_WIDTH) -> List[PersonCandidate]:
    """base 프레임 덩어리들 → 사람 후보 (가까운 순)."""
    legs: List[Tuple[Point, float]] = []
    people: List[PersonCandidate] = []
    for points in segments_base:
        result = classify_segment(points, leg_max_width)
        if result is None:
            continue
        kind, center, width = result
        if kind == 'leg':
            legs.append((center, width))
        else:
            people.append(PersonCandidate(center[0], center[1], width, 'wide', CONFIDENCE_WIDE))
    pairs, lone = _pair_legs(legs)
    for i, j in pairs:
        (ax, ay), (bx, by) = legs[i][0], legs[j][0]
        people.append(PersonCandidate((ax + bx) / 2, (ay + by) / 2, math.dist((ax, ay), (bx, by)),
                                      'pair', CONFIDENCE_PAIR, ((ax, ay), (bx, by))))
    for i in lone:
        (cx, cy), width = legs[i]
        people.append(PersonCandidate(cx, cy, width, 'leg', CONFIDENCE_LONE_LEG, ((cx, cy),)))
    return sorted(people, key=lambda person: person.distance)


def detect_people_in_scan(ranges: Sequence[float], spec: ScanSpec, sensor_in_base: Pose2D,
                          max_range: float, leg_max_width: float = LEG_MAX_WIDTH) -> List[PersonCandidate]:
    """스캔 → base 프레임 사람 후보. sensor_in_base: base 에서 본 라이다 자세."""
    segments = scan_segments(ranges, spec, max_range)
    segments_base = [[sensor_in_base.apply(px, py) for px, py in segment] for segment in segments]
    return find_people(segments_base, leg_max_width)

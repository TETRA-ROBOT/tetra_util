"""허공에 외톨이로 뜬 스캔 점 지우기 (ROS 없음, numpy).

벽·다리·사람처럼 실제 물체는 이웃한 빔 몇 개가 서로 가까운 자리를 맞혀 선(무리)으로 보인다. 아무것도 없는 자리에 한두 점만 뜨는 것
(반사·먼지·빔 가장자리 오검출)은 이웃 빔이 훨씬 멀리 가거나 아무것도 맞히지 않는다. 그런 무리 중 점이 max_cluster_points 개 이하인 것을 NaN 으로 바꾼다
(NaN 인 까닭은 geometry.py 머리말: costmap 에 찍지도, 그 빔으로 지우지도 않는다).

이웃 판정: 빔 i 와 i+k (k = 1..LINK_BEAMS, 빔 하나가 비어도 이어지게) 두 점의 거리가
  max_gap + max(r_i, r_j) · k · Δθ / cos(GRAZING_ANGLE)
이하면 같은 무리다. 뒤 항은 벽을 비스듬히(GRAZING_ANGLE 까지) 볼 때 멀수록 점 간격이 벌어지는 만큼이다: 이것이 없으면 3 m 앞 비스듬한 벽 점이 서로 떨어져 보여 지워진다.
max_range 보다 먼 점은 지우지 않는다: 멀리 있는 가는 물체(의자·책상 다리)는 각 분해능 때문에 점 하나로만 맞을 수 있다 (가까워지면 여러 점이 된다).

관제 API(TetraSingleManagement lib/robot/lidar-masks/isolated-points.ts)가 같은 계산으로 미리보기를 그리고 같은 검사 규칙을 쓴다. 한쪽을 고치면 다른 쪽도 고친다.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Sequence

import numpy as np

LINK_BEAMS = 2
GRAZING_ANGLE_RAD = math.radians(75.0)
_GRAZING_FACTOR = 1.0 / math.cos(GRAZING_ANGLE_RAD)

# 검사 범위 (관제 ISOLATED_LIMITS 와 같게)
MIN_CLUSTER_POINTS, MAX_CLUSTER_POINTS = 1, 5
MIN_GAP_M, MAX_GAP_M = 0.02, 0.5
MIN_RANGE_M, MAX_RANGE_M = 0.3, 30.0


class IsolatedFilterError(ValueError):
    """설정 값이 범위를 벗어났다."""


@dataclass(frozen=True)
class IsolatedFilter:
    enabled: bool = True
    max_cluster_points: int = 1
    max_gap: float = 0.10
    max_range: float = 3.0


DEFAULT_FILTER = IsolatedFilter()


def _number(source: dict, key: str, default: float, low: float, high: float) -> float:
    value = source.get(key, default)
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or not low <= value <= high:
        raise IsolatedFilterError(f'isolated_points.{key} must be a number in {low}..{high}')
    return float(value)


def parse_isolated_filter(value: object) -> IsolatedFilter:
    """None(빠짐)은 기본값(켬). 범위를 벗어나면 IsolatedFilterError."""
    if value is None:
        return DEFAULT_FILTER
    if not isinstance(value, dict):
        raise IsolatedFilterError('isolated_points must be an object')
    cluster = _number(value, 'max_cluster_points', DEFAULT_FILTER.max_cluster_points, MIN_CLUSTER_POINTS, MAX_CLUSTER_POINTS)
    if cluster != int(cluster):
        raise IsolatedFilterError('isolated_points.max_cluster_points must be an integer')
    return IsolatedFilter(
        enabled=value.get('enabled', True) is not False,
        max_cluster_points=int(cluster),
        max_gap=_number(value, 'max_gap', DEFAULT_FILTER.max_gap, MIN_GAP_M, MAX_GAP_M),
        max_range=_number(value, 'max_range', DEFAULT_FILTER.max_range, MIN_RANGE_M, MAX_RANGE_M),
    )


def isolated_filter_to_dict(config: IsolatedFilter) -> dict:
    return {
        'enabled': config.enabled, 'max_cluster_points': config.max_cluster_points,
        'max_gap': config.max_gap, 'max_range': config.max_range,
    }


def _find(parent: np.ndarray, index: int) -> int:
    while parent[index] != index:
        parent[index] = parent[parent[index]]
        index = parent[index]
    return index


def isolated_beams(ranges: Sequence[float], angle_increment: float, range_min: float, range_max: float,
                   config: IsolatedFilter, full_circle: Optional[bool] = None) -> np.ndarray:
    """@returns 지울 빔(bool 배열). 꺼져 있거나 잘못 잰 빔(NaN·inf·범위 밖)은 늘 False.

    @param full_circle - 360° 스캔이면 마지막 빔과 첫 빔도 이웃이다. None 이면 빔 수 × Δθ 로 판단
    """
    values = np.asarray(ranges, dtype=np.float64)
    count = values.size
    removed = np.zeros(count, dtype=bool)
    if not config.enabled or count == 0:
        return removed
    valid = np.isfinite(values) & (values >= max(range_min, 0.0)) & (values <= range_max) & (values > 0.0)
    step = abs(angle_increment)
    if full_circle is None:
        full_circle = step > 0 and count * step >= 2 * math.pi - step / 2
    distances = np.where(valid, values, 0.0)

    parent = np.arange(count)
    for offset in range(1, LINK_BEAMS + 1):
        if offset >= count:
            break
        first = np.arange(count if full_circle else count - offset)
        second = (first + offset) % count
        r1, r2 = distances[first], distances[second]
        gap_squared = r1 * r1 + r2 * r2 - 2.0 * r1 * r2 * math.cos(offset * step)
        limit = config.max_gap + np.maximum(r1, r2) * offset * step * _GRAZING_FACTOR
        linked = valid[first] & valid[second] & (gap_squared <= limit * limit)
        # 이어진 쌍만 파이썬으로 합친다 (보통 스캔 점 수 정도라 1 ms 안)
        for a, b in zip(first[linked].tolist(), second[linked].tolist()):
            root_a, root_b = _find(parent, a), _find(parent, b)
            if root_a != root_b:
                parent[root_b] = root_a

    valid_indices = np.flatnonzero(valid)
    roots = np.array([_find(parent, index) for index in valid_indices.tolist()], dtype=np.int64)
    if roots.size == 0:
        return removed
    _, inverse, sizes = np.unique(roots, return_inverse=True, return_counts=True)
    small = sizes[inverse] <= config.max_cluster_points
    near = values[valid_indices] <= config.max_range
    removed[valid_indices[small & near]] = True
    return removed

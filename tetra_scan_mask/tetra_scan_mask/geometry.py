"""스캔 점 중 몸체 좌표 다각형 안에 든 것을 NaN 으로 바꾼다 (ROS 없음, numpy).

다각형을 스캔 프레임으로 옮기지 않고 스캔 점을 몸체 프레임(base_link) 평면으로 옮겨 판정한다:
기울게 단 라이다도 관제 화면(센서 장착 위치 겹쳐 보기, sensor-scan-preview.ts)이 그리는 자리와 같은 자리에서 지운다 (z 는 버림).
빔마다 몸체 평면 방향(dx, dy)을 한 번 구해 두면 점 = t + r·(dx, dy) 라 스캔마다 곱셈 두 번이다.

NaN 인 까닭 (REP-117: NaN = 잘못 잰 값, +inf = 범위 안에 아무것도 없음):
- Nav2 obstacle layer·collision_monitor·AMCL·laser_geometry 는 NaN 빔을 표시도 지우기(raytrace)도 하지 않는다.
- +inf 는 obstacle layer 가 inf_is_valid 이면 range_max 까지 지우는 빔으로 쓴다. 지운 구역 너머(몸체·케이블 뒤)의
  다른 센서 장애물까지 지울 수 있어 쓰지 않는다. 예전 laser_filters LaserScanMaskFilter 도 NaN 이었다.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Sequence, Tuple

import numpy as np

Polygon = Sequence[Tuple[float, float]]


@dataclass(frozen=True)
class PlanarTransform:
    """스캔 프레임 → 몸체 프레임. 스캔 점은 z = 0 이라 회전 행렬의 앞 두 열의 x·y 성분만 쓴다."""

    tx: float
    ty: float
    r00: float
    r01: float
    r10: float
    r11: float

    @staticmethod
    def from_translation_quaternion(translation: Tuple[float, float, float],
                                    quaternion: Tuple[float, float, float, float]) -> 'PlanarTransform':
        x, y, z, w = quaternion
        return PlanarTransform(
            tx=translation[0], ty=translation[1],
            r00=1 - 2 * (y * y + z * z), r01=2 * (x * y - z * w),
            r10=2 * (x * y + z * w), r11=1 - 2 * (x * x + z * z),
        )


def beam_directions(angle_min: float, angle_increment: float, count: int,
                    transform: PlanarTransform) -> Tuple[np.ndarray, np.ndarray]:
    """빔마다 몸체 평면에서 1 m 당 움직이는 (dx, dy)."""
    angles = angle_min + angle_increment * np.arange(count, dtype=np.float64)
    cos, sin = np.cos(angles), np.sin(angles)
    return transform.r00 * cos + transform.r01 * sin, transform.r10 * cos + transform.r11 * sin


def points_in_polygon(xs: np.ndarray, ys: np.ndarray, polygon: Polygon) -> np.ndarray:
    """짝홀 규칙(광선 교차). 변 위의 점은 어느 쪽이든 될 수 있다 (구역 가장자리 1 mm 는 의미 없다)."""
    vertices = np.asarray(polygon, dtype=np.float64)
    inside = np.zeros(xs.shape, dtype=bool)
    # 상자 밖 점은 변 계산을 하지 않는다 (작은 구역 몇 개에 스캔 대부분이 밖이다)
    candidate = ((xs >= vertices[:, 0].min()) & (xs <= vertices[:, 0].max())
                 & (ys >= vertices[:, 1].min()) & (ys <= vertices[:, 1].max()))
    if not candidate.any():
        return inside
    px, py = xs[candidate], ys[candidate]
    result = np.zeros(px.shape, dtype=bool)
    previous = vertices[-1]
    for current in vertices:
        (x1, y1), (x2, y2) = previous, current
        crosses = (y1 > py) != (y2 > py)
        if crosses.any():
            # crosses 인 점만 나눗셈을 한다 (y1 == y2 인 수평 변은 crosses 가 늘 거짓)
            x_at = x1 + (py[crosses] - y1) * (x2 - x1) / (y2 - y1)
            flip = np.zeros(px.shape, dtype=bool)
            flip[crosses] = px[crosses] < x_at
            result ^= flip
        previous = current
    inside[candidate] = result
    return inside


def mask_ranges(ranges: Sequence[float], directions: Tuple[np.ndarray, np.ndarray], transform: PlanarTransform,
                polygons: Sequence[Polygon], range_min: float, range_max: float) -> Tuple[np.ndarray, int]:
    """@returns (바꾼 거리 배열 float32, 지운 점 수). 원래 잘못 잰 값(NaN·inf·범위 밖)은 그대로 둔다."""
    values = np.asarray(ranges, dtype=np.float32).copy()
    if not polygons or values.size == 0:
        return values, 0
    valid = np.isfinite(values) & (values >= range_min) & (values <= range_max)
    # 잘못 잰 빔은 0 m 로 두고 계산한다 (inf·NaN 곱셈 경고를 피한다). 판정에서 valid 로 다시 뺀다
    distances = np.where(valid, values, 0.0).astype(np.float64)
    xs = transform.tx + distances * directions[0]
    ys = transform.ty + distances * directions[1]
    masked = np.zeros(values.shape, dtype=bool)
    for polygon in polygons:
        masked |= points_in_polygon(xs, ys, polygon)
    masked &= valid
    values[masked] = np.nan
    return values, int(masked.sum())

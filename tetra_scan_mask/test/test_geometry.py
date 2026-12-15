import math

import numpy as np

from tetra_scan_mask.geometry import PlanarTransform, beam_directions, mask_ranges, points_in_polygon

IDENTITY = PlanarTransform.from_translation_quaternion((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))
SQUARE = [(1.0, -0.5), (2.0, -0.5), (2.0, 0.5), (1.0, 0.5)]


def _yaw_quaternion(yaw: float):
    return (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))


def test_points_in_square() -> None:
    xs = np.array([1.5, 0.5, 1.5, 2.5, 1.99])
    ys = np.array([0.0, 0.0, 0.6, 0.0, 0.49])
    assert points_in_polygon(xs, ys, SQUARE).tolist() == [True, False, False, False, True]


def test_concave_polygon_notch_is_outside() -> None:
    # ㄷ 자: 가운데 홈(1.0~1.5, -0.2~0.2)은 밖
    shape = [(0.5, -0.5), (1.5, -0.5), (1.5, -0.2), (1.0, -0.2), (1.0, 0.2), (1.5, 0.2), (1.5, 0.5), (0.5, 0.5)]
    xs = np.array([1.25, 0.75, 1.25])
    ys = np.array([0.0, 0.0, 0.35])
    assert points_in_polygon(xs, ys, shape).tolist() == [False, True, True]


def test_no_regions_passes_ranges_unchanged() -> None:
    ranges = [1.0, float('inf'), float('nan'), 0.3]
    directions = beam_directions(-0.1, 0.1, 4, IDENTITY)
    result, count = mask_ranges(ranges, directions, IDENTITY, [], 0.05, 25.0)
    assert count == 0
    assert result[0] == 1.0 and math.isinf(result[1]) and math.isnan(result[2]) and abs(result[3] - 0.3) < 1e-6


def test_point_inside_region_becomes_nan_and_beyond_stays() -> None:
    # 빔 3 개 모두 정면(0 rad). 1.5 m 는 구역 안, 3 m·0.5 m 는 밖
    directions = beam_directions(0.0, 0.0, 3, IDENTITY)
    result, count = mask_ranges([1.5, 3.0, 0.5], directions, IDENTITY, [SQUARE], 0.05, 25.0)
    assert count == 1
    assert math.isnan(result[0]) and result[1] == 3.0 and result[2] == 0.5


def test_invalid_ranges_are_left_alone() -> None:
    directions = beam_directions(0.0, 0.0, 3, IDENTITY)
    # 0.0 은 range_min 밑(드라이버의 '못 잼'), inf 는 아무것도 없음: 구역 방향이어도 바꾸지 않는다
    result, count = mask_ranges([0.0, float('inf'), 1.5], directions, IDENTITY, [SQUARE], 0.05, 25.0)
    assert count == 1
    assert result[0] == 0.0 and math.isinf(result[1]) and math.isnan(result[2])


def test_translated_and_rotated_lidar() -> None:
    # 라이다가 몸체 (0.3, 0.2) 에 왼쪽(+90°)을 보고 달려 있다. 라이다 정면 1 m = 몸체 (0.3, 1.2)
    transform = PlanarTransform.from_translation_quaternion((0.3, 0.2, 0.1), _yaw_quaternion(math.pi / 2))
    region = [(0.2, 1.1), (0.4, 1.1), (0.4, 1.3), (0.2, 1.3)]
    directions = beam_directions(-0.5, 0.5, 3, transform)
    result, count = mask_ranges([1.0, 1.0, 1.0], directions, transform, [region], 0.05, 25.0)
    assert count == 1 and math.isnan(result[1]) and result[0] == 1.0


def test_upside_down_lidar_mirrors_y() -> None:
    # 뒤집어 단 라이다(roll 180°): 스캔 +y 가 몸체 -y
    transform = PlanarTransform.from_translation_quaternion((0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0))
    directions = beam_directions(math.pi / 2, 0.0, 1, transform)
    right_side = [(-0.1, -1.1), (0.1, -1.1), (0.1, -0.9), (-0.1, -0.9)]
    _, count = mask_ranges([1.0], directions, transform, [right_side], 0.05, 25.0)
    assert count == 1


def test_m_ghost_region_matches_old_beam_mask() -> None:
    # 예전 LaserScanMaskFilter 가 지우던 M 전방 SICK 빔 206 의 오검출(0.276~0.300 m)이 기본 구역 안이다
    import json
    from pathlib import Path
    default_file = (Path(__file__).resolve().parents[3] / 'tetra_config' / 'tetra_bringup' / 'params'
                    / 'lidar_masks_default_m.json')
    if not default_file.exists():
        return
    polygons = [region['points'] for region in json.loads(default_file.read_text(encoding='utf-8'))['regions']]
    transform = PlanarTransform.from_translation_quaternion((0.1372, 0.0, 0.142), (0.0, 0.0, 0.0, 1.0))
    angle_min, increment = -2.1642274856567383, 0.00581718236207962
    directions = beam_directions(angle_min, increment, 745, transform)
    ranges = np.full(745, 3.0)
    ranges[205:208] = [0.276, 0.288, 0.300]
    ranges[300] = 0.288  # 다른 빔의 같은 거리는 남는다
    result, count = mask_ranges(ranges, directions, transform, polygons, 0.05, 25.0)
    assert count == 3
    assert np.isnan(result[205:208]).all() and result[300] > 0.28
    # 같은 빔의 먼 점(진짜 벽)은 예전과 달리 남긴다
    assert not np.isnan(result[204]) and not np.isnan(result[208])

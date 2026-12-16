import json
import math

import numpy as np
import pytest

from tetra_scan_mask.isolated import IsolatedFilter, IsolatedFilterError, isolated_beams, parse_isolated_filter
from tetra_scan_mask.regions import RegionError, config_to_json, parse_mask_config

# SICK TiM571 각 분해능 0.333°
STEP = math.radians(1 / 3)
ON = IsolatedFilter()


def _wall(count: int, distance: float) -> list:
    """정면 벽: 빔 각도마다 거리 = distance / cos(각)"""
    half = count // 2
    return [distance / math.cos((index - half) * STEP) for index in range(count)]


def test_single_point_in_the_air_is_removed() -> None:
    ranges = [float('inf')] * 41
    ranges[20] = 0.28
    removed = isolated_beams(ranges, STEP, 0.05, 25.0, ON)
    assert np.flatnonzero(removed).tolist() == [20]


def test_wall_and_two_point_cluster_are_kept() -> None:
    ranges = _wall(41, 1.5)
    ranges[5] = float('nan')  # 빔 하나가 빠져도 벽은 이어진다 (LINK_BEAMS 2)
    ranges += [float('inf')] * 10 + [0.8, 0.801] + [float('inf')] * 10
    removed = isolated_beams(ranges, STEP, 0.05, 25.0, ON)
    assert not removed.any()


def test_cluster_size_setting_removes_small_groups_only() -> None:
    ranges = [float('inf')] * 10 + [0.8, 0.801] + [float('inf')] * 10 + [1.0, 1.001, 1.002] + [float('inf')] * 10
    removed = isolated_beams(ranges, STEP, 0.05, 25.0, IsolatedFilter(max_cluster_points=2))
    assert np.flatnonzero(removed).tolist() == [10, 11]


def test_grazing_wall_far_away_is_kept() -> None:
    # 정면 1.026 m 벽을 70° 쪽에서 보면 약 3 m 앞이고 70° 비스듬히 맞아 이웃 점 간격이 약 5 cm 다.
    # max_gap(3 cm)보다 넓어도 거리·각 분해능 항으로 이어져야 한다
    angles = [math.radians(70) + index * STEP for index in range(15)]
    ranges = [1.026 / math.cos(angle) for angle in angles]
    assert 0.04 < math.dist((ranges[0] * math.cos(angles[0]), ranges[0] * math.sin(angles[0])),
                            (ranges[1] * math.cos(angles[1]), ranges[1] * math.sin(angles[1]))) < 0.06
    removed = isolated_beams(ranges, STEP, 0.05, 25.0, IsolatedFilter(max_gap=0.03))
    assert not removed.any()


def test_far_points_and_disabled_filter_are_kept() -> None:
    ranges = [float('inf')] * 10 + [4.0] + [float('inf')] * 10 + [0.5] + [float('inf')] * 10
    assert np.flatnonzero(isolated_beams(ranges, STEP, 0.05, 25.0, ON)).tolist() == [21]
    assert not isolated_beams(ranges, STEP, 0.05, 25.0, IsolatedFilter(enabled=False)).any()


def test_full_circle_scan_wraps_first_and_last_beam() -> None:
    count = 720
    step = 2 * math.pi / count
    ranges = [float('inf')] * count
    ranges[0] = 1.0
    ranges[-1] = 1.0
    assert not isolated_beams(ranges, step, 0.1, 30.0, ON).any()
    # 360° 가 아니라고 하면 양끝은 이웃이 아니다
    assert isolated_beams(ranges, step, 0.1, 30.0, ON, full_circle=False).tolist().count(True) == 2
    ranges[-1] = float('inf')
    assert isolated_beams(ranges, step, 0.1, 30.0, ON).tolist().count(True) == 1


def test_parse_defaults_and_limits() -> None:
    assert parse_isolated_filter(None) == ON
    assert parse_isolated_filter({'enabled': False}).enabled is False
    for bad in ({'max_cluster_points': 0}, {'max_cluster_points': 1.5}, {'max_gap': 0.6}, {'max_range': True}, {'max_range': 'x'}, []):
        with pytest.raises(IsolatedFilterError):
            parse_isolated_filter(bad)


def test_mask_config_round_trip_and_old_files_get_default_on() -> None:
    old = parse_mask_config(json.dumps({'version': 1, 'regions': []}))
    assert old.isolated == ON
    assert parse_mask_config('').isolated == ON
    custom = parse_mask_config(json.dumps({'regions': [], 'isolated_points': {'enabled': True, 'max_cluster_points': 3, 'max_gap': 0.2, 'max_range': 5}}))
    assert parse_mask_config(config_to_json(custom)) == custom
    with pytest.raises(RegionError):
        parse_mask_config(json.dumps({'regions': [], 'isolated_points': {'max_gap': 5}}))

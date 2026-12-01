"""시험 주행 안전 거리: 모델 외곽(Nav2 footprint)에서 구하고, 스캔이 끊기면 멈춘다."""
import math

import numpy as np
import pytest

from tetra_odom_calibration.motion_plan import (DEFAULT_FOOTPRINT, footprint_clearances, load_clearances,
                                                parse_footprint, rotation_blocked, scan_age, scan_is_stale,
                                                straight_blocked)

# tetra_config navigation_<model>.yaml 의 footprint
H = '[[0.434,0.434], [-0.504,0.434], [-0.504,-0.434], [0.434,-0.434]]'
MH = '[[0.4, 0.29], [0.4, -0.29], [-0.4, -0.29], [-0.4, 0.29]]'
M = '[[0.219575,0.245], [-0.3955,0.245], [-0.3955,-0.245], [0.219575,-0.245]]'
S = '[[0.1675,0.215], [-0.318,0.215], [-0.318,-0.215], [0.1675,-0.215]]'


def test_parse_nav2_footprint_string() -> None:
    assert parse_footprint(MH) == ((0.4, 0.29), (0.4, -0.29), (-0.4, -0.29), (-0.4, 0.29))
    for broken in ('', '[]', '[[0.1, 0.2], [0.3, 0.4]]', '[[0.1, 0.2, 0.3]]', 'nope', '[[0.1, "x"], [1, 1], [2, 2]]'):
        with pytest.raises(ValueError):
            parse_footprint(broken)


def test_clearances_follow_the_outline_of_each_model() -> None:
    h = footprint_clearances(parse_footprint(H), margin=0.1, stop_margin=0.25)
    assert h.front_stop == pytest.approx(0.434 + 0.25)
    assert h.half_width == pytest.approx(0.434 + 0.1)
    # 꼭짓점이 그리는 원: H 뒤 모서리 0.66 m, MH 0.49 m, M 뒤 모서리 0.465 m
    assert h.rotation_start == pytest.approx(math.hypot(0.504, 0.434) + 0.1, abs=1e-4)
    assert h.rotation_abort == pytest.approx(math.hypot(0.504, 0.434) + 0.05, abs=1e-4)
    mh = footprint_clearances(parse_footprint(MH), 0.1, 0.25)
    assert mh.rotation_start == pytest.approx(math.hypot(0.4, 0.29) + 0.1, abs=1e-4)
    m = footprint_clearances(parse_footprint(M), 0.1, 0.25)
    assert m.rotation_start == pytest.approx(math.hypot(0.3955, 0.245) + 0.1, abs=1e-4)
    assert m.front_stop == pytest.approx(0.219575 + 0.25, abs=1e-4)


def test_h_stops_well_before_its_bumper() -> None:
    """예전 고정값(원점 0.45 m)이면 H 는 범퍼 1.6 cm 앞에서야 섰다"""
    h = footprint_clearances(parse_footprint(H), 0.1, 0.25)
    wall_ahead = np.array([[0.60, 0.0]])  # 범퍼 앞 0.166 m
    assert straight_blocked(wall_ahead, h, 0.0)
    assert not straight_blocked(np.array([[0.70, 0.0]]), h, 0.0)
    # 출발 전에는 목표 거리만큼 더 비어 있어야 한다
    assert straight_blocked(np.array([[1.5, 0.0]]), h, 1.0)
    assert not straight_blocked(np.array([[1.7, 0.0]]), h, 1.0)


def test_side_objects_inside_the_wide_outline_block_the_corridor() -> None:
    """옆 0.35~0.43 m 의 물체는 예전 통로(반폭 0.35 m) 밖이었지만 H 차체에 걸린다"""
    h = footprint_clearances(parse_footprint(H), 0.1, 0.25)
    assert straight_blocked(np.array([[1.0, 0.40]]), h, 0.0) is False  # 앞 끝에서 0.57 m 떨어져 아직 멀다
    assert straight_blocked(np.array([[0.65, 0.40]]), h, 0.0)
    assert not straight_blocked(np.array([[0.65, 0.60]]), h, 0.0)  # 통로 밖
    s = footprint_clearances(parse_footprint(S), 0.1, 0.25)
    assert not straight_blocked(np.array([[0.40, 0.40]]), s, 0.0)  # 작은 S 에는 통로 밖이다


def test_rotation_checks_the_circle_swept_by_the_corners() -> None:
    h = footprint_clearances(parse_footprint(H), 0.1, 0.25)
    # 옆 0.6 m 의 벽: 원점에서는 0.45 m 넘게 떨어져 예전에는 돌았지만, 뒤 모서리(0.66 m)가 쓸고 지나간다
    side_wall = np.array([[0.0, 0.60]])
    assert rotation_blocked(side_wall, h, rotating=False)
    assert rotation_blocked(side_wall, h, rotating=True)
    clear = np.array([[0.0, 0.79]])
    assert not rotation_blocked(clear, h, rotating=False)
    # 시작 문턱과 도는 중 문턱 사이: 잡음으로 시작하자마자 멈추지 않게 도는 중에는 조금 더 가까이까지 본다
    between = np.array([[0.0, 0.74]])
    assert rotation_blocked(between, h, rotating=False)
    assert not rotation_blocked(between, h, rotating=True)
    assert not rotation_blocked(np.empty((0, 2)), h, rotating=True)


def test_missing_or_broken_footprint_falls_back_to_the_largest_model() -> None:
    largest = footprint_clearances(DEFAULT_FOOTPRINT, 0.1, 0.25)
    clearances, warning = load_clearances('', 0.1, 0.25)
    assert clearances == largest and warning
    clearances, warning = load_clearances('[[1, 2]]', 0.1, 0.25)
    assert clearances == largest and warning
    clearances, warning = load_clearances(S, 0.1, 0.25)
    assert clearances.half_width == pytest.approx(0.315) and warning == ''
    # 음수 여유는 0 으로 본다 (외곽보다 안쪽까지 허용하지 않는다)
    assert load_clearances(S, -1.0, -1.0)[0].front_stop == pytest.approx(0.1675)


def test_stale_scan_stops_the_drive() -> None:
    assert scan_is_stale(None, 10.0, 0.3)
    assert math.isinf(scan_age(None, 10.0))
    assert not scan_is_stale(9.8, 10.0, 0.3)
    assert scan_is_stale(9.6, 10.0, 0.3)
    assert scan_age(9.6, 10.0) == pytest.approx(0.4)

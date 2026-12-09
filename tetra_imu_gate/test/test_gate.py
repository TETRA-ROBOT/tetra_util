from tetra_imu_gate.gate import GateConfig, StandstillGate

CONFIG = GateConfig(standstill_velocity=1e-4, settle_time=0.5, odom_timeout=0.5)


def _gate_standing_since(start: float, until: float) -> StandstillGate:
    gate = StandstillGate(CONFIG)
    time = start
    while time <= until:
        gate.on_odometry(time, 0.0, 0.0)
        time += 1 / 30
    return gate


def test_forwards_before_any_odometry() -> None:
    assert StandstillGate(CONFIG).should_forward_imu(10.0)


def test_forwards_while_moving() -> None:
    gate = StandstillGate(CONFIG)
    gate.on_odometry(1.0, 0.2, 0.0)
    assert gate.should_forward_imu(1.01)


def test_forwards_while_turning_in_place() -> None:
    gate = StandstillGate(CONFIG)
    gate.on_odometry(1.0, 0.0, -0.3)
    assert gate.should_forward_imu(1.01)


def test_forwards_during_settle_time_after_stopping() -> None:
    gate = _gate_standing_since(1.0, 1.3)
    assert gate.should_forward_imu(1.31)


def test_blocks_once_standing_still_long_enough() -> None:
    gate = _gate_standing_since(1.0, 2.0)
    assert not gate.should_forward_imu(2.01)


def test_motion_reopens_immediately() -> None:
    gate = _gate_standing_since(1.0, 2.0)
    gate.on_odometry(2.03, 0.0, 0.05)
    assert gate.should_forward_imu(2.04)


def test_tiny_encoder_noise_still_counts_as_standing() -> None:
    gate = StandstillGate(CONFIG)
    gate.on_odometry(1.0, 5e-5, -5e-5)
    gate.on_odometry(2.0, -5e-5, 5e-5)
    assert not gate.should_forward_imu(2.01)


def test_forwards_when_wheel_odometry_stops_arriving() -> None:
    # 바퀴 드라이버가 끊기면 EKF 가 IMU 로 이어 가야 한다
    gate = _gate_standing_since(1.0, 2.0)
    assert gate.should_forward_imu(2.6)


# --- 정지 중 회전 판단 (filter_rate) ---------------------------------------------------------------
import math
import random
from typing import Callable

from tetra_imu_gate.gate import GateMode

IMU_HZ = 87.0  # 실기 H iAHRS /imu/data (2026-12-09: 60 초에 5208 개)
NOISE = math.radians(0.3)  # 정지 중 각속도 잡음 표준편차


def _run(gate: StandstillGate, start: float, seconds: float, rate_of: Callable[[float], float],
         moving: bool = False, seed: int = 1) -> float:
    """바퀴 오도메트리 30 Hz 와 IMU 를 함께 흘리고 EKF 로 보낸 회전 속도의 적분(rad)을 돌려준다."""
    rng = random.Random(seed)
    dt = 1.0 / IMU_HZ
    next_odom = start
    angle = 0.0
    t = start
    while t < start + seconds:
        if t >= next_odom:
            gate.on_odometry(t, 0.2 if moving else 0.0, 0.0)
            next_odom += 1 / 30
        out = gate.filter_rate(t, rate_of(t) + rng.gauss(0.0, NOISE))
        angle += out * dt
        t += dt
    return angle


def _standing_gate() -> StandstillGate:
    gate = StandstillGate(GateConfig())
    _run(gate, 0.0, 2.0, lambda _t: 0.0)
    return gate


def test_hold_blocks_bias_drift_for_an_hour() -> None:
    gate = _standing_gate()
    bias = math.radians(-16.0) / 3600.0  # 실기 H 남은 영점 오차
    angle = _run(gate, 2.0, 3600.0, lambda _t: bias, seed=3)
    assert gate.mode is GateMode.HOLD
    # 예전에는 -16° 가 쌓였다
    assert abs(math.degrees(angle)) < 0.3


def test_pushed_turn_is_passed_with_catchup() -> None:
    gate = _standing_gate()
    turn = math.radians(30.0)  # 사람이 돌림: 30°/s 로 3 초 = 90°
    angle = _run(gate, 2.0, 8.0, lambda t: turn if 3.0 <= t < 6.0 else 0.0, seed=4)
    assert abs(math.degrees(angle) - 90.0) < 1.0
    assert gate.mode is GateMode.HOLD  # 다 돈 뒤 다시 막는다


def test_slow_turn_is_caught_by_the_angle_window() -> None:
    gate = _standing_gate()
    slow = math.radians(1.0)  # 1°/s 로 15 초 (짧은 창 문턱 2°/s 아래)
    angle = _run(gate, 2.0, 25.0, lambda t: slow if 3.0 <= t < 18.0 else 0.0, seed=5)
    assert abs(math.degrees(angle) - 15.0) < 1.5


def test_bump_wobble_leaves_little_heading() -> None:
    gate = _standing_gate()
    # 충전기에 부딪혀 흔들림: ±8°/s 로 0.5 초 떨림, 순 회전 0
    wobble = lambda t: math.radians(8.0) * math.sin(2 * math.pi * 4 * (t - 3.0)) if 3.0 <= t < 3.5 else 0.0
    angle = _run(gate, 2.0, 6.0, wobble, seed=6)
    assert abs(math.degrees(angle)) < 0.5


def test_moving_wheels_pass_imu_unchanged() -> None:
    gate = StandstillGate(GateConfig())
    turn = math.radians(10.0)
    angle = _run(gate, 0.0, 3.0, lambda _t: turn, moving=True, seed=7)
    assert gate.mode is GateMode.PASS
    assert abs(math.degrees(angle) - 30.0) < 0.5

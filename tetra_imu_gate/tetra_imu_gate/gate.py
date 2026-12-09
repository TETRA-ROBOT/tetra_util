"""바퀴가 서 있는 동안 EKF 로 보낼 IMU 회전 속도를 정한다 (ROS 와 무관한 순수 로직).

바퀴 회전 속도가 0 이면 로봇은 거의 확실히 돌고 있지 않다. 그런데 EKF 는 그때도 IMU 회전 속도를 적분해
자이로 영점 오차가 방향으로 쌓인다. 2026-11-20 M 실기 정지 60 초: 자이로 평균 -50.7°/h, EKF 방향 -6.3°/h.
2026-12-09 H 실기(충전기 위, 영점 보정·정지 중 자동 영점 뒤에도): 남은 자이로 약 -16°/h, EKF 방향 1 분에 -0.36°.
iAHRS 각속도 잡음이 정지 중 약 0.3°/s 라 영점을 시간당 몇 도보다 정확히 잡을 수 없고 온도로도 움직인다.

그래서 정지 중에는 회전 속도 0 을 보낸다 (HOLD). 메시지를 막지 않고 0 으로 바꾸는 까닭: H·MH·S·SM EKF 는 회전을
IMU 에서만 받아(바퀴는 x·y 변화량만), 막으면 EKF 가 마지막 회전 속도 추정을 그대로 이어 적분한다.

다만 바퀴는 서 있는데 몸체가 실제로 도는 경우(사람이 밀어 돌림, 들어서 옮김, 바퀴 헛돎)는 반영해야 한다.
영점 오차·잡음보다 훨씬 큰 회전만 본다:
  - 짧은 창(0.2 s) 평균 회전 속도가 2°/s 넘음 (잡음 평균의 약 27 배), 또는
  - 긴 창(10 s) 동안 쌓인 회전이 2° 넘음 (영점 오차 60°/h 라도 10 s 에 0.17°, 잡음 누적 약 0.1°)
이면 OVERRIDE 로 IMU 를 그대로 보내고, 감지 전에 0 으로 바꿔 보낸 회전(긴 창의 누적)을 0.5 s 동안 나눠 더해
EKF 방향이 따라잡게 한다. 1 s 평균이 0.5°/s 아래로 떨어지면 다시 HOLD.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from enum import Enum
from typing import Deque, Optional, Tuple


class GateMode(Enum):
    PASS = 'pass'          # 바퀴가 움직이거나 오도메트리가 끊김: IMU 그대로
    HOLD = 'hold'          # 바퀴 정지: 회전 속도 0
    OVERRIDE = 'override'  # 바퀴 정지인데 몸체가 크게 돎: IMU 그대로 (+ 따라잡기)


@dataclass(frozen=True)
class GateConfig:
    # 바퀴 드라이버가 정지로 보는 문턱값과 같다 (tetra_wheel_driver.cpp FillOdometryCovariance)
    standstill_velocity: float = 1e-4
    # 멈춘 직후 관성으로 몸체가 조금 더 도는 동안은 IMU 를 그대로 넘긴다 (s)
    settle_time: float = 0.5
    # 바퀴 오도메트리가 이보다 오래 끊기면 IMU 로 이어 가야 하므로 막지 않는다 (s)
    odom_timeout: float = 0.5
    rotation_rate_threshold: float = 0.035   # rad/s (2°/s), 짧은 창 평균
    short_window: float = 0.2                # s
    rotation_angle_threshold: float = 0.035  # rad (2°), 긴 창 누적
    long_window: float = 10.0                # s
    release_rate: float = 0.0087             # rad/s (0.5°/s), 1 s 평균이 이 아래면 OVERRIDE 끝
    release_window: float = 1.0              # s
    catchup_time: float = 0.5                # s, 감지 전 회전을 나눠 더하는 시간
    max_sample_gap: float = 0.1              # s, IMU 가 끊겼다 오면 그 사이를 적분하지 않는다


class StandstillGate:
    """바퀴 오도메트리로 정지 여부를 추적하고, IMU 회전 속도를 EKF 에 무엇으로 보낼지 답한다. 시간은 초 단위."""

    def __init__(self, config: GateConfig) -> None:
        self._config = config
        self._last_odom_time: Optional[float] = None
        self._standstill_since: Optional[float] = None
        self._mode = GateMode.PASS
        self._last_imu_time: Optional[float] = None
        self._window: Deque[Tuple[float, float, float]] = deque()  # (시각, 회전 속도, dt)
        self._override_since = 0.0
        self._catchup_left = 0.0   # 아직 더하지 않은 회전 (rad)
        self._catchup_rate = 0.0   # rad/s
        self.last_override_angle = 0.0  # 마지막 OVERRIDE 에서 따라잡게 한 회전 (rad, 로그용)

    @property
    def mode(self) -> GateMode:
        return self._mode

    def on_odometry(self, now: float, linear_x: float, angular_z: float) -> None:
        self._last_odom_time = now
        limit = self._config.standstill_velocity
        if abs(linear_x) < limit and abs(angular_z) < limit:
            if self._standstill_since is None:
                self._standstill_since = now
        else:
            self._standstill_since = None

    def should_forward_imu(self, now: float) -> bool:
        """바퀴로 보아 IMU 를 그대로 넘겨야 하는가 (움직임·정지 직후·오도메트리 끊김)."""
        if self._last_odom_time is None or now - self._last_odom_time > self._config.odom_timeout:
            return True
        if self._standstill_since is None:
            return True
        return now - self._standstill_since < self._config.settle_time

    def filter_rate(self, now: float, angular_z: float) -> float:
        """IMU 메시지 하나의 회전 속도(rad/s)를 받아 EKF 로 보낼 회전 속도를 돌려준다."""
        dt = self._sample_dt(now)
        wheels_say_move = self.should_forward_imu(now)
        if wheels_say_move:
            self._enter(GateMode.PASS)
            return angular_z + self._take_catchup(dt)
        if self._mode is GateMode.PASS:
            self._enter(GateMode.HOLD)
        self._window.append((now, angular_z, dt))
        self._trim(now)
        if self._mode is GateMode.HOLD:
            if not self._large_rotation(now):
                return 0.0
            self._start_override(now)
            return angular_z + self._take_catchup(dt)
        if now - self._override_since >= self._config.release_window and self._settled(now):
            self._enter(GateMode.HOLD)
            return self._take_catchup(dt)
        return angular_z + self._take_catchup(dt)

    def _sample_dt(self, now: float) -> float:
        previous = self._last_imu_time
        self._last_imu_time = now
        if previous is None:
            return 0.0
        dt = now - previous
        return dt if 0.0 < dt <= self._config.max_sample_gap else 0.0

    def _enter(self, mode: GateMode) -> None:
        if mode is not self._mode:
            self._mode = mode
            self._window.clear()

    def _trim(self, now: float) -> None:
        while self._window and now - self._window[0][0] > self._config.long_window:
            self._window.popleft()

    def _mean_rate(self, now: float, span: float) -> Optional[float]:
        recent = [(rate, dt) for (time, rate, dt) in self._window if now - time <= span]
        total_dt = sum(dt for _, dt in recent)
        # 창의 절반도 안 찼으면 (막 HOLD 로 들어왔음) 평균을 믿지 않는다
        if total_dt < span * 0.5:
            return None
        return sum(rate * dt for rate, dt in recent) / total_dt

    def _large_rotation(self, now: float) -> bool:
        short_mean = self._mean_rate(now, self._config.short_window)
        if short_mean is not None and abs(short_mean) > self._config.rotation_rate_threshold:
            return True
        return abs(self._window_angle()) > self._config.rotation_angle_threshold

    def _settled(self, now: float) -> bool:
        mean = self._mean_rate(now, self._config.release_window)
        return mean is not None and abs(mean) < self._config.release_rate

    def _window_angle(self) -> float:
        return sum(rate * dt for (_, rate, dt) in self._window)

    def _start_override(self, now: float) -> None:
        # 감지 전 HOLD 동안 0 으로 바꿔 보낸 회전. 이번 메시지 몫은 그대로 보내므로 뺀다
        _, current_rate, current_dt = self._window[-1]
        withheld = self._window_angle() - current_rate * current_dt
        self.last_override_angle = withheld
        self._catchup_left += withheld
        self._catchup_rate = self._catchup_left / self._config.catchup_time
        self._mode = GateMode.OVERRIDE
        self._override_since = now
        self._window.clear()

    def _take_catchup(self, dt: float) -> float:
        if self._catchup_left == 0.0 or dt <= 0.0:
            return 0.0
        step = self._catchup_rate * dt
        if abs(step) >= abs(self._catchup_left):
            step = self._catchup_left
        self._catchup_left -= step
        if abs(self._catchup_left) < 1e-9:
            self._catchup_left = 0.0
        return step / dt

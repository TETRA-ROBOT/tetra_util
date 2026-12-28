"""점검에 쓸 스캔을 고른다. ROS 없이 테스트한다 (test/test_scan_picker.py).

갓 온 스캔은 그 시각의 odom TF 가 아직 안 와 변환되지 않는다. 예전에는 가장 새 스캔 하나로 TF 를 0.2 초 기다렸는데, rclpy 노드는
실행기 하나에만 속해 기다리는 동안 /tf 콜백이 돌지 못했다. 점검 주기(1 초)와 스캔(15 Hz)의 박자가 그런 때에 맞물리면 점검이 계속
건너뛰어졌다 (실기 M 2026-12-28: 20 초 동안 일치율 0 개). 그래서 기다리지 않고, 최근 스캔 가운데 이미 변환되는 가장 새것을 쓴다.
"""

from __future__ import annotations

from typing import Callable, Iterable, TypeVar

Scan = TypeVar('Scan')
Pose = TypeVar('Pose')


def pick_scan(newest_first: Iterable[Scan], age: Callable[[Scan], float], max_age: float,
              locate: Callable[[Scan], Pose | None]) -> tuple[Scan, Pose] | None:
    """
    :param age: 스캔이 나온 뒤 지난 시간 (s)
    :param locate: 스캔 시각의 센서 자세. 아직 모르면 None (기다리지 않아야 한다)
    :return: 쓸 스캔과 그 센서 자세. 없으면 None
    """
    for scan in newest_first:
        if age(scan) > max_age:
            return None
        pose = locate(scan)
        if pose is not None:
            return scan, pose
    return None


class SkipWatch:
    """점검을 이어서 건너뛰는지 본다. 조용히 지나가면 위치 감시가 멈춘 것을 아무도 모른다"""

    def __init__(self, warn_after: float) -> None:
        self._warn_after = warn_after
        self._since: float | None = None
        self._warned = False

    def skipped(self, now: float) -> bool:
        """:return: 지금 알려야 하면 True (이어지는 동안 한 번)"""
        if self._since is None:
            self._since = now
        if self._warned or now - self._since < self._warn_after:
            return False
        self._warned = True
        return True

    def reset(self) -> None:
        self._since, self._warned = None, False

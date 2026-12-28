"""재시작 뒤 되살린 위치가 맞는지 판정한다. ROS 없이 테스트한다 (test/test_restore_check.py). ROS 쪽은 restore_verifier.py.

AMCL 은 되살린 자리가 맞아도 퍼진 입자가 옆의 비슷한 자리로 모여 틀린 채 멈출 수 있다 (실기 MH 2026-12-28 15:06: 0.74 m 틀림, 일치율 0.61~0.70.
같은 스캔으로 맞는 자리는 0.87). 평소의 '위치를 잃음' 기준(0.45)에는 걸리지 않으므로, 재시작 뒤 서 있을 때만 더 엄하게 한 번 본다:
지금 자리, 되살린 자리, 둘레를 찾은 가장 좋은 자리를 같은 스캔 여러 개로 견준다.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from enum import Enum

import numpy as np

from .scan_matcher import MapMatcher, Pose2D, SearchResult, normalize_angle


@dataclass(frozen=True)
class RestoreCheckConfig:
    verify_samples: int = 10              # 견줄 스캔 수 (check_period 마다 하나)
    verify_accept_ratio: float = 0.75     # 평균 일치율이 이 이상이어야 맞는 자리다 (맞는 자리 최저: MH 0.794, M 0.889)
    verify_min_gain: float = 0.10         # 다른 자리가 이보다 더 맞으면 지금 자리는 틀린 것이다 (MH 틀림과 맞음의 차이 0.17 이상)
    verify_min_margin: float = 0.10       # 옮길 자리가 떨어진 다른 후보보다 이만큼은 더 맞아야 옮긴다
    verify_still_distance: float = 0.03   # (m) 견주는 동안 이보다 움직이면 처음부터 다시 모은다
    verify_still_yaw: float = math.radians(2.0)
    verify_recheck_distance: float = 0.3  # (m) 확인하지 못했으면 이만큼 달린 뒤 다시 섰을 때 또 본다


class Verdict(Enum):
    VERIFIED = 'verified'
    UNVERIFIED = 'unverified'
    CORRECT = 'correct'


@dataclass(frozen=True)
class Comparison:
    current_ratio: float
    best_pose: Pose2D
    best_ratio: float
    # 가장 좋은 자리에서 떨어진 다른 후보의 일치율. 높으면 헷갈리는 곳이다
    other_ratio: float


def distance(a: Pose2D, b: Pose2D) -> float:
    return math.hypot(a.x - b.x, a.y - b.y)


def turn(a: Pose2D, b: Pose2D) -> float:
    return abs(normalize_angle(a.yaw - b.yaw))


def mean_ratio(matcher: MapMatcher, scans: list[np.ndarray], sensor: Pose2D) -> float:
    return float(np.mean([matcher.ratio(points, sensor) for points in scans]))


def compare(matcher: MapMatcher, scans: list[np.ndarray], current: Pose2D, restored: Pose2D | None, found: SearchResult,
            ambiguity_distance: float, ambiguity_yaw: float) -> Comparison:
    """자세는 모두 지도에서의 센서 자세다. 순간 흔들림을 줄이려고 스캔 여러 개의 평균으로 견준다."""
    found_ratio = mean_ratio(matcher, scans, found.pose)
    best_pose, best_ratio, other_ratio = found.pose, found_ratio, found.runner_up_ratio
    if restored is not None:
        restored_ratio = mean_ratio(matcher, scans, restored)
        if restored_ratio > found_ratio:
            apart = distance(restored, found.pose) > ambiguity_distance or turn(restored, found.pose) > ambiguity_yaw
            best_pose, best_ratio = restored, restored_ratio
            other_ratio = found_ratio if apart else found.runner_up_ratio
    return Comparison(mean_ratio(matcher, scans, current), best_pose, best_ratio, other_ratio)


def judge(config: RestoreCheckConfig, result: Comparison, may_correct: bool) -> Verdict:
    if result.best_ratio - result.current_ratio > config.verify_min_gain:
        clear = (result.best_ratio >= config.verify_accept_ratio
                 and result.best_ratio - result.other_ratio >= config.verify_min_margin)
        return Verdict.CORRECT if clear and may_correct else Verdict.UNVERIFIED
    return Verdict.VERIFIED if result.current_ratio >= config.verify_accept_ratio else Verdict.UNVERIFIED


@dataclass
class RestoreCheck:
    """확인 한 번의 진행. 확인하지 못하면 로봇이 달린 뒤 다시 섰을 때 또 보고, 그때는 스스로 옮기지 않는다."""
    config: RestoreCheckConfig
    check_id: str
    # 되살린 센서 자세 (모르면 None: 지금 자리만 본다)
    restored: Pose2D | None
    may_correct: bool
    corrected: bool = False
    corrected_from: Pose2D | None = None
    ratio_before: float | None = None
    scans: list[np.ndarray] = field(default_factory=list)
    _anchor: Pose2D | None = None
    _failed_at: Pose2D | None = None
    _wait_until: float = -math.inf

    def add(self, now: float, points: np.ndarray, odom: Pose2D) -> bool:
        """
        스캔 하나를 더한다
        :param odom: 오도메트리 자세 (서 있는지 본다)
        :return: 견줄 만큼 모였으면 True
        """
        if now < self._wait_until:
            return False
        if self._failed_at is not None:
            if distance(odom, self._failed_at) < self.config.verify_recheck_distance:
                return False
            self._failed_at = None
        if self._anchor is not None and self._moved(odom, self._anchor):
            # 움직였으면 되살린 자리는 이제 로봇이 있는 곳이 아니다. 지금 자리만 보고, 스스로 옮기지 않는다
            self.restored = None
            self.may_correct = False
            self.scans.clear()
            self._anchor = None
        if self._anchor is None:
            self._anchor = odom
        self.scans.append(points)
        return len(self.scans) >= self.config.verify_samples

    def _moved(self, odom: Pose2D, anchor: Pose2D) -> bool:
        return distance(odom, anchor) > self.config.verify_still_distance or turn(odom, anchor) > self.config.verify_still_yaw

    def wait(self, until: float) -> None:
        """AMCL 이 모일 시간을 준다"""
        self._wait_until = until

    def note_corrected(self, now: float, settle: float, start: Pose2D, ratio_before: float) -> None:
        """한 번 옮겼다. AMCL 이 모일 시간을 준 뒤 같은 방법으로 다시 보되, 또 옮기지는 않는다"""
        self.corrected, self.may_correct, self.restored = True, False, None
        self.corrected_from, self.ratio_before = start, ratio_before
        self.scans.clear()
        self.wait(now + settle)

    def note_failed(self, odom: Pose2D) -> None:
        self.may_correct, self.restored, self._anchor = False, None, None
        self.scans.clear()
        self._failed_at = odom

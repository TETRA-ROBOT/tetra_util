"""재시작 뒤 위치 확인을 재추정 노드에 잇는다 (판정은 restore_check.py).

관제(tetra-single-api restored-pose-check.ts)가 되살린 위치를 AMCL 에 넘기고 제자리 갱신을 마친 뒤 ~/verify_request 로 부탁하면,
로봇이 서 있는 동안 스캔을 모아 견주고 ~/verify_result 로 답한다. 둘 다 std_msgs/String 의 JSON 이다.
- 요청: {"id": 문자열, "restored": {"x", "y", "yaw"} | null (base_footprint, map 프레임), "allow_correction": bool}
  {"id", "cancel": true} 면 그만둔다 (사람이 위치를 지정했거나 주행 모드를 나감). 답이 올 때까지 관제는 같은 id 로 다시 보낸다.
- 답: {"id", "state": "checking" | "verified" | "unverified", ...}. checking 은 요청을 받았다는 뜻이라 바로 낸다.
  unverified 뒤에도 로봇이 달렸다가 다시 섰을 때 또 보고, 맞으면 verified 를 낸다.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from typing import Callable

import numpy as np
from std_msgs.msg import String

from .restore_check import Comparison, RestoreCheck, RestoreCheckConfig, Verdict, compare, distance, judge
from .scan_matcher import MapMatcher, Pose2D, SearchWindow, base_pose_from_sensor, sensor_pose_from_base
from .search_worker import SearchWorker

# /initialpose 뒤 제자리 갱신(0.3 s × 3)이 끝나 AMCL 이 모일 때까지
SETTLE_S = 3.0


@dataclass(frozen=True)
class ScanSample:
    """한 주기에 잰 것. sensor 는 지도에서, mount 는 로봇에서 본 센서 자세"""
    now: float
    points: np.ndarray
    sensor: Pose2D
    mount: Pose2D
    odom: Pose2D


class RestoreVerifier:
    def __init__(self, config: RestoreCheckConfig, window: SearchWindow, ambiguity: tuple[float, float],
                 publish_result: Callable[[String], None], correct: Callable[[Pose2D], None], log: Callable[[str], None]) -> None:
        """
        :param window: 지금 자리 둘레에서 찾는 범위
        :param ambiguity: 다른 후보로 보는 거리 (m)·각도 (rad)
        :param correct: 로봇 자세(base_footprint)를 /initialpose 로 보내고 제자리 갱신을 부탁한다
        """
        self._config, self._window, self._ambiguity = config, window, ambiguity
        self._publish_result, self._correct, self._log = publish_result, correct, log
        self._check: RestoreCheck | None = None
        # 되살린 로봇 자세. 센서 장착 위치를 알아야 센서 자세가 되므로 첫 표본에서 바꾼다
        self._restored_base: Pose2D | None = None

    def active(self) -> bool:
        return self._check is not None

    def on_request(self, message: String) -> None:
        try:
            request = json.loads(message.data)
            restored = request.get('restored')
            pose = Pose2D(float(restored['x']), float(restored['y']), float(restored['yaw'])) if restored else None
            check_id = str(request['id'])
            if request.get('cancel') is True:
                self.cancel()
                return
        except (ValueError, KeyError, TypeError, AttributeError) as error:
            self._log(f'위치 확인 요청을 읽지 못했습니다: {error!r}')
            return
        # 관제는 답을 받을 때까지 같은 요청을 다시 보낸다. 이미 보고 있으면 받았다는 답만 다시 한다
        if self._check is None or self._check.check_id != check_id:
            self._check = RestoreCheck(self._config, check_id, None, request.get('allow_correction') is True)
            self._restored_base = pose
        self._send('checking')

    def cancel(self) -> None:
        self._check = None
        self._restored_base = None

    def start_over(self, now: float) -> None:
        """위치나 지도가 바뀌었다. 되살린 자리는 버리고 새 자리를 처음부터 다시 보되, 스스로 옮기지 않는다 (찾던 결과도 버려진다)"""
        if self._check is None:
            return
        self._check = RestoreCheck(self._config, self._check.check_id, None, False)
        self._check.wait(now + SETTLE_S)
        self._restored_base = None

    def on_foreign_initial_pose(self, pose: Pose2D, now: float) -> None:
        """이 노드가 보내지 않은 /initialpose. 관제가 되살린 자리를 보낸 것이 늦게 온 것이면 이어서 본다"""
        if self._restored_base is None or distance(pose, self._restored_base) >= 0.01:
            self.start_over(now)

    def on_sample(self, sample: ScanSample, matcher: MapMatcher,
                  worker: 'SearchWorker[tuple[Comparison, ScanSample]]') -> None:
        check = self._check
        if check is None:
            return
        if self._restored_base is not None and not check.scans and check.may_correct:
            check.restored = sensor_pose_from_base(self._restored_base, sample.mount)
        if not check.add(sample.now, sample.points, sample.odom):
            return
        scans, restored = list(check.scans), check.restored

        def search() -> tuple[Comparison, ScanSample]:
            found = matcher.search(sample.points, sample.sensor, self._window, *self._ambiguity)
            return compare(matcher, scans, sample.sensor, restored, found, *self._ambiguity), sample

        worker.start(search, lambda outcome: self._finish(check, *outcome))

    def _finish(self, check: RestoreCheck, result: Comparison, sample: ScanSample) -> None:
        """찾기 스레드에서 불린다. 그 사이 취소됐거나 새 요청이 왔으면 버린다"""
        if self._check is not check:
            return
        verdict = judge(self._config, result, check.may_correct)
        current = base_pose_from_sensor(sample.sensor, sample.mount)
        best = base_pose_from_sensor(result.best_pose, sample.mount)
        details = {'ratio': round(result.current_ratio, 3), 'best_ratio': round(result.best_ratio, 3),
                   'other_ratio': round(result.other_ratio, 3), 'pose': _pose_json(current), 'best_pose': _pose_json(best)}
        if verdict is Verdict.CORRECT:
            self._log(f'위치 확인: 더 잘 맞는 자리로 한 번 옮깁니다 ({distance(current, best):.2f} m) '
                      f'{json.dumps(details, ensure_ascii=False)}')
            check.note_corrected(sample.now, SETTLE_S, current, result.current_ratio)
            self._correct(best)
            return
        if check.corrected and check.corrected_from is not None:
            details.update(corrected=True, moved_m=round(distance(check.corrected_from, current), 3),
                           ratio_before=round(check.ratio_before or 0.0, 3))
        self._log(f'위치 확인: {verdict.value} {json.dumps(details, ensure_ascii=False)}')
        self._send(verdict.value, details)
        if verdict is Verdict.VERIFIED:
            self.cancel()
        else:
            check.note_failed(sample.odom)

    def _send(self, state: str, details: dict | None = None) -> None:
        if self._check is None:
            return
        self._publish_result(String(data=json.dumps({'id': self._check.check_id, 'state': state, **(details or {})})))


def _pose_json(pose: Pose2D) -> dict:
    return {'x': round(pose.x, 3), 'y': round(pose.y, 3), 'yaw_deg': round(math.degrees(pose.yaw), 1)}

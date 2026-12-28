import json
import math

import numpy as np
import pytest

pytest.importorskip('std_msgs')

from std_msgs.msg import String  # noqa: E402
from tetra_relocalization.restore_check import (Comparison, RestoreCheck, RestoreCheckConfig, Verdict,  # noqa: E402
                                                judge)
from tetra_relocalization.restore_verifier import RestoreVerifier, ScanSample  # noqa: E402
from tetra_relocalization.scan_matcher import (MapMatcher, Pose2D, SearchWindow,  # noqa: E402
                                               base_pose_from_sensor, sensor_pose_from_base)

CONFIG = RestoreCheckConfig(verify_samples=3)
HERE = Pose2D(0.0, 0.0, 0.0)
MOUNT = Pose2D(0.137, 0.0, 0.0)
WINDOW = SearchWindow(1.0, math.radians(30), 0.1, math.radians(2))


def comparison(current: float, best: float, other: float = 0.5) -> Comparison:
    return Comparison(current, Pose2D(0.5, 0.5, 0.0), best, other)


@pytest.mark.parametrize('current', [0.794, 0.839, 0.889])
def test_right_places_measured_on_robots_are_verified(current: float) -> None:
    assert judge(CONFIG, comparison(current, current + 0.03), True) is Verdict.VERIFIED


@pytest.mark.parametrize('current', [0.61, 0.69, 0.70])
def test_wrong_place_measured_on_mh_is_corrected(current: float) -> None:
    assert judge(CONFIG, comparison(current, 0.87, 0.70), True) is Verdict.CORRECT


def test_places_measured_on_h_where_both_ratios_pass() -> None:
    """실기 H: 서 있을 때 0.88, 약 9 cm 어긋났다고 본 자리 0.77. 절대값이 0.75 를 넘어도 차이를 먼저 본다"""
    assert judge(CONFIG, comparison(0.77, 0.88, 0.75), True) is Verdict.CORRECT
    assert judge(CONFIG, comparison(0.77, 0.88, 0.75), False) is Verdict.UNVERIFIED
    assert judge(CONFIG, comparison(0.79, 0.88, 0.75), True) is Verdict.VERIFIED


def test_never_moves_twice_or_to_an_ambiguous_or_poor_place() -> None:
    assert judge(CONFIG, comparison(0.65, 0.87), False) is Verdict.UNVERIFIED
    assert judge(CONFIG, comparison(0.65, 0.87, 0.80), True) is Verdict.UNVERIFIED
    assert judge(CONFIG, comparison(0.40, 0.70), True) is Verdict.UNVERIFIED


def test_changed_site_is_reported_not_moved() -> None:
    assert judge(CONFIG, comparison(0.60, 0.65), True) is Verdict.UNVERIFIED


def test_moving_drops_the_restored_place_and_starts_over() -> None:
    check = RestoreCheck(CONFIG, 'a', HERE, True)
    points = np.zeros((40, 2))
    assert not check.add(0.0, points, HERE)
    assert not check.add(1.0, points, HERE)
    assert not check.add(2.0, points, Pose2D(0.2, 0.0, 0.0))
    assert check.restored is None and not check.may_correct
    assert not check.add(3.0, points, Pose2D(0.2, 0.0, 0.0))
    assert check.add(4.0, points, Pose2D(0.2, 0.0, 0.0))


def test_failed_check_waits_until_the_robot_has_driven() -> None:
    check = RestoreCheck(CONFIG, 'a', HERE, True)
    check.note_failed(HERE)
    points = np.zeros((40, 2))
    assert not any(check.add(float(i), points, HERE) for i in range(20))
    away = Pose2D(1.0, 0.0, 0.0)
    assert [check.add(20.0 + i, points, away) for i in range(3)] == [False, False, True]


def test_sensor_and_base_poses_convert_back_and_forth() -> None:
    base, mount = Pose2D(1.0, -2.0, 0.7), Pose2D(0.3, 0.1, -0.4)
    back = base_pose_from_sensor(sensor_pose_from_base(base, mount), mount)
    assert (back.x, back.y, back.yaw) == pytest.approx((base.x, base.y, base.yaw))


# --- 방 하나로 끝까지: 요청 -> 모으기 -> 옮기기 -> 다시 확인 ---

def room_walls() -> np.ndarray:
    """10 m x 8 m 방, 한쪽에 기둥과 튀어나온 벽 (0.05 m 격자, 방 가운데가 원점)"""
    grid = np.zeros((200, 240), dtype=bool)
    grid[20, 20:220] = grid[180, 20:220] = True
    grid[20:181, 20] = grid[20:181, 219] = True
    grid[20:60, 80:84] = True
    grid[140:150, 150:160] = True
    return grid


def scan_from(walls: np.ndarray, sensor: Pose2D) -> np.ndarray:
    """격자를 따라가며 처음 만나는 벽까지 잰다"""
    points = []
    for angle in np.linspace(-math.pi, math.pi, 180, endpoint=False):
        for r in np.arange(0.2, 14.0, 0.02):
            x = sensor.x + r * math.cos(sensor.yaw + angle)
            y = sensor.y + r * math.sin(sensor.yaw + angle)
            row, col = int((y + 5.0) / 0.05), int((x + 6.0) / 0.05)
            if walls[row, col]:
                points.append((r * math.cos(angle), r * math.sin(angle)))
                break
    return np.array(points)


class InlineWorker:
    def start(self, task, on_done) -> bool:
        on_done(task())
        return True


class Rig:
    """AMCL 대신: 옮기라는 자세를 바로 지금 자세로 쓴다"""
    def __init__(self, believed: Pose2D, truth: Pose2D) -> None:
        walls = room_walls()
        self.matcher = MapMatcher(walls, 0.05, -6.0, -5.0, 0.10)
        self.believed, self.now = believed, 0.0
        self.points = scan_from(walls, sensor_pose_from_base(truth, MOUNT))
        self.results: list[dict] = []
        self.corrections: list[Pose2D] = []
        self.verifier = RestoreVerifier(CONFIG, WINDOW, (0.5, math.radians(15)),
                                        lambda message: self.results.append(json.loads(message.data)), self.correct,
                                        lambda _: None)

    def correct(self, pose: Pose2D) -> None:
        self.corrections.append(pose)
        self.believed = pose

    def request(self, restored: Pose2D | None, check_id: str = 'a', allow: bool = True) -> None:
        body = None if restored is None else {'x': restored.x, 'y': restored.y, 'yaw': restored.yaw}
        self.verifier.on_request(String(data=json.dumps({'id': check_id, 'restored': body, 'allow_correction': allow})))

    def run(self, cycles: int = 12) -> None:
        for _ in range(cycles):
            self.now += 1.0
            self.verifier.on_sample(ScanSample(self.now, self.points, sensor_pose_from_base(self.believed, MOUNT), MOUNT, HERE),
                                    self.matcher, InlineWorker())

    def states(self) -> list[str]:
        return [result['state'] for result in self.results]


TRUTH = Pose2D(0.5, 0.3, 0.2)


def test_right_pose_is_verified_without_moving() -> None:
    rig = Rig(TRUTH, TRUTH)
    rig.request(TRUTH)
    rig.run()
    assert rig.states() == ['checking', 'verified'] and not rig.corrections and not rig.verifier.active()


def test_amcl_that_slid_away_is_put_back_once() -> None:
    rig = Rig(Pose2D(0.6, 1.04, 0.2), TRUTH)
    rig.request(TRUTH)
    rig.run()
    assert rig.states() == ['checking', 'verified'] and len(rig.corrections) == 1
    assert math.hypot(rig.believed.x - TRUTH.x, rig.believed.y - TRUTH.y) < 0.12
    assert rig.results[-1]['corrected'] is True and rig.results[-1]['moved_m'] > 0.6
    assert rig.results[-1]['ratio_before'] < rig.results[-1]['ratio']


def test_wrong_saved_pose_is_found_nearby() -> None:
    # 실기 M: 저장된 자리 자체가 틀리면 되살린 자리와 지금 자리가 모두 틀리다
    wrong = Pose2D(0.9, -0.1, 0.35)
    rig = Rig(wrong, TRUTH)
    rig.request(wrong)
    rig.run()
    assert rig.states()[-1] == 'verified' and len(rig.corrections) == 1
    assert math.hypot(rig.believed.x - TRUTH.x, rig.believed.y - TRUTH.y) < 0.12


def test_robot_carried_far_away_is_reported_and_not_moved() -> None:
    far = Pose2D(-3.5, -3.0, 2.0)
    rig = Rig(far, TRUTH)
    rig.request(far)
    rig.run()
    assert rig.states()[-1] == 'unverified' and rig.believed == far and rig.verifier.active()


def test_pose_given_by_a_person_is_checked_from_the_start_without_moving_it() -> None:
    rig = Rig(TRUTH, TRUTH)
    rig.request(TRUTH)
    rig.run(2)
    # 되살린 자리를 보낸 /initialpose 가 늦게 오면 이어서 본다
    rig.verifier.on_foreign_initial_pose(TRUTH, rig.now)
    rig.run(1)
    assert rig.states() == ['checking', 'verified']
    rig.request(TRUTH, 'b')
    rig.believed = Pose2D(0.6, 1.04, 0.2)
    rig.verifier.on_foreign_initial_pose(rig.believed, rig.now)
    rig.run()
    assert rig.states()[2:] == ['checking', 'unverified'] and not rig.corrections


def test_cancel_request_ends_the_check() -> None:
    rig = Rig(TRUTH, TRUTH)
    rig.request(TRUTH)
    rig.verifier.on_request(String(data='{"id": "a", "cancel": true}'))
    rig.run()
    assert rig.states() == ['checking'] and not rig.verifier.active()


def test_repeated_request_is_acknowledged_without_starting_over_and_bad_json_is_ignored() -> None:
    rig = Rig(TRUTH, TRUTH)
    rig.request(TRUTH)
    rig.run(2)
    rig.request(TRUTH)
    rig.run(1)
    assert rig.states() == ['checking', 'checking', 'verified']
    rig.verifier.on_request(String(data='not json'))
    rig.verifier.on_request(String(data='[]'))
    assert not rig.verifier.active()


def test_without_permission_it_only_reports() -> None:
    rig = Rig(Pose2D(0.6, 1.04, 0.2), TRUTH)
    rig.request(None, allow=False)
    rig.run()
    assert rig.states() == ['checking', 'unverified'] and not rig.corrections

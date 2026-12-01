"""찾기를 실행기 밖 스레드에서 돌려도 결과는 그대로이고, 부른 쪽(실행기 콜백)은 기다리지 않는다."""
import math
import threading

from tetra_relocalization.policy import Decision, PolicyConfig, decide, find_correction
from tetra_relocalization.scan_matcher import MapMatcher, Pose2D, SearchWindow
from tetra_relocalization.search_worker import SearchWorker

from test_scan_matcher import LOCAL, RESOLUTION, WIDE, room_map, visible_points


def _inline_search(matcher: MapMatcher, points, current: Pose2D, ratio: float, windows: list[SearchWindow],
                   config: PolicyConfig):
    """예전 relocalizer_node._relocalize 안의 반복 그대로"""
    decision, result = Decision.NO_MATCH, None
    for window in windows:
        result = matcher.search(points, current, window, 0.5, math.radians(15))
        decision = decide(config, current, ratio, result)
        if decision is not Decision.NO_MATCH:
            break
    return decision, result


def test_background_search_gives_the_same_result_as_the_inline_search() -> None:
    grid = room_map()
    matcher = MapMatcher(grid, RESOLUTION, 0.0, 0.0, hit_tolerance=0.1)
    truth = Pose2D(6.0, 5.0, math.radians(-100))
    points = visible_points(grid, truth)
    lost_at = Pose2D(4.5, 3.5, math.radians(60))  # 0.25 m·10° 수준이 아니라 2 m·160° 틀린 자리
    config = PolicyConfig()
    ratio = matcher.ratio(points, lost_at)
    expected = _inline_search(matcher, points, lost_at, ratio, [LOCAL, WIDE], config)

    finished = threading.Event()
    received = []
    worker = SearchWorker(on_error=lambda error: received.append(error))
    assert worker.start(
        lambda: find_correction(matcher, points, lost_at, ratio, [LOCAL, WIDE], config, 0.5, math.radians(15)),
        lambda outcome: (received.append(outcome), finished.set()))
    assert finished.wait(60.0)
    # 같은 계산을 다른 스레드에서 했을 뿐이라 결정·자세·점수가 모두 같다
    assert received == [expected]


def test_caller_is_not_blocked_and_only_one_search_runs() -> None:
    release = threading.Event()
    finished = threading.Event()
    results = []
    worker: SearchWorker[int] = SearchWorker(on_error=lambda error: results.append(error))

    def slow_search() -> int:
        release.wait(10.0)
        return 7

    # start 는 찾기를 기다리지 않고 바로 돌아온다 (예전에는 타이머 콜백이 수 초 묶였다)
    assert worker.start(slow_search, lambda value: (results.append(value), finished.set()))
    assert worker.busy()
    assert not worker.start(lambda: 1, results.append)
    release.set()
    assert finished.wait(10.0)
    worker.join(5.0)
    assert results == [7]
    assert not worker.busy()


def test_errors_in_the_search_thread_are_reported() -> None:
    errors = []
    reported = threading.Event()
    worker: SearchWorker[int] = SearchWorker(on_error=lambda error: (errors.append(error), reported.set()))

    def broken() -> int:
        raise ValueError('bad map')

    assert worker.start(broken, lambda value: None)
    assert reported.wait(5.0)
    assert isinstance(errors[0], ValueError)

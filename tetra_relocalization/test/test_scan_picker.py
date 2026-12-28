from tetra_relocalization.scan_picker import SkipWatch, pick_scan

NOW = 100.0
SCANS = [99.99, 99.93, 99.86, 98.0]  # 스캔 시각, 새것부터


def pick(known_until: float, scans: list[float] = SCANS) -> tuple[float, str] | None:
    """known_until 까지의 TF 만 와 있을 때"""
    return pick_scan(scans, lambda stamp: NOW - stamp, 1.0, lambda stamp: f'pose@{stamp}' if stamp <= known_until else None)


def test_uses_the_newest_scan_when_its_transform_is_known() -> None:
    assert pick(100.0) == (99.99, 'pose@99.99')


def test_falls_back_when_only_the_newest_scan_is_too_fresh() -> None:
    assert pick(99.95) == (99.93, 'pose@99.93')


def test_nothing_when_no_scan_can_be_placed() -> None:
    assert pick(90.0) is None
    assert pick(100.0, []) is None


def test_old_scans_are_not_used_even_if_they_can_be_placed() -> None:
    assert pick(98.5) is None


def test_skip_is_reported_once_until_it_recovers() -> None:
    watch = SkipWatch(10.0)
    assert [watch.skipped(float(t)) for t in range(13)] == [False] * 10 + [True, False, False]
    watch.reset()
    assert not watch.skipped(20.0) and watch.skipped(30.0)

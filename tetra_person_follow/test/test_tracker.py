import math

from tetra_person_follow.fusion import Detection
from tetra_person_follow.tracker import PersonTracker, TrackerParams, TrackInput, select_lock_target


def item(x, y, confidence=0.9, lockable=True, source='lidar', appearance=None):
    return TrackInput(x, y, Detection(x, y, confidence, lockable, source, appearance))


PARAMS = TrackerParams()


def test_lock_nearest_in_front():
    target, reason = select_lock_target([item(1.2, 0.0), item(3.0, 0.0)], PARAMS)
    assert reason == 'locked' and target.x == 1.2


def test_lock_refuses_ambiguous_people():
    target, reason = select_lock_target([item(1.0, 0.4), item(1.2, -0.5)], PARAMS)
    assert target is None and reason == 'ambiguous'


def test_lock_refuses_nobody_or_behind_or_unconfirmed():
    assert select_lock_target([], PARAMS)[1] == 'no_person'
    assert select_lock_target([item(-1.0, 0.0)], PARAMS)[1] == 'no_person'
    assert select_lock_target([item(1.0, 0.0, lockable=False)], PARAMS)[1] == 'not_confirmed'


def test_follow_walking_person_and_lose_after_timeout():
    tracker = PersonTracker(PARAMS)
    assert tracker.lock([item(1.0, 0.0)], 0.0) == 'locked'
    for step in range(1, 21):
        t = step * 0.1
        tracker.update([item(1.0 + 0.8 * t, 0.0), item(1.0, 2.0)], t)
    snap = tracker.snapshot()
    assert tracker.state == 'locked' and abs(snap.x - 2.6) < 0.1 and abs(snap.vx - 0.8) < 0.3
    tracker.update([], 2.5)
    assert tracker.state == 'locked'
    tracker.update([], 3.2)
    assert tracker.state == 'lost' and tracker.lost_reason == 'not_seen'


def test_two_people_crossing_becomes_ambiguous():
    tracker = PersonTracker(PARAMS)
    tracker.lock([item(1.0, 0.0)], 0.0)
    for step in range(1, 10):
        tracker.update([item(1.0, 0.3), item(1.0, -0.3)], step * 0.1)
    assert tracker.state == 'lost' and tracker.lost_reason == 'ambiguous'


def test_low_confidence_does_not_count_as_seen():
    tracker = PersonTracker(PARAMS)
    tracker.lock([item(1.0, 0.0)], 0.0)
    for step in range(1, 13):
        tracker.update([item(1.0, 0.0, confidence=0.2, lockable=False)], step * 0.1)
    assert tracker.state == 'lost'


def test_release_returns_to_idle():
    tracker = PersonTracker(PARAMS)
    tracker.lock([item(1.0, 0.0)], 0.0)
    tracker.release()
    assert tracker.state == 'idle' and tracker.snapshot() is None
    assert math.isclose(PARAMS.lost_timeout, 1.0)

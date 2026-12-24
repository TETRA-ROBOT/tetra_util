import math

import numpy as np

from tetra_person_follow.fusion import CameraFrame, CameraObservation, camera_detections, fusion_detections
from tetra_person_follow.scan_people import PersonCandidate

FOV = (math.radians(43), math.radians(-43))


def candidate(x, y, confidence=0.9):
    return PersonCandidate(x, y, 0.3, 'pair', confidence)


def box_around(bearing, half=0.15, point=None):
    return CameraObservation(bearing + half, bearing - half, point, np.full((16, 8), 1 / 128), 0.9)


def test_confirmed_in_view_unconfirmed_not_lockable():
    frame = CameraFrame((box_around(0.0),), *FOV)
    detections = fusion_detections([candidate(1.0, 0.0), candidate(1.0, 0.6)], [frame])
    confirmed, unconfirmed = detections
    assert confirmed.source == 'fusion' and confirmed.lockable and confirmed.appearance is not None
    assert not unconfirmed.lockable and unconfirmed.confidence < 0.3


def test_outside_view_uses_lidar_rules_and_stale_camera_falls_back():
    frame = CameraFrame((), *FOV)
    side = fusion_detections([candidate(0.0, 1.0)], [frame])[0]
    assert side.source == 'lidar' and side.lockable
    assert fusion_detections([candidate(1.0, 0.0)], [])[0].source == 'lidar'


def test_depth_mismatch_rejects_box_and_camera_only_person_added():
    frame = CameraFrame((box_around(0.0, point=(3.0, 0.0)),), *FOV)
    detections = fusion_detections([candidate(1.0, 0.0)], [frame])
    assert not detections[0].lockable
    assert detections[1].source == 'camera' and not detections[1].lockable


def feet_at(x, y, kind='pair'):
    points = ((x, y + 0.1), (x, y - 0.1)) if kind == 'pair' else ((x, y),)
    return PersonCandidate(x, y, 0.2, kind, 0.9 if kind == 'pair' else 0.4, points)


def test_feet_confirm_person_when_box_is_missing_up_close():
    frame = CameraFrame((), *FOV, (feet_at(0.95, 0.0),))
    near, chair = fusion_detections([candidate(1.0, 0.0), candidate(1.0, 0.6)], [frame])
    assert near.source == 'feet' and near.lockable and len(near.feet) == 2
    assert not chair.lockable and chair.confidence < 0.3
    # 한 발만 보이면 따라가기는 이어지지만 새로 잠그지는 않는다
    lone = fusion_detections([candidate(1.0, 0.0)], [CameraFrame((), *FOV, (feet_at(1.0, 0.0, 'leg'),))])[0]
    assert not lone.lockable and lone.confidence >= 0.3


def test_each_candidate_uses_the_camera_that_sees_it():
    front = CameraFrame((box_around(0.0),), *FOV)
    rear = CameraFrame((box_around(math.pi),), math.pi + FOV[0], math.pi + FOV[1])
    ahead, behind = fusion_detections([candidate(1.0, 0.0), candidate(-1.0, 0.0)], [front, rear])
    assert ahead.source == 'fusion' and behind.source == 'fusion'


def test_camera_mode_counts_shared_person_once_and_locks_on_feet():
    seen = box_around(0.0, point=(1.0, 0.0))
    frames = [CameraFrame((seen,), *FOV, (feet_at(1.0, 0.0),)), CameraFrame((box_around(0.0, point=(1.05, 0.0)),), *FOV)]
    assert len(camera_detections(frames)) == 1
    only_feet = camera_detections([CameraFrame((), *FOV, (feet_at(1.0, 0.0),))])
    assert only_feet[0].lockable and only_feet[0].source == 'feet'

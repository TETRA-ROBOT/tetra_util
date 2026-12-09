import math

import numpy as np

from tetra_person_follow.fusion import CameraFrame, CameraObservation, fusion_detections
from tetra_person_follow.scan_people import PersonCandidate

FOV = (math.radians(43), math.radians(-43))


def candidate(x, y, confidence=0.9):
    return PersonCandidate(x, y, 0.3, 'pair', confidence)


def box_around(bearing, half=0.15, point=None):
    return CameraObservation(bearing + half, bearing - half, point, np.full((16, 8), 1 / 128), 0.9)


def test_confirmed_in_view_unconfirmed_not_lockable():
    frame = CameraFrame((box_around(0.0),), *FOV)
    detections = fusion_detections([candidate(1.0, 0.0), candidate(1.0, 0.6)], frame)
    confirmed, unconfirmed = detections
    assert confirmed.source == 'fusion' and confirmed.lockable and confirmed.appearance is not None
    assert not unconfirmed.lockable and unconfirmed.confidence < 0.3


def test_outside_view_uses_lidar_rules_and_stale_camera_falls_back():
    frame = CameraFrame((), *FOV)
    side = fusion_detections([candidate(0.0, 1.0)], frame)[0]
    assert side.source == 'lidar' and side.lockable
    assert fusion_detections([candidate(1.0, 0.0)], None)[0].source == 'lidar'


def test_depth_mismatch_rejects_box_and_camera_only_person_added():
    frame = CameraFrame((box_around(0.0, point=(3.0, 0.0)),), *FOV)
    detections = fusion_detections([candidate(1.0, 0.0)], frame)
    assert not detections[0].lockable
    assert detections[1].source == 'camera' and not detections[1].lockable

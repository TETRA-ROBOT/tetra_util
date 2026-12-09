import math

from tetra_person_follow.geometry import Pose2D
from tetra_person_follow.mode_select import ModeDecision
from tetra_person_follow.status_report import (
    SensorReport, StreamState, build_status, camera_info_topic_for, target_json)
from tetra_person_follow.tracker import TrackSnapshot


def test_camera_info_topic():
    assert camera_info_topic_for('/camera1/color/image_raw') == '/camera1/color/camera_info'
    assert camera_info_topic_for('/camera1/depth/image_rect_raw') == '/camera1/depth/camera_info'


def test_target_in_base_and_map():
    snap = TrackSnapshot(3, 2.0, 1.0, 0.0, 0.0, 0.8, 9.5, 'fusion')
    base_in_track = Pose2D(1.0, 1.0, 0.0)
    target = target_json(snap, base_in_track.inverse(), Pose2D(10.0, 0.0, math.pi / 2), 10.0)
    assert target['distance'] == 1.0 and target['bearing'] == 0.0
    assert target['x'] == 9.0 and target['y'] == 2.0 and target['age_s'] == 0.5
    assert target_json(snap, base_in_track.inverse(), None, 10.0)['x'] is None


def test_status_keys():
    sensors = SensorReport(StreamState('/scan', True, 15.0), StreamState('/c', True, 15.0, True),
                           StreamState('/d', False, 0.0, False), False, 'model_not_found', True)
    status = build_status('idle', 'auto', ModeDecision('lidar', 'no_detector', None), None, sensors, None, 2, 1.0)
    assert set(status) == {'state', 'mode', 'requested_mode', 'mode_reason', 'degraded_from', 'lost_reason',
                           'sensors', 'target', 'candidates', 'stamp'}
    assert status['sensors']['detector'] == {'available': False, 'kind': None, 'detail': 'model_not_found'}

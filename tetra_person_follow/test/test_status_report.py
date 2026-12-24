import math

from tetra_person_follow.geometry import Pose2D
from tetra_person_follow.mode_select import ModeDecision
from tetra_person_follow.camera_topics import camera_info_topic_for, depth_topic_for, parse_color_topics
from tetra_person_follow.sensor_hub import CameraFacts, SensorHub, StaticFacts
from tetra_person_follow.camera_topics import camera_topics
from tetra_person_follow.status_report import SensorReport, StreamState, build_status, target_json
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


def test_camera_names():
    assert depth_topic_for('/camera1/color/image_raw') == '/camera1/depth/image_rect_raw'
    assert depth_topic_for('/camera/image_raw') == ''
    assert parse_color_topics(' /a/image, /b/image,/a/image,') == ['/a/image', '/b/image']
    assert parse_color_topics('') == ['/camera1/color/image_raw']


def test_hub_reports_each_camera_and_never_mixes_two_halves():
    hub = SensorHub('/scan', [camera_topics('/camera/image_raw'), camera_topics('/camera1/color/image_raw')])
    for tick in range(20):
        hub.mark('color:0', tick * 0.1)
        hub.mark('depth:1', tick * 0.1)
    # 0 번은 컬러만, 1 번은 깊이만 온다: 합쳐서 camera 모드가 된다고 하면 안 된다
    facts = StaticFacts(True, '', True, (CameraFacts(True, False, True, 1, 0), CameraFacts(True, True, True)))
    health = hub.health(facts, 1.95)
    assert health.color and not health.depth
    cameras = hub.report(facts, 1.95).to_json()['cameras']
    assert cameras[0]['ready'] and cameras[0]['people'] == 1 and not cameras[0]['depth']
    assert cameras[1]['reason'] == 'no_camera'


def test_target_feet_on_map():
    snap = TrackSnapshot(1, 1.0, 0.0, 0.0, 0.0, 0.8, 1.0, 'feet', ((1.0, 0.1), (1.0, -0.1)))
    target = target_json(snap, Pose2D(0.0, 0.0, 0.0), Pose2D(2.0, 0.0, 0.0), 1.0)
    assert target['feet'] == [{'x': 3.0, 'y': 0.1}, {'x': 3.0, 'y': -0.1}]

from synthetic import CAMERA, POSE, YELLOW, render, straight
from tetra_line_follow.settings_rules import apply_updates, camera_info_topic_for
from tetra_line_follow.pipeline import DetectionSettings, detect
from tetra_line_follow.status_report import build_status

SENSORS_OK = {'image': {'topic': '/camera1/color/image_raw', 'alive': True, 'rate_hz': 15.0}, 'camera_info': True, 'tf_ok': True}


def test_runtime_updates_are_validated_all_or_nothing():
    current = DetectionSettings()
    updated, error = apply_updates(current, {'color': '#00FF00', 'width_m': 0.03})
    assert error is None and updated.color == '#00ff00' and updated.width_m == 0.03
    kept, error = apply_updates(current, {'color': 'blue', 'width_m': 2.0})
    assert error and kept == current
    _, error = apply_updates(current, {'color': 'purple'})
    assert error
    _, error = apply_updates(current, {'tolerance': 'x'})
    assert error


def test_camera_info_topic():
    assert camera_info_topic_for('/camera1/color/image_raw') == '/camera1/color/camera_info'


def test_status_found_has_line_numbers():
    settings = DetectionSettings(color='yellow', width_m=0.05)
    result = detect(render([(straight(0.1), 0.05, YELLOW, None)]), CAMERA, POSE, settings).result
    status = build_status(result, settings, SENSORS_OK, 1.0)
    assert status['found'] and status['lost_reason'] is None
    assert abs(status['line']['lateral_offset_m'] - 0.1) < 0.03
    assert status['settings']['color'] == 'yellow'


def test_status_sensor_reasons_win():
    settings = DetectionSettings()
    no_image = dict(SENSORS_OK, image={'topic': 't', 'alive': False, 'rate_hz': 0.0})
    assert build_status(None, settings, no_image, 0.0)['lost_reason'] == 'no_image'
    assert build_status(None, settings, dict(SENSORS_OK, tf_ok=False), 0.0)['lost_reason'] == 'no_tf'
    assert build_status(None, settings, dict(SENSORS_OK, camera_info=False), 0.0)['lost_reason'] == 'no_camera_info'
    assert build_status(None, settings, SENSORS_OK, 0.0)['lost_reason'] == 'no_image'

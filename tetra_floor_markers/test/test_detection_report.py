import json

import numpy as np

from synthetic_scene import CAMERA_MATRIX
from tetra_floor_markers.detection_report import CameraModel, SizeDefaults, build_report, is_calibrated
from tetra_floor_markers.marker_detection import RawDetection
from tetra_floor_markers.marker_specs import parse_marker_specs

DEFAULTS = SizeDefaults(0.15, 0.4)
CAMERA = CameraModel('camera_color_optical_frame', CAMERA_MATRIX.ravel().tolist(), [])
# 0.15 m 정사각형을 1 m 앞 정면에서 본 꼭짓점 (fx 600 → 한 변 90 px)
SQUARE_CORNERS = np.array([[274.5, 194.5], [364.5, 194.5], [364.5, 284.5], [274.5, 284.5]])


def test_heartbeat_without_detections_or_camera_info():
    report = build_report('camera_link', (12, 34), -5.0, (640, 480), None, [], {}, DEFAULTS)
    assert report == {'frame_id': 'camera_link', 'stamp': {'sec': 12, 'nanosec': 34}, 'latency_ms': 0.0,
                      'image_size': [640, 480], 'calibrated': False, 'detections': []}
    json.dumps(report)


def test_uncalibrated_camera_reports_corners_but_no_pose():
    zero_camera = CameraModel('', [0.0] * 9, [])
    assert not is_calibrated(zero_camera)
    report = build_report('camera_link', (0, 0), 1.0, (640, 480), zero_camera,
                          [RawDetection('QR', 'A', SQUARE_CORNERS, True)], {}, DEFAULTS)
    assert report['frame_id'] == 'camera_link'  # camera_info frame_id 가 비면 영상 것을 쓴다
    detection = report['detections'][0]
    assert detection['pose'] is None and detection['reprojection_px'] is None
    assert detection['corners'][0] == [274.5, 194.5]


def test_calibrated_detection_has_pose_size_and_ambiguity_flag():
    specs = parse_marker_specs('{"APRILTAG:7": [0.15, null]}')
    detections = [RawDetection('APRILTAG', '7', SQUARE_CORNERS, True),
                  RawDetection('BARCODE', '880', SQUARE_CORNERS, True)]
    report = build_report('camera_link', (1, 2), 3.0, (640, 480), CAMERA, detections, specs, DEFAULTS)
    assert report['frame_id'] == 'camera_color_optical_frame' and report['calibrated']
    tag, barcode = report['detections']
    assert tag['size'] == [0.15, 0.15] and not tag['yaw_ambiguous']
    assert abs(tag['pose']['translation']['z'] - 1.0) < 1e-6
    assert abs(abs(tag['pose']['rotation']['x']) - 1.0) < 1e-6  # 정면 = x 축 180° 회전
    assert barcode['size'] == [0.15, 0.15 * 0.4] and barcode['yaw_ambiguous']
    json.loads(json.dumps(report))


def test_inexact_corners_have_no_pose():
    report = build_report('c', (0, 0), 0.0, (640, 480), CAMERA,
                          [RawDetection('BARCODE', '1', SQUARE_CORNERS, False)], {}, DEFAULTS)
    assert report['detections'][0]['pose'] is None


def test_numpy_camera_matrix_still_gives_json_serialisable_report():
    # rclpy 의 CameraInfo.k·d 는 numpy 배열로 온다
    numpy_camera = CameraModel('cam', np.asarray(CAMERA_MATRIX.ravel()), np.zeros(5))
    report = build_report('c', (0, 0), 0.0, (640, 480), numpy_camera,
                          [RawDetection('APRILTAG', '7', SQUARE_CORNERS, True)], {}, DEFAULTS)
    assert report['calibrated'] is True
    json.dumps(report)

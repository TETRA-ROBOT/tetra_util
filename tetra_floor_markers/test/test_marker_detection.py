"""합성 영상으로 검출 → 꼭짓점 순서 → PnP 까지 확인한다 (OpenCV 4.6 기준)."""

import cv2
import numpy as np
import pytest

from synthetic_scene import (
    CAMERA_MATRIX, apriltag_texture, ean13_code, ean13_texture, floor_view_pose, qr_texture, render_view,
    rotation_error_deg, rotation_z, yaw_error_deg)
from tetra_floor_markers.marker_detection import MarkerDetector
from tetra_floor_markers.pose_estimation import estimate_pose, marker_object_points

QR_TEXT = 'FLOOR-A01'
EAN_CODE = ean13_code('590123412345')
QR_SIZE = (0.15, 0.15)
TAG_SIZE = (0.15, 0.15)
BARCODE_SIZE = (0.20, 0.20 * 38 / 95)  # 95 모듈 × 38 모듈 막대

DETECTOR = MarkerDetector()


def textures():
    return {'QR': (qr_texture(QR_TEXT), QR_SIZE, QR_TEXT),
            'APRILTAG': (apriltag_texture(7), TAG_SIZE, '7'),
            'BARCODE': (ean13_texture(EAN_CODE), BARCODE_SIZE, EAN_CODE)}


TEXTURES = textures()


def detect_single(kind, distance, tilt, yaw):
    texture, size, code = TEXTURES[kind]
    rotation, translation = floor_view_pose(distance, tilt, yaw)
    image = render_view(texture, size, rotation, translation)
    detections = DETECTOR.detect(image, [kind])
    assert [detection.code for detection in detections] == [code], f'{kind} {distance} m {tilt}° {yaw}°'
    return detections[0], size, rotation, translation


def projected_corners(size, rotation, translation):
    points, _ = cv2.projectPoints(marker_object_points(*size), cv2.Rodrigues(rotation)[0], translation,
                                  CAMERA_MATRIX, None)
    return points.reshape(4, 2)


@pytest.mark.parametrize('kind', ['QR', 'APRILTAG'])
@pytest.mark.parametrize('yaw', [0, 90, 180, 270, 35])
def test_square_marker_corners_follow_printed_orientation(kind, yaw):
    detection, size, rotation, translation = detect_single(kind, 0.6, 20, yaw)
    error_px = np.linalg.norm(detection.corners - projected_corners(size, rotation, translation), axis=1)
    # QR 오른쪽 아래는 실제 모서리가 아니라 4.6 이 추정한 점이라 더 너그럽게 본다
    assert error_px.max() < (2.5 if kind == 'QR' else 0.5)


@pytest.mark.parametrize('yaw', [0, 90, 180, 270, 35, 160])
def test_barcode_corners_are_bar_extents_up_to_180_degrees(yaw):
    detection, size, rotation, translation = detect_single('BARCODE', 0.5, 20, yaw)
    assert detection.corners_exact
    truth = projected_corners(size, rotation, translation)
    flipped_truth = truth[[2, 3, 0, 1]]
    error_px = min(np.linalg.norm(detection.corners - truth, axis=1).max(),
                   np.linalg.norm(detection.corners - flipped_truth, axis=1).max())
    assert error_px < 1.5
    # 가로 축은 영상 오른쪽을 향한다 (어느 쪽을 위로 볼지 정한 규칙). 거의 세로면 원근에 따라 어느 쪽이든 될 수 있다
    width_axis = detection.corners[1] - detection.corners[0]
    assert width_axis[0] / np.linalg.norm(width_axis) > -0.1


# (종류, 거리 m, 기울기 °, 표식 yaw °) — 각 검출기가 안정적으로 읽는 범위 안에서 고른다 (README 정밀도 표)
POSE_CASES = [
    ('APRILTAG', 0.5, 0, 0), ('APRILTAG', 1.0, 30, 120), ('APRILTAG', 1.5, 45, 30), ('APRILTAG', 2.0, 20, 200),
    ('QR', 0.5, 20, 30), ('QR', 0.8, 45, 0), ('QR', 1.0, 20, 200),
    ('BARCODE', 0.5, 20, 0), ('BARCODE', 0.5, 45, 0), ('BARCODE', 0.5, 20, 30),
]


@pytest.mark.parametrize('kind, distance, tilt, yaw', POSE_CASES)
def test_pose_matches_synthetic_truth(kind, distance, tilt, yaw):
    detection, size, rotation, translation = detect_single(kind, distance, tilt, yaw)
    pose = estimate_pose(detection.corners, size, CAMERA_MATRIX.ravel(), [])
    assert pose is not None
    if kind == 'BARCODE':
        rotation_candidates = [rotation, rotation @ rotation_z(np.pi)]
        rotation = min(rotation_candidates, key=lambda candidate: rotation_error_deg(candidate, pose.rotation))
    translation_error = np.linalg.norm(np.subtract(pose.translation, translation))
    assert translation_error < 0.01 * distance + 0.002
    assert yaw_error_deg(rotation, pose.rotation) < 1.5
    # 정면(기울기 0)은 평면 표식의 기울기 추정이 원래 흔들리므로 전체 각도는 기울어진 경우만 본다
    # QR 은 오른쪽 아래 꼭짓점이 추정값이라 기울기 오차가 더 크다 (README 정밀도 표)
    if tilt >= 20:
        assert rotation_error_deg(rotation, pose.rotation) < {'APRILTAG': 1.0, 'QR': 4.0, 'BARCODE': 2.0}[kind]
    assert pose.reprojection_px < 1.0


def test_two_markers_with_same_code_are_both_reported():
    texture, size, _ = TEXTURES['APRILTAG']
    rotation, translation = floor_view_pose(0.8, 10, 0, offset_m=(-0.15, 0.0))
    left_image = render_view(texture, size, rotation, translation, seed=1)
    rotation, translation = floor_view_pose(0.8, 10, 0, offset_m=(0.15, 0.0))
    right_image = render_view(texture, size, rotation, translation, seed=2)
    combined = np.minimum(left_image, right_image)  # 바닥은 같은 회색이라 어두운 쪽을 고르면 두 표식이 다 남는다
    detections = DETECTOR.detect(combined, ['APRILTAG'])
    assert sorted(detection.code for detection in detections) == ['7', '7']


def test_only_requested_kinds_are_detected():
    detection_kinds = {detection.kind for detection in DETECTOR.detect(
        render_view(TEXTURES['APRILTAG'][0], TAG_SIZE, *floor_view_pose(0.6, 10, 0)), ['QR', 'BARCODE'])}
    assert detection_kinds == set()


def test_blank_image_gives_nothing():
    assert DETECTOR.detect(np.full((480, 640), 200, np.uint8), ['QR', 'BARCODE', 'APRILTAG']) == []

import cv2
import numpy as np
import pytest

from synthetic_scene import CAMERA_MATRIX, floor_view_pose, quaternion_to_matrix, rotation_error_deg
from tetra_floor_markers.barcode_corners import order_barcode_box
from tetra_floor_markers.pose_estimation import (
    distortion_array, estimate_pose, marker_object_points, rotation_matrix_to_quaternion)


def project(size, rotation, translation, distortion=None):
    object_points = marker_object_points(*size)
    image_points, _ = cv2.projectPoints(object_points, cv2.Rodrigues(rotation)[0], translation, CAMERA_MATRIX,
                                        None if distortion is None else np.array(distortion))
    return image_points.reshape(4, 2)


@pytest.mark.parametrize('axis, angle', [((1, 0, 0), 3.1), ((0, 1, 0), 3.14159), ((0, 0, 1), 3.0),
                                         ((1, 1, 1), 2.0), ((0.2, -1, 0.3), 0.4), ((1, 0, 0), 0.0)])
def test_quaternion_round_trip_including_near_180_degrees(axis, angle):
    rotation_vector = np.array(axis, dtype=float) / np.linalg.norm(axis) * angle
    rotation, _ = cv2.Rodrigues(rotation_vector)
    quaternion = rotation_matrix_to_quaternion(rotation)
    assert quaternion[3] >= 0.0
    assert np.allclose(quaternion_to_matrix(quaternion), rotation, atol=1e-9)


def test_object_points_follow_marker_axes():
    # 인쇄물 TL 은 -x(왼쪽) +y(위)
    points = marker_object_points(0.2, 0.1)
    assert points[0].tolist() == [-0.1, 0.05, 0.0]
    assert points[2].tolist() == [0.1, -0.05, 0.0]


@pytest.mark.parametrize('size', [(0.15, 0.15), (0.3, 0.12)])
@pytest.mark.parametrize('tilt, yaw', [(10, 0), (30, 75), (45, 200)])
def test_exact_corners_give_exact_pose(size, tilt, yaw):
    rotation, translation = floor_view_pose(1.2, tilt, yaw)
    pose = estimate_pose(project(size, rotation, translation), size, CAMERA_MATRIX.ravel(), [])
    assert pose is not None
    assert np.allclose(pose.translation, translation, atol=1e-6)
    assert rotation_error_deg(rotation, pose.rotation) < 1e-3
    assert pose.reprojection_px < 1e-4


def test_plumb_bob_distortion_is_used():
    distortion = [-0.25, 0.08, 0.001, -0.001, 0.0]
    rotation, translation = floor_view_pose(1.0, 30, 20, offset_m=(0.4, 0.25))
    corners = project((0.15, 0.15), rotation, translation, distortion)
    with_distortion = estimate_pose(corners, (0.15, 0.15), CAMERA_MATRIX.ravel(), distortion)
    without_distortion = estimate_pose(corners, (0.15, 0.15), CAMERA_MATRIX.ravel(), [])
    assert np.allclose(with_distortion.translation, translation, atol=1e-5)
    assert np.linalg.norm(np.subtract(without_distortion.translation, translation)) > 0.01


def test_distortion_array_ignores_empty_zero_or_odd_lengths():
    assert distortion_array([]) is None
    assert distortion_array(None) is None
    assert distortion_array([0.0] * 5) is None
    assert distortion_array([0.1, 0.2, 0.3]) is None
    assert distortion_array([0.1, 0, 0, 0, 0]).shape == (5, 1)


def test_marker_behind_camera_or_degenerate_corners_give_none():
    assert estimate_pose([[10, 10]] * 4, (0.15, 0.15), CAMERA_MATRIX.ravel(), []) is None


def _rectangle(centre, width, height, angle_deg):
    angle = np.radians(angle_deg)
    width_axis = np.array([np.cos(angle), np.sin(angle)])
    down_axis = np.array([-width_axis[1], width_axis[0]])
    return np.array([centre - width_axis * width / 2 - down_axis * height / 2,
                     centre + width_axis * width / 2 - down_axis * height / 2,
                     centre + width_axis * width / 2 + down_axis * height / 2,
                     centre - width_axis * width / 2 + down_axis * height / 2])


@pytest.mark.parametrize('angle_deg', [0, 10, 45, 80, 89, 91, 100, 135, 170, 180, 200, 269, 271, 300, 350])
@pytest.mark.parametrize('roll', [0, 1, 2, 3])
def test_barcode_box_order_is_long_side_width_pointing_image_right(angle_deg, roll):
    expected = _rectangle(np.array([320.0, 240.0]), 200.0, 60.0, angle_deg)
    # 영상 오른쪽(같으면 아래)을 향하게 뒤집은 것이 기대값
    if expected[1, 0] - expected[0, 0] < -1e-6 or (abs(expected[1, 0] - expected[0, 0]) <= 1e-6
                                                      and expected[1, 1] < expected[0, 1]):
        expected = expected[[2, 3, 0, 1]]
    shuffled = np.roll(expected, roll, axis=0)[::-1 if roll % 2 else 1]
    assert np.allclose(order_barcode_box(shuffled), expected)


def test_barcode_box_order_handles_opencv_points():
    # OpenCV 4.6 이 실제로 낸 점 (합성 영상, 막대가 영상에서 30° 기울어짐): BL, TL, TR, BR 순이었다
    opencv_points = np.array([[250.8, 328.4], [205.9, 250.2], [461.4, 103.5], [506.3, 181.7]])
    ordered = order_barcode_box(opencv_points)
    assert np.allclose(ordered, opencv_points[[1, 2, 3, 0]])

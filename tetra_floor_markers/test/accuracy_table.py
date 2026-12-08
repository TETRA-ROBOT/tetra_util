"""합성 영상 정밀도 표 (README '정밀도 (합성 영상)' 의 숫자를 이것으로 냈다).

실행: python3 test/accuracy_table.py  (pytest 가 모으지 않게 이름이 test_ 로 시작하지 않는다)
가상 640×480, fx=fy=600 카메라, 흐림 σ 0.6 px + 잡음 σ 2 로 만든 영상이라 실제 로봇 측정값이 아니다.
"""

import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from synthetic_scene import (  # noqa: E402
    CAMERA_MATRIX, apriltag_texture, ean13_code, ean13_texture, floor_view_pose, qr_texture, render_view,
    rotation_error_deg, rotation_z, yaw_error_deg)
from tetra_floor_markers.marker_detection import MarkerDetector  # noqa: E402
from tetra_floor_markers.pose_estimation import estimate_pose  # noqa: E402

DISTANCES_M = (0.5, 1.0, 1.5, 2.0)
TILTS_DEG = (0, 20, 45)
MARKER_YAWS_DEG = (0, 30, 75, 120, 200, 300)
EAN_CODE = ean13_code('590123412345')
CASES = (
    ('APRILTAG', 'AprilTag 36h11 0.15 m', apriltag_texture(7), (0.15, 0.15), '7'),
    ('QR', 'QR v1(21 모듈) 0.15 m', qr_texture('FLOOR-A01'), (0.15, 0.15), 'FLOOR-A01'),
    ('BARCODE', 'EAN-13 0.20×0.08 m', ean13_texture(EAN_CODE), (0.20, 0.08), EAN_CODE),
    ('BARCODE', 'EAN-13 0.30×0.12 m', ean13_texture(EAN_CODE), (0.30, 0.12), EAN_CODE),
)


def measure(detector, kind, texture, size, code, distance, tilt):
    """한 칸(거리·기울기)에서 표식 yaw 여러 개로 잰 (검출 수, 위치 오차 mm, yaw 오차 °, 전체 각도 오차 °)."""
    translation_errors, yaw_errors, rotation_errors = [], [], []
    for seed, marker_yaw in enumerate(MARKER_YAWS_DEG):
        rotation, translation = floor_view_pose(distance, tilt, marker_yaw)
        image = render_view(texture, size, rotation, translation, seed=seed)
        matches = [found for found in detector.detect(image, [kind]) if found.code == code and found.corners_exact]
        if not matches:
            continue
        pose = estimate_pose(matches[0].corners, size, CAMERA_MATRIX.ravel(), [])
        if pose is None:
            continue
        if kind == 'BARCODE':  # 180° 모호: 가까운 쪽과 비교
            rotation = min((rotation, rotation @ rotation_z(np.pi)),
                           key=lambda candidate: rotation_error_deg(candidate, pose.rotation))
        translation_errors.append(1000.0 * np.linalg.norm(np.subtract(pose.translation, translation)))
        yaw_errors.append(yaw_error_deg(rotation, pose.rotation))
        rotation_errors.append(rotation_error_deg(rotation, pose.rotation))
    return len(translation_errors), translation_errors, yaw_errors, rotation_errors


def main():
    detector = MarkerDetector()
    print('| 표식 | 거리 m | 기울기 ° | 검출 | 위치 오차 mm 중앙/최대 | yaw 오차 ° 중앙/최대 | 전체 각도 오차 ° 중앙/최대 |')
    print('|---|---|---|---|---|---|---|')
    for kind, label, texture, size, code in CASES:
        for distance in DISTANCES_M:
            for tilt in TILTS_DEG:
                found, translation_errors, yaw_errors, rotation_errors = measure(
                    detector, kind, texture, size, code, distance, tilt)
                if not found:
                    print(f'| {label} | {distance} | {tilt} | 0/{len(MARKER_YAWS_DEG)} | - | - | - |')
                    continue
                print(f'| {label} | {distance} | {tilt} | {found}/{len(MARKER_YAWS_DEG)} '
                      f'| {np.median(translation_errors):.1f} / {np.max(translation_errors):.1f} '
                      f'| {np.median(yaw_errors):.2f} / {np.max(yaw_errors):.2f} '
                      f'| {np.median(rotation_errors):.2f} / {np.max(rotation_errors):.2f} |')
    image = render_view(CASES[0][2], CASES[0][3], *floor_view_pose(1.0, 20, 30))
    started = time.perf_counter()
    repeats = 20
    for _ in range(repeats):
        detector.detect(image, ['QR', 'BARCODE', 'APRILTAG'])
    print(f'\n세 종류 모두 찾기 640×480 한 프레임: {(time.perf_counter() - started) / repeats * 1000:.1f} ms')


if __name__ == '__main__':
    main()

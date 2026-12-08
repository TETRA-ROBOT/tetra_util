"""시험용 합성 영상: 표식 그림을 가상 핀홀 카메라(640×480, fx=fy=600)로 알려진 자세에서 찍은 것처럼 만든다.

실제 카메라의 흐림·노출·렌즈 왜곡·롤링 셔터는 흉내 내지 않는다 (가우시안 흐림과 잡음만 조금 넣음).
"""

from typing import NamedTuple, Tuple

import cv2
import numpy as np

IMAGE_WIDTH, IMAGE_HEIGHT = 640, 480
CAMERA_MATRIX = np.array([[600.0, 0.0, 319.5], [0.0, 600.0, 239.5], [0.0, 0.0, 1.0]])
FLOOR_GRAY = 150


class MarkerTexture(NamedTuple):
    image: np.ndarray            # 흰 여백을 포함한 그림 (흑백)
    marker_box: Tuple[int, int, int, int]   # 표식 영역 칸 범위 x0, y0, x1, y1 (x1·y1 제외)


def _with_quiet_zone(marker_image: np.ndarray, pixels_per_cell: int, quiet_px: int) -> MarkerTexture:
    enlarged = cv2.resize(marker_image, None, fx=pixels_per_cell, fy=pixels_per_cell, interpolation=cv2.INTER_NEAREST)
    height, width = enlarged.shape
    canvas = np.full((height + 2 * quiet_px, width + 2 * quiet_px), 255, np.uint8)
    canvas[quiet_px:quiet_px + height, quiet_px:quiet_px + width] = enlarged
    return MarkerTexture(canvas, (quiet_px, quiet_px, quiet_px + width, quiet_px + height))


def qr_texture(text: str, pixels_per_module: int = 12) -> MarkerTexture:
    """QRCodeEncoder 는 둘레에 흰 2 모듈을 붙여 내므로 떼고, 권장 여백 4 모듈을 다시 붙인다."""
    encoded = cv2.QRCodeEncoder.create().encode(text)
    symbol = encoded[2:-2, 2:-2]
    return _with_quiet_zone(symbol, pixels_per_module, 4 * pixels_per_module)


def apriltag_texture(tag_id: int, pixels_per_cell: int = 16) -> MarkerTexture:
    """drawMarker 는 검은 테두리 포함 8×8 칸을 그린다. 바깥 흰 테두리 1 칸 + 여유를 붙인다."""
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    tag_image = cv2.aruco.drawMarker(dictionary, tag_id, 8)
    return _with_quiet_zone(tag_image, pixels_per_cell, 2 * pixels_per_cell)


_EAN_L = ['0001101', '0011001', '0010011', '0111101', '0100011',
          '0110001', '0101111', '0111011', '0110111', '0001011']
_EAN_R = [''.join('1' if bit == '0' else '0' for bit in pattern) for pattern in _EAN_L]
_EAN_G = [pattern[::-1] for pattern in _EAN_R]
_EAN_PARITY = ['LLLLLL', 'LLGLGG', 'LLGGLG', 'LLGGGL', 'LGLLGG', 'LGGLLG', 'LGGGLL', 'LGLGLG', 'LGLGGL', 'LGGLGL']


def ean13_code(first_twelve_digits: str) -> str:
    """검사 숫자를 붙인 13 자리."""
    weighted_sum = sum(int(digit) * (3 if index % 2 else 1) for index, digit in enumerate(first_twelve_digits))
    return first_twelve_digits + str((10 - weighted_sum % 10) % 10)


def ean13_modules(code: str) -> str:
    """EAN-13 의 95 모듈 (1 = 검은 막대)."""
    parity = _EAN_PARITY[int(code[0])]
    left = ''.join((_EAN_L if parity[index] == 'L' else _EAN_G)[int(code[1 + index])] for index in range(6))
    right = ''.join(_EAN_R[int(digit)] for digit in code[7:])
    return '101' + left + '01010' + right + '101'


def ean13_texture(code: str, pixels_per_module: int = 6, bar_height_modules: int = 38) -> MarkerTexture:
    """막대만 그린다 (가드 막대 연장·숫자 글자 없음). 표식 크기 = 첫 막대~끝 막대 × 막대 높이."""
    row = np.array([0 if bit == '1' else 255 for bit in ean13_modules(code)], np.uint8)
    bars = np.tile(row, (bar_height_modules, 1))
    return _with_quiet_zone(bars, pixels_per_module, 11 * pixels_per_module)


def rotation_x(angle: float) -> np.ndarray:
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


def rotation_z(angle: float) -> np.ndarray:
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def floor_view_pose(distance_m: float, tilt_deg: float, marker_yaw_deg: float,
                    offset_m: Tuple[float, float] = (0.03, -0.02)) -> Tuple[np.ndarray, np.ndarray]:
    """카메라 → 표식 자세 (p_cam = R p_marker + t).

    바닥 표식을 위에서 내려다보는 카메라: tilt 0 이면 광축이 표식 면에 수직, tilt 만큼 비스듬히 본다.
    marker_yaw 는 표식이 바닥에서 돈 각도, offset 은 영상 가운데에서 비킨 양.
    """
    facing_camera = np.diag([1.0, -1.0, -1.0])  # 표식 +z(위) 가 카메라 쪽, 인쇄물 위쪽이 영상 위쪽
    rotation = rotation_x(np.radians(tilt_deg)) @ facing_camera @ rotation_z(np.radians(marker_yaw_deg))
    translation = np.array([offset_m[0], offset_m[1], distance_m])
    return rotation, translation


def render_view(texture: MarkerTexture, size_m: Tuple[float, float], rotation: np.ndarray,
                translation: np.ndarray, blur_sigma: float = 0.6, noise_sigma: float = 2.0,
                seed: int = 0) -> np.ndarray:
    """표식 그림을 바닥 평면에 붙여 그 자세에서 본 영상을 만든다. 3 배로 그려 줄여서 계단을 없앤다."""
    width_m, height_m = size_m
    x0, y0, x1, y1 = texture.marker_box
    metres_per_px_x, metres_per_px_y = width_m / (x1 - x0), height_m / (y1 - y0)
    # 그림 칸 좌표(칸 가운데 = 정수) → 표식 평면 (X, Y)
    texture_to_marker = np.array([
        [metres_per_px_x, 0.0, -(x0 - 0.5) * metres_per_px_x - width_m / 2.0],
        [0.0, -metres_per_px_y, (y0 - 0.5) * metres_per_px_y + height_m / 2.0],
        [0.0, 0.0, 1.0]])
    supersample = 3
    upscale = np.array([[supersample, 0.0, (supersample - 1) / 2.0], [0.0, supersample, (supersample - 1) / 2.0],
                        [0.0, 0.0, 1.0]])
    plane_to_image = upscale @ CAMERA_MATRIX @ np.column_stack([rotation[:, 0], rotation[:, 1], translation])
    homography = plane_to_image @ texture_to_marker
    large = cv2.warpPerspective(texture.image, homography, (IMAGE_WIDTH * supersample, IMAGE_HEIGHT * supersample),
                                flags=cv2.INTER_LINEAR, borderValue=FLOOR_GRAY)
    image = cv2.resize(large, (IMAGE_WIDTH, IMAGE_HEIGHT), interpolation=cv2.INTER_AREA).astype(np.float64)
    if blur_sigma > 0:
        image = cv2.GaussianBlur(image, (0, 0), blur_sigma)
    image += np.random.default_rng(seed).normal(0.0, noise_sigma, image.shape)
    return np.clip(image, 0, 255).astype(np.uint8)


def rotation_error_deg(rotation_true: np.ndarray, quaternion_xyzw: Tuple[float, float, float, float]) -> float:
    """참 회전과 추정 쿼터니언 사이의 전체 각도 차."""
    cosine = (np.trace(rotation_true.T @ quaternion_to_matrix(quaternion_xyzw)) - 1.0) / 2.0
    return float(np.degrees(np.arccos(np.clip(cosine, -1.0, 1.0))))


def quaternion_to_matrix(quaternion_xyzw: Tuple[float, float, float, float]) -> np.ndarray:
    x, y, z, w = quaternion_xyzw
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def yaw_error_deg(rotation_true: np.ndarray, quaternion_xyzw: Tuple[float, float, float, float]) -> float:
    """표식 면 안에서 돈 각도 차 (바닥 표식으로 로봇 방향을 고칠 때 쓰는 값). 추정 x 축을 참 표식 면에 내려 잰다."""
    estimated_x_in_true = rotation_true.T @ quaternion_to_matrix(quaternion_xyzw)[:, 0]
    return float(abs(np.degrees(np.arctan2(estimated_x_in_true[1], estimated_x_in_true[0]))))

"""합성 바닥 영상: 실기 M(2026-12-15) 앞 RealSense 와 같은 높이·자세·내부값으로 바닥 선을 그린다."""

import math
from typing import Callable, Tuple

import numpy as np

from tetra_line_follow.floor_geometry import CameraPose, Intrinsics, pixels_to_floor

CAMERA = Intrinsics(fx=609.4, fy=609.7, cx=330.4, cy=238.6, width=640, height=480)
# base_footprint ← camera1_color_optical_frame (tf2_echo, 바닥 위 10 cm, 앞을 수평으로 봄)
def _rotation(x: float, y: float, z: float, w: float) -> np.ndarray:
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


POSE = CameraPose(rotation=_rotation(-0.498, 0.504, -0.496, 0.502), translation=np.array([0.175, 0.015, 0.100]))
# 실기 바닥(붉은 에폭시)과 비슷한 색 (BGR)
FLOOR_BGR = (90, 104, 129)


def render(lines, floor_bgr=FLOOR_BGR, camera: Intrinsics = CAMERA, pose: CameraPose = POSE,
           noise: float = 4.0, seed: int = 0, x_range: Tuple[float, float] = (0.0, 50.0)) -> np.ndarray:
    """
    @param lines - [(y_of_x 함수, 폭 m, BGR, (x 시작, x 끝) 또는 None)]
    """
    v, u = np.mgrid[0:camera.height, 0:camera.width]
    points, valid = pixels_to_floor(camera, pose, u.ravel().astype(float), v.ravel().astype(float))
    image = np.zeros((camera.height * camera.width, 3), np.float64)
    image[:] = (150, 150, 150)  # 벽
    image[valid] = floor_bgr
    for y_of_x, width, color, extent in lines:
        x, y = points[:, 0], points[:, 1]
        slope = (y_of_x(x + 1e-3) - y_of_x(x - 1e-3)) / 2e-3
        distance = np.abs(y - y_of_x(x)) * np.cos(np.arctan(slope))
        inside = valid & (distance <= width / 2.0)
        if extent is not None:
            inside &= (x >= extent[0]) & (x <= extent[1])
        image[inside] = color
    rng = np.random.default_rng(seed)
    image += rng.normal(0.0, noise, image.shape)
    return np.clip(image, 0, 255).astype(np.uint8).reshape(camera.height, camera.width, 3)


def straight(offset: float, heading_deg: float = 0.0) -> Callable[[np.ndarray], np.ndarray]:
    slope = math.tan(math.radians(heading_deg))
    return lambda x: offset + slope * x


YELLOW = (30, 200, 230)
BLUE = (180, 120, 40)
BLACK = (25, 25, 25)

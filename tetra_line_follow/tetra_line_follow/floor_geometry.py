"""영상 화소 ↔ 바닥(base_footprint z=0) 점 (ROS 없음, test/test_floor_geometry.py).

카메라 광학 프레임: +x 영상 오른쪽, +y 아래, +z 앞. base 프레임: +x 앞, +y 왼쪽, +z 위, 바닥이 z=0.
선의 폭은 바닥에서 재야 뜻이 있다 (같은 5 cm 테이프가 가까우면 수십 화소, 2 m 앞이면 몇 화소다).
"""

from dataclasses import dataclass
from typing import Optional, Tuple

import cv2
import numpy as np


@dataclass(frozen=True)
class Intrinsics:
    fx: float
    fy: float
    cx: float
    cy: float
    width: int
    height: int
    # plumb_bob 계수. RealSense 컬러는 0 이라 보통 비어 있다
    distortion: Tuple[float, ...] = ()

    def scaled(self, factor: float) -> 'Intrinsics':
        """영상을 factor 배로 줄여 처리할 때의 값 (화소 중심 기준)"""
        return Intrinsics(self.fx * factor, self.fy * factor, (self.cx + 0.5) * factor - 0.5,
                          (self.cy + 0.5) * factor - 0.5, int(round(self.width * factor)),
                          int(round(self.height * factor)), self.distortion)

    def matrix(self) -> np.ndarray:
        return np.array([[self.fx, 0.0, self.cx], [0.0, self.fy, self.cy], [0.0, 0.0, 1.0]])


@dataclass(frozen=True)
class CameraPose:
    """base ← camera_optical 변환 (rotation 3×3, translation 3)"""
    rotation: np.ndarray
    translation: np.ndarray


def normalized_rays(camera: Intrinsics, u: np.ndarray, v: np.ndarray) -> np.ndarray:
    """화소 (u, v) → 광학 프레임 방향 (N×3, z=1)"""
    u = np.asarray(u, dtype=np.float64).ravel()
    v = np.asarray(v, dtype=np.float64).ravel()
    if any(abs(c) > 1e-9 for c in camera.distortion):
        points = np.stack([u, v], axis=1).reshape(-1, 1, 2)
        undistorted = cv2.undistortPoints(points, camera.matrix(), np.array(camera.distortion)).reshape(-1, 2)
        x, y = undistorted[:, 0], undistorted[:, 1]
    else:
        x, y = (u - camera.cx) / camera.fx, (v - camera.cy) / camera.fy
    return np.stack([x, y, np.ones_like(x)], axis=1)


def pixels_to_floor(camera: Intrinsics, pose: CameraPose, u: np.ndarray, v: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """
    @returns (N×2 바닥 점 base x, y), (N bool 바닥에 닿는 광선인지: 아래를 보고 카메라 앞쪽)
    """
    rays = normalized_rays(camera, u, v) @ pose.rotation.T
    height = float(pose.translation[2])
    down = rays[:, 2] < -1e-6
    scale = np.where(down, -height / np.where(down, rays[:, 2], -1.0), 0.0)
    points = pose.translation[:2][None, :] + rays[:, :2] * scale[:, None]
    return points, down & (scale > 0)


def floor_to_pixels(camera: Intrinsics, pose: CameraPose, points: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """바닥 점 (N×2, base) → 화소 (N×2), 카메라 앞인지 (N bool). 화면 겹쳐 그리기용 (왜곡은 무시)"""
    points = np.asarray(points, dtype=np.float64).reshape(-1, 2)
    world = np.column_stack([points, np.zeros(len(points))])
    in_camera = (world - pose.translation[None, :]) @ pose.rotation
    ahead = in_camera[:, 2] > 1e-3
    depth = np.where(ahead, in_camera[:, 2], 1.0)
    u = camera.fx * in_camera[:, 0] / depth + camera.cx
    v = camera.fy * in_camera[:, 1] / depth + camera.cy
    return np.stack([u, v], axis=1), ahead


def floor_row_limit(camera: Intrinsics, pose: CameraPose, max_range: float) -> Optional[int]:
    """
    영상 가운데 열에서 바닥이 max_range 안인 가장 위 행. 그보다 위(멀리·지평선 위)는 선을 찾지 않는다:
    멀리 있는 바닥은 한 행이 수십 cm 라 폭을 잴 수 없고, 지평선 위 물건(선반·박스)을 선으로 잘못 본다.
    @returns 바닥이 하나도 안 보이면 None
    """
    rows = np.arange(camera.height, dtype=np.float64)
    columns = np.full_like(rows, camera.cx)
    points, valid = pixels_to_floor(camera, pose, columns, rows)
    near = valid & (np.hypot(points[:, 0] - pose.translation[0], points[:, 1] - pose.translation[1]) <= max_range)
    if not near.any():
        return None
    return int(rows[near].min())

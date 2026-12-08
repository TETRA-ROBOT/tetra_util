"""표식 네 꼭짓점 → 카메라 광학 프레임 기준 표식 자세 (ROS 없이 테스트한다).

자세는 p_camera = R · p_marker + t 이다 (solvePnP rvec/tvec 그대로).
표식 축: 원점은 가운데, +x 인쇄물 오른쪽, +y 인쇄물 위쪽, +z 인쇄면에서 보는 사람 쪽.
"""

from typing import List, NamedTuple, Optional, Sequence, Tuple

import cv2
import numpy as np

# OpenCV 가 받는 왜곡 계수 개수. 그 밖이면 잘못 들어온 camera_info 로 보고 왜곡을 무시한다
_SUPPORTED_DISTORTION_LENGTHS = (4, 5, 8, 12, 14)


class MarkerPose(NamedTuple):
    translation: Tuple[float, float, float]
    rotation: Tuple[float, float, float, float]  # 쿼터니언 x, y, z, w
    reprojection_px: float


def marker_object_points(width_m: float, height_m: float) -> np.ndarray:
    """인쇄물 왼쪽 위, 오른쪽 위, 오른쪽 아래, 왼쪽 아래 순서의 표식 좌표 (IPPE_SQUARE 가 요구하는 순서와 같다)."""
    half_width, half_height = width_m / 2.0, height_m / 2.0
    return np.array([
        [-half_width, half_height, 0.0],
        [half_width, half_height, 0.0],
        [half_width, -half_height, 0.0],
        [-half_width, -half_height, 0.0],
    ], dtype=np.float64)


def distortion_array(distortion: Optional[Sequence[float]]) -> Optional[np.ndarray]:
    """camera_info D 를 OpenCV 형식으로. 비었거나 모두 0 이거나 길이가 맞지 않으면 None (왜곡 없음)."""
    if distortion is None or len(distortion) not in _SUPPORTED_DISTORTION_LENGTHS:
        return None
    distortion_coefficients = np.asarray(distortion, dtype=np.float64).reshape(-1, 1)
    if not np.any(distortion_coefficients):
        return None
    return distortion_coefficients


def rotation_matrix_to_quaternion(rotation_matrix: np.ndarray) -> Tuple[float, float, float, float]:
    """회전 행렬 → 쿼터니언 (x, y, z, w), w ≥ 0.

    대각합이 작을 때 sqrt 안이 0 에 가까워 생기는 수치 오차를 피하려고 가장 큰 대각 성분 쪽 공식을 고른다.
    """
    m = np.asarray(rotation_matrix, dtype=np.float64)
    trace = m[0, 0] + m[1, 1] + m[2, 2]
    if trace > 0.0:
        scale = np.sqrt(trace + 1.0) * 2.0
        quaternion = [(m[2, 1] - m[1, 2]) / scale, (m[0, 2] - m[2, 0]) / scale,
                      (m[1, 0] - m[0, 1]) / scale, 0.25 * scale]
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        scale = np.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2.0
        quaternion = [0.25 * scale, (m[0, 1] + m[1, 0]) / scale,
                      (m[0, 2] + m[2, 0]) / scale, (m[2, 1] - m[1, 2]) / scale]
    elif m[1, 1] > m[2, 2]:
        scale = np.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2.0
        quaternion = [(m[0, 1] + m[1, 0]) / scale, 0.25 * scale,
                      (m[1, 2] + m[2, 1]) / scale, (m[0, 2] - m[2, 0]) / scale]
    else:
        scale = np.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2.0
        quaternion = [(m[0, 2] + m[2, 0]) / scale, (m[1, 2] + m[2, 1]) / scale,
                      0.25 * scale, (m[1, 0] - m[0, 1]) / scale]
    quaternion_array = np.array(quaternion)
    quaternion_array /= np.linalg.norm(quaternion_array)
    if quaternion_array[3] < 0.0:
        quaternion_array = -quaternion_array
    return tuple(float(component) for component in quaternion_array)


def _reprojection_px(object_points: np.ndarray, image_points: np.ndarray, rotation_vector: np.ndarray,
                     translation_vector: np.ndarray, intrinsic_matrix: np.ndarray,
                     distortion_coefficients: Optional[np.ndarray]) -> float:
    projected_points, _ = cv2.projectPoints(
        object_points, rotation_vector, translation_vector, intrinsic_matrix, distortion_coefficients)
    return float(np.sqrt(np.mean(np.sum((projected_points - image_points) ** 2, axis=2))))


def _best_solution(object_points: np.ndarray, image_points: np.ndarray, intrinsic_matrix: np.ndarray,
                   distortion_coefficients: Optional[np.ndarray],
                   is_square: bool) -> Optional[Tuple[np.ndarray, np.ndarray, float]]:
    """IPPE 두 해 가운데 재투영 오차가 작은 것. 그래도 1 px 넘으면 ITERATIVE 도 풀어 나은 쪽.

    OpenCV 4.6 IPPE 는 정확히 정면(회전 180°)인 잡음 없는 꼭짓점에서 뒤집힌 해(오차 수십 px)만 냈다.
    실제 영상에서는 드물지만 바로 내려다보는 카메라라 정면에 가까울 수 있어 대비한다.
    """
    # 정사각형이면 IPPE_SQUARE 가 가장 정확하고 빠르다. 직사각형(바코드)은 일반 평면용 IPPE 를 쓴다
    methods = [cv2.SOLVEPNP_IPPE_SQUARE if is_square else cv2.SOLVEPNP_IPPE, cv2.SOLVEPNP_ITERATIVE]
    best: Optional[Tuple[np.ndarray, np.ndarray, float]] = None
    for pnp_method in methods:
        try:
            solution_count, rotation_vectors, translation_vectors, _ = cv2.solvePnPGeneric(
                object_points, image_points, intrinsic_matrix, distortion_coefficients, flags=pnp_method)
        except cv2.error:
            continue
        for rotation_vector, translation_vector in zip(rotation_vectors[:solution_count],
                                                       translation_vectors[:solution_count]):
            if not np.all(np.isfinite(translation_vector)) or translation_vector.ravel()[2] <= 0.0:
                continue
            error_px = _reprojection_px(object_points, image_points, rotation_vector, translation_vector,
                                        intrinsic_matrix, distortion_coefficients)
            if best is None or error_px < best[2]:
                best = (rotation_vector, translation_vector, error_px)
        if best is not None and best[2] <= 1.0:
            break
    return best


def estimate_pose(corners: Sequence[Sequence[float]], size_m: Tuple[float, float],
                  camera_matrix: Sequence[float], distortion: Optional[Sequence[float]]) -> Optional[MarkerPose]:
    """네 꼭짓점(인쇄물 TL, TR, BR, BL 픽셀)으로 표식 자세를 구한다.

    @param corners 픽셀 좌표 4 개
    @param size_m (가로, 세로) m
    @param camera_matrix camera_info K (행 우선 9 개)
    @param distortion camera_info D (plumb_bob 등, 비어도 됨)
    @returns 자세, 또는 PnP 가 실패하거나 표식이 카메라 뒤에 있으면 None
    """
    width_m, height_m = size_m
    object_points = marker_object_points(width_m, height_m)
    image_points = np.asarray(corners, dtype=np.float64).reshape(4, 1, 2)
    intrinsic_matrix = np.asarray(camera_matrix, dtype=np.float64).reshape(3, 3)
    is_square = abs(width_m - height_m) <= 1e-9 * max(width_m, height_m)
    solution = _best_solution(object_points, image_points, intrinsic_matrix, distortion_array(distortion), is_square)
    if solution is None:
        return None
    rotation_vector, translation_vector, reprojection_px = solution
    rotation_matrix, _ = cv2.Rodrigues(rotation_vector)
    translation: List[float] = [float(value) for value in translation_vector.ravel()]
    return MarkerPose(tuple(translation), rotation_matrix_to_quaternion(rotation_matrix), reprojection_px)

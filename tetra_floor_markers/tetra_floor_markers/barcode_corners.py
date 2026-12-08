"""1D 바코드 꼭짓점 정리 (ROS 없이 테스트한다).

OpenCV 4.6 cv2.barcode.BarcodeDetector 가 주는 네 점은 인쇄된 막대 영역이 아니라 검출 창의 회전 사각형(minAreaRect)이다.
합성 영상으로 재 보니 (1) 점 순서가 기울기에 따라 바뀌고 (2) 가로는 여백까지 들어가 막대보다 20 % 쯤 길고
(3) 세로는 막대 높이보다 짧았다. 그대로 PnP 에 넣으면 거리가 수십 % 틀리므로,
상자 둘레를 펴서 실제 첫 막대~마지막 막대, 막대 위·아래 끝을 직선으로 맞춰 네 꼭짓점을 다시 구한다.

바코드는 거꾸로 읽어도 같은 글자가 나와 어느 쪽이 인쇄물 '위'인지 알 수 없다.
그래서 긴 변을 가로로 두고, 가로 축이 영상 오른쪽(같으면 아래)을 향하는 쪽을 임의로 '오른쪽'으로 정한다 (yaw 180° 모호).
"""

from typing import List, Optional, Tuple

import cv2
import numpy as np

Line = Tuple[float, float]  # dependent = slope · independent + intercept


def order_barcode_box(box_points: np.ndarray) -> np.ndarray:
    """검출 상자 네 점을 TL, TR, BR, BL (긴 변 = 가로, 가로 축은 영상 오른쪽 쪽) 순서로 바꾼다.

    @param box_points (4, 2) 픽셀, 순서 무관
    @returns (4, 2) float64
    """
    points = np.asarray(box_points, dtype=np.float64).reshape(4, 2)
    centre = points.mean(axis=0)
    # 상자 변 가운데 가장 긴 변 방향을 가로로 둔다
    edge_vectors = [points[(index + 1) % 4] - points[index] for index in range(4)]
    longest_edge = max(edge_vectors, key=lambda edge: float(np.hypot(edge[0], edge[1])))
    width_axis = longest_edge / np.linalg.norm(longest_edge)
    if width_axis[0] < -1e-9 or (abs(width_axis[0]) <= 1e-9 and width_axis[1] < 0.0):
        width_axis = -width_axis
    down_axis = np.array([-width_axis[1], width_axis[0]])  # 영상 좌표(y 아래)에서 가로 축을 시계 방향 90°
    along = (points - centre) @ width_axis
    across = (points - centre) @ down_axis
    ordered = np.empty((4, 2))
    # 회전 사각형이라 각 사분면에 꼭 한 점씩 있다. 혹시 겹치면 각도 순으로 고른다
    corner_angles = np.arctan2(across, along)
    target_angles = (-3 * np.pi / 4, -np.pi / 4, np.pi / 4, 3 * np.pi / 4)  # TL, TR, BR, BL
    remaining = list(range(4))
    for slot, target_angle in enumerate(target_angles):
        closest = min(remaining, key=lambda index: abs(np.angle(np.exp(1j * (corner_angles[index] - target_angle)))))
        ordered[slot] = points[closest]
        remaining.remove(closest)
    return ordered


def _robust_line(independent: np.ndarray, dependent: np.ndarray) -> Optional[Line]:
    """Theil-Sen 으로 시작해 벗어난 점(EAN 가드 막대처럼 길게 내려온 막대)을 빼고 최소제곱으로 다시 맞춘다."""
    if len(independent) < 3:
        return None
    step = max(1, len(independent) // 80)  # 점 쌍 수를 줄여 계산량을 묶는다
    sample_x, sample_y = independent[::step], dependent[::step]
    delta_x = sample_x[None, :] - sample_x[:, None]
    delta_y = sample_y[None, :] - sample_y[:, None]
    valid_pairs = np.triu(np.abs(delta_x) > 1e-9, 1)
    if not np.any(valid_pairs):
        return None
    slope = float(np.median(delta_y[valid_pairs] / delta_x[valid_pairs]))
    intercept = float(np.median(dependent - slope * independent))
    residuals = np.abs(dependent - (slope * independent + intercept))
    inliers = residuals <= max(1.0, 3.0 * float(np.median(residuals)))
    if np.count_nonzero(inliers) >= 3:
        slope, intercept = (float(value) for value in np.polyfit(independent[inliers], dependent[inliers], 1))
    return slope, intercept


def _walk_to_edge(dark_row: np.ndarray, start: int, step: int, gap_limit: int) -> int:
    """start 에서 한쪽으로 가며 마지막 어두운 칸을 찾는다. gap_limit 칸 넘게 밝으면 여백으로 보고 멈춘다."""
    last_dark, index, light_run = start, start, 0
    while 0 <= index < len(dark_row):
        if dark_row[index]:
            last_dark, light_run = index, 0
        else:
            light_run += 1
            if light_run > gap_limit:
                break
        index += step
    return last_dark


def _row_extent(dark_row: np.ndarray, centre_column: int, gap_limit: int) -> Optional[Tuple[int, int]]:
    """한 줄에서 가운데 가까운 막대부터 양쪽 여백 전까지의 (첫 막대, 끝 막대) 칸."""
    dark_columns = np.flatnonzero(dark_row)
    if dark_columns.size == 0:
        return None
    nearest_dark = int(dark_columns[np.argmin(np.abs(dark_columns - centre_column))])
    if abs(nearest_dark - centre_column) > gap_limit:
        return None
    return (_walk_to_edge(dark_row, nearest_dark, -1, gap_limit),
            _walk_to_edge(dark_row, nearest_dark, 1, gap_limit))


def _mean_run_length(dark_row: np.ndarray) -> float:
    """가운데 줄 가운데 절반의 칸 길이(막대·틈) 평균.

    흐린 영상을 이진화하면 얇은 조각이 생겨 '가장 좁은 칸'은 모듈보다 작게 나온다. 평균은 덜 흔들리고
    EAN·Code128 모두 1.6~1.8 모듈쯤이다.
    """
    quarter = len(dark_row) // 4
    central_row = dark_row[quarter:len(dark_row) - quarter]
    change_positions = np.flatnonzero(np.diff(central_row.astype(np.int8))) + 1
    run_lengths = np.diff(change_positions)
    if run_lengths.size < 10:
        return 0.0
    return float(np.mean(run_lengths))


def _run_around(dark_row: np.ndarray, column: int) -> Optional[Tuple[int, int]]:
    """column 또는 바로 옆 칸이 어두우면 그 어두운 칸 묶음의 (처음, 끝)."""
    for candidate in (column, column - 1, column + 1):
        if 0 <= candidate < len(dark_row) and dark_row[candidate]:
            first, last = candidate, candidate
            while first > 0 and dark_row[first - 1]:
                first -= 1
            while last < len(dark_row) - 1 and dark_row[last + 1]:
                last += 1
            return first, last
    return None


def _trace_bar_end(dark: np.ndarray, start_row: int, start_column: int, row_step: int) -> Tuple[float, float]:
    """막대 하나를 위(또는 아래)로 따라가 끝 (열, 경계 줄)을 찾는다.

    원근 때문에 패치 안에서도 막대가 비스듬해 한 열만 보면 막대를 벗어난다. 줄마다 막대 가운데로 옮겨 따라간다.
    """
    row, column = start_row, start_column
    while 0 <= row + row_step < dark.shape[0]:
        run = _run_around(dark[row + row_step], column)
        if run is None:
            break
        row += row_step
        column = (run[0] + run[1]) // 2
    return float(column), row + 0.5 * row_step  # 칸 가운데가 정수 좌표라 경계는 ±0.5


def _vertical_extents(dark: np.ndarray, centre_row: int, left: int, right: int) -> Tuple[np.ndarray, ...]:
    """가운데 줄의 막대마다 위 끝 점들과 아래 끝 점들 (열, 줄)."""
    top_points: List[Tuple[float, float]] = []
    bottom_points: List[Tuple[float, float]] = []
    column = left
    while column <= right:
        run = _run_around(dark[centre_row], column)
        if run is None or run[0] > column + 1:
            column += 1
            continue
        bar_centre = (run[0] + run[1]) // 2
        top_points.append(_trace_bar_end(dark, centre_row, bar_centre, -1))
        bottom_points.append(_trace_bar_end(dark, centre_row, bar_centre, 1))
        column = run[1] + 2
    return np.array(top_points).reshape(-1, 2), np.array(bottom_points).reshape(-1, 2)


def _intersect(horizontal: Line, vertical: Line) -> np.ndarray:
    """y = a·x + b 와 x = c·y + d 의 교점."""
    slope_h, intercept_h = horizontal
    slope_v, intercept_v = vertical
    denominator = 1.0 - slope_v * slope_h
    x = (slope_v * intercept_h + intercept_v) / denominator
    return np.array([x, slope_h * x + intercept_h])


def _rectify(gray_image: np.ndarray, ordered_box: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """상자를 가로 축이 패치 x 가 되게 펴서 잘라낸다. 막대가 상자 밖으로 나가 있어도 담기게 넓힌다.

    @returns (어두운 칸 bool 패치, 패치 좌표 → 영상 좌표 2×3 행렬)
    """
    centre = ordered_box.mean(axis=0)
    width_vector = (ordered_box[1] - ordered_box[0] + ordered_box[2] - ordered_box[3]) / 2.0
    height_vector = (ordered_box[3] - ordered_box[0] + ordered_box[2] - ordered_box[1]) / 2.0
    box_width, box_height = float(np.linalg.norm(width_vector)), float(np.linalg.norm(height_vector))
    width_axis = width_vector / box_width
    down_axis = np.array([-width_axis[1], width_axis[0]])
    # 작은 바코드는 두 배로 키워 칸 경계를 더 곱게 잡는다
    scale = 2.0 if box_width < 400.0 else 1.0
    patch_width = int(box_width * 1.3 * scale)
    # 검출 상자 세로가 막대 높이의 절반쯤일 때도 있고 상자가 막대보다 몇 도 기울기도 해서 넉넉히 잡는다
    patch_height = int(max(box_height * 3.0, box_width * 0.8) * scale)
    patch_to_image = np.column_stack([
        width_axis / scale, down_axis / scale,
        centre - (patch_width / 2.0 * width_axis + patch_height / 2.0 * down_axis) / scale])
    patch = cv2.warpAffine(gray_image, patch_to_image, (patch_width, patch_height),
                           flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP, borderMode=cv2.BORDER_REPLICATE)
    _, binary = cv2.threshold(patch, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    return binary == 0, patch_to_image


def refine_barcode_corners(gray_image: np.ndarray, ordered_box: np.ndarray) -> Optional[np.ndarray]:
    """검출 상자 둘레에서 실제 막대 영역의 네 꼭짓점(TL, TR, BR, BL)을 구한다.

    @param gray_image 8 bit 흑백 영상
    @param ordered_box order_barcode_box 로 정리한 상자
    @returns (4, 2) 픽셀, 막대 모양을 못 찾으면 None (그때는 PnP 를 하지 않는다)
    """
    dark, patch_to_image = _rectify(gray_image, ordered_box)
    patch_height, patch_width = dark.shape
    centre_row, centre_column = patch_height // 2, patch_width // 2
    mean_run_px = _mean_run_length(dark[centre_row])
    if mean_run_px <= 0.0:
        return None
    # 막대 사이 틈은 4 모듈까지, 여백은 7 모듈(EAN 오른쪽) 이상이라 그 사이(평균 칸 3.3 개 ≈ 5.5~6 모듈)에서 끊는다
    gap_limit = max(2, int(round(3.3 * mean_run_px)))
    centre_extent = _row_extent(dark[centre_row], centre_column, gap_limit)
    if centre_extent is None or centre_extent[1] - centre_extent[0] < 10 * mean_run_px:
        return None
    top_points, bottom_points = _vertical_extents(dark, centre_row, *centre_extent)
    # 막대가 패치 끝에 닿았으면 진짜 끝을 모르므로 틀린 자세를 내느니 포기한다
    if len(top_points) < 3 or np.median(top_points[:, 1]) < 1.0 or np.median(bottom_points[:, 1]) > patch_height - 2.0:
        return None
    top_line = _robust_line(top_points[:, 0], top_points[:, 1])
    bottom_line = _robust_line(bottom_points[:, 0], bottom_points[:, 1])
    if top_line is None or bottom_line is None:
        return None
    rows, lefts, rights = _horizontal_extents(dark, top_line, bottom_line, centre_column, gap_limit)
    left_line, right_line = _robust_line(rows, lefts), _robust_line(rows, rights)
    if left_line is None or right_line is None:
        return None
    patch_corners = np.array([_intersect(top_line, left_line), _intersect(top_line, right_line),
                              _intersect(bottom_line, right_line), _intersect(bottom_line, left_line)])
    image_corners = patch_corners @ patch_to_image[:, :2].T + patch_to_image[:, 2]
    return image_corners if np.all(np.isfinite(image_corners)) else None


def _horizontal_extents(dark: np.ndarray, top_line: Line, bottom_line: Line,
                        centre_column: int, gap_limit: int) -> Tuple[np.ndarray, ...]:
    """막대 높이 안쪽 10~90 % 줄마다 첫 막대 왼쪽 경계와 끝 막대 오른쪽 경계 (줄, 왼쪽, 오른쪽)."""
    top_at_centre = top_line[0] * centre_column + top_line[1]
    bottom_at_centre = bottom_line[0] * centre_column + bottom_line[1]
    bar_height = bottom_at_centre - top_at_centre
    rows: List[float] = []
    lefts: List[float] = []
    rights: List[float] = []
    first_row = max(0, int(top_at_centre + 0.1 * bar_height))
    last_row = min(dark.shape[0] - 1, int(bottom_at_centre - 0.1 * bar_height))
    for row in range(first_row, last_row + 1):
        extent = _row_extent(dark[row], centre_column, gap_limit)
        if extent is None:
            continue
        rows.append(row)
        lefts.append(extent[0] - 0.5)
        rights.append(extent[1] + 0.5)
    return np.array(rows, dtype=np.float64), np.array(lefts), np.array(rights)

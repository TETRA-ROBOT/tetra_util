"""색 마스크에서 선 하나 고르기 (ROS 없음, test/test_pipeline.py).

덩어리(연결 요소)마다 영상 행별 가로 구간(run)의 양 끝을 바닥으로 옮겨
- 가운데 점들로 중심선 y = f(x) (base 프레임, 1·2차)를 맞추고
- 구간을 중심선에 수직으로 잰 폭의 중앙값이 고른 폭과 맞는지 본다.
행 단위로 재는 까닭: 앞으로 뻗은 선은 행마다 선을 가로로 한 번 자르므로 폭을 바로 잴 수 있고,
덩어리 전체의 PCA 폭은 굽은 선에서 굽은 만큼 커진다.
"""

import math
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

import cv2
import numpy as np

from tetra_line_follow.floor_geometry import CameraPose, Intrinsics, pixels_to_floor


@dataclass(frozen=True)
class LineParams:
    width_m: float = 0.05
    # 폭 허용: |잰 폭 - width_m| <= max(width_slack_m, width_tolerance * width_m)
    width_tolerance: float = 0.5
    width_slack_m: float = 0.012
    min_length_m: float = 0.25
    # 선의 가까운 끝이 이보다 멀면 쓰지 않는다: 윤나는 바닥의 조명·LED 반사가 지평선 쪽에서 세로 줄로 보여
    # 앞으로 뻗은 선처럼 잰다 (실기 M 2026-12-15 영상). 따라가는 선은 늘 로봇 바로 앞부터 보인다
    max_near_m: float = 1.0
    # 로봇 앞 방향과 이보다 더 비스듬한 선(가로지르는 선)은 따라가지 않는다
    max_heading_rad: float = math.radians(60.0)
    min_rows: int = 5
    min_pixels: int = 20
    # 한 행에서 덩어리가 구간을 이만큼 못 채우면(갈래·잡음) 그 행은 쓰지 않는다
    min_row_fill: float = 0.5
    sample_step_m: float = 0.05


@dataclass
class Candidate:
    label: int
    pixels: int
    reason: Optional[str] = None
    coeffs: Optional[np.ndarray] = None
    x_near: float = 0.0
    x_far: float = 0.0
    width_m: float = 0.0
    length_m: float = 0.0
    fill: float = 0.0
    rows: int = 0
    end_ahead: bool = False

    def y_at(self, x: float) -> float:
        return float(np.polyval(self.coeffs, x))

    def heading_at(self, x: float) -> float:
        return math.atan(float(np.polyval(np.polyder(self.coeffs), x)))

    def offset(self) -> float:
        """로봇 가운데(x=0)에서 선까지 옆 거리 (왼쪽 +). 가까운 끝의 접선으로 늘려 잰다"""
        return self.y_at(self.x_near) - math.tan(self.heading_at(self.x_near)) * self.x_near

    def samples(self, step: float) -> np.ndarray:
        """중심선 점 (N×3: x, y, yaw), 가까운 끝 → 먼 끝"""
        count = max(2, int(math.ceil((self.x_far - self.x_near) / step)) + 1)
        xs = np.linspace(self.x_near, self.x_far, count)
        ys = np.polyval(self.coeffs, xs)
        yaws = np.arctan(np.polyval(np.polyder(self.coeffs), xs))
        return np.column_stack([xs, ys, yaws])


@dataclass
class LineResult:
    found: bool
    reason: str
    confidence: float = 0.0
    line: Optional[Candidate] = None
    candidates: List[Candidate] = field(default_factory=list)


def clean_mask(mask: np.ndarray, row_limit: int) -> np.ndarray:
    """지평선 쪽(row_limit 위)을 지우고 작은 점·틈을 정리한다"""
    binary = mask.astype(np.uint8)
    binary[:max(0, row_limit), :] = 0
    kernel = np.ones((3, 3), np.uint8)
    binary = cv2.morphologyEx(binary, cv2.MORPH_OPEN, kernel)
    return cv2.morphologyEx(binary, cv2.MORPH_CLOSE, kernel)


def row_runs(ys: np.ndarray, xs: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """화소 목록 → 행마다 (행, 왼쪽 열, 오른쪽 열, 화소 수)"""
    order = np.lexsort((xs, ys))
    ys, xs = ys[order], xs[order]
    rows, first, counts = np.unique(ys, return_index=True, return_counts=True)
    last = first + counts - 1
    return rows, xs[first], xs[last], counts


def _measure(label: int, ys: np.ndarray, xs: np.ndarray, camera: Intrinsics, pose: CameraPose,
             params: LineParams) -> Candidate:
    candidate = Candidate(label=label, pixels=len(xs))
    rows, left, right, counts = row_runs(ys, xs)
    fill = counts / (right - left + 1)
    keep = fill >= params.min_row_fill
    rows, left, right, fill = rows[keep], left[keep], right[keep], fill[keep]
    if len(rows) < params.min_rows:
        candidate.reason = 'too_short'
        return candidate
    left_pts, ok_left = pixels_to_floor(camera, pose, left - 0.5, rows.astype(np.float64))
    right_pts, ok_right = pixels_to_floor(camera, pose, right + 0.5, rows.astype(np.float64))
    ok = ok_left & ok_right
    left_pts, right_pts, fill = left_pts[ok], right_pts[ok], fill[ok]
    if len(left_pts) < params.min_rows:
        candidate.reason = 'too_short'
        return candidate
    edges = np.vstack([left_pts, right_pts])
    direction = _principal_angle(edges)
    if abs(direction) > params.max_heading_rad:
        candidate.reason = 'crosswise'
        return candidate
    centers = (left_pts + right_pts) / 2.0
    _fit(candidate, centers, left_pts, right_pts, params)
    candidate.fill, candidate.rows = float(fill.mean()), int(len(centers))
    return candidate


def _principal_angle(points: np.ndarray) -> float:
    """점들이 퍼진 방향 (base x 기준, -π/2 ~ π/2)"""
    centered = points - points.mean(axis=0)
    _, _, vt = np.linalg.svd(centered, full_matrices=False)
    angle = math.atan2(vt[0, 1], vt[0, 0])
    if angle > math.pi / 2:
        angle -= math.pi
    elif angle < -math.pi / 2:
        angle += math.pi
    return angle


def _fit(candidate: Candidate, centers: np.ndarray, left: np.ndarray, right: np.ndarray, params: LineParams) -> None:
    xs, ys = centers[:, 0], centers[:, 1]
    span = float(xs.max() - xs.min())
    # 짧은 선에 2차를 맞추면 끝이 휜다
    degree = 2 if span > 0.6 and len(xs) >= 8 else 1
    coeffs = np.polyfit(xs, ys, degree)
    slopes = np.polyval(np.polyder(coeffs), xs)
    headings = np.arctan(slopes)
    run = right - left
    widths = np.abs(run[:, 0] * np.sin(headings) - run[:, 1] * np.cos(headings))
    candidate.coeffs = coeffs
    candidate.x_near, candidate.x_far = float(xs.min()), float(xs.max())
    candidate.width_m = float(np.median(widths))
    samples = candidate.samples(params.sample_step_m)
    candidate.length_m = float(np.sum(np.hypot(np.diff(samples[:, 0]), np.diff(samples[:, 1]))))
    allowed = max(params.width_slack_m, params.width_tolerance * params.width_m)
    if abs(candidate.width_m - params.width_m) > allowed:
        candidate.reason = 'width_mismatch'
    elif candidate.length_m < params.min_length_m:
        candidate.reason = 'too_short'
    elif candidate.x_near > params.max_near_m:
        candidate.reason = 'too_far'


def _confidence(candidate: Candidate, params: LineParams) -> float:
    allowed = max(params.width_slack_m, params.width_tolerance * params.width_m)
    width_score = max(0.0, 1.0 - abs(candidate.width_m - params.width_m) / allowed)
    length_score = min(1.0, candidate.length_m / 0.6)
    rows_score = min(1.0, candidate.rows / 15.0)
    return round(0.4 * width_score + 0.3 * length_score + 0.2 * candidate.fill + 0.1 * rows_score, 3)


def _end_ahead(ys: np.ndarray, xs: np.ndarray, row_limit: int, width: int) -> bool:
    """선의 먼 끝이 보이는 바닥 안에서 끝나는지 (위로 바닥 끝까지 이어지거나 옆으로 영상 밖에 나가면 아님)"""
    top = int(ys.min())
    if top <= row_limit + 3:
        return False
    top_columns = xs[ys <= top + 2]
    return not (top_columns.min() <= 1 or top_columns.max() >= width - 2)


def _choose(accepted: List[Candidate], previous_offset: Optional[float]) -> Candidate:
    # 따라가는 중에는 지난번 선과 가까운 것, 처음에는 로봇 가운데에 가까운 것. 길수록 조금 더 낫다
    reference = previous_offset if previous_offset is not None else 0.0
    return min(accepted, key=lambda c: abs(c.offset() - reference) - 0.1 * min(c.length_m, 2.0))


def extract_line(mask: np.ndarray, camera: Intrinsics, pose: CameraPose, params: LineParams, row_limit: int,
                 previous_offset: Optional[float] = None) -> LineResult:
    """
    @param mask - 색이 맞는 화소 (camera 와 같은 크기)
    @param row_limit - 이 행보다 위는 보지 않는다 (floor_row_limit)
    @param previous_offset - 지난번 고른 선의 offset (따라가는 중 선 바꿔 타기 방지)
    """
    binary = clean_mask(mask, row_limit)
    count, labels, stats, _ = cv2.connectedComponentsWithStats(binary, connectivity=8)
    candidates: List[Candidate] = []
    for label in range(1, count):
        if stats[label, cv2.CC_STAT_AREA] < params.min_pixels:
            continue
        ys, xs = np.nonzero(labels == label)
        candidate = _measure(label, ys, xs, camera, pose, params)
        if candidate.reason is None:
            candidate.end_ahead = _end_ahead(ys, xs, row_limit, camera.width)
        candidates.append(candidate)
    if not candidates:
        return LineResult(False, 'no_color')
    accepted = [c for c in candidates if c.reason is None]
    if not accepted:
        largest = max(candidates, key=lambda c: c.pixels)
        return LineResult(False, largest.reason or 'no_line', candidates=candidates)
    line = _choose(accepted, previous_offset)
    return LineResult(True, 'ok', _confidence(line, params), line, candidates)

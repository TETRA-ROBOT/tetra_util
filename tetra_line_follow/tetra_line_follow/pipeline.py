"""영상 한 장 → 선 (ROS 없음, test/test_pipeline.py). 노드(line_node.py)는 ROS 입출력만 한다."""

from dataclasses import dataclass, replace
from typing import Optional, Tuple

import cv2
import numpy as np

from tetra_line_follow.color_spec import DEFAULT_TOLERANCE, color_mask, rule_for
from tetra_line_follow.floor_geometry import CameraPose, Intrinsics, floor_row_limit
from tetra_line_follow.line_extract import LineParams, LineResult, extract_line


@dataclass(frozen=True)
class DetectionSettings:
    color: str = 'yellow'
    width_m: float = 0.05
    tolerance: float = DEFAULT_TOLERANCE
    max_range_m: float = 2.5
    # 처리 영상 가로 화소 (640 을 320 으로 줄이면 CPU 가 1/4, 2 m 앞 5 cm 테이프도 7 화소 남는다)
    process_width: int = 320


@dataclass
class FrameOutput:
    result: LineResult
    # 처리 크기 영상·마스크 (디버그 겹쳐 그리기용)
    image: np.ndarray
    mask: np.ndarray
    camera: Intrinsics
    row_limit: Optional[int]


def _downscale(bgr: np.ndarray, camera: Intrinsics, process_width: int) -> Tuple[np.ndarray, Intrinsics]:
    height, width = bgr.shape[:2]
    if width <= process_width:
        return bgr, camera
    factor = process_width / float(width)
    small = cv2.resize(bgr, (process_width, int(round(height * factor))), interpolation=cv2.INTER_AREA)
    return small, camera.scaled(factor)


def detect(bgr: np.ndarray, camera: Intrinsics, pose: CameraPose, settings: DetectionSettings,
           previous_offset: Optional[float] = None) -> FrameOutput:
    """
    @param camera - camera_info 값 (영상 원래 크기)
    @param pose - base_footprint ← 카메라 광학 프레임
    """
    image, scaled = _downscale(bgr, camera, settings.process_width)
    rule = rule_for(settings.color)
    if rule is None:
        empty = np.zeros(image.shape[:2], bool)
        return FrameOutput(LineResult(False, 'bad_color'), image, empty, scaled, None)
    mask = color_mask(image, rule, settings.tolerance)
    row_limit = floor_row_limit(scaled, pose, settings.max_range_m)
    if row_limit is None:
        return FrameOutput(LineResult(False, 'no_floor_view'), image, mask, scaled, None)
    params = replace(LineParams(), width_m=settings.width_m)
    result = extract_line(mask, scaled, pose, params, row_limit, previous_offset)
    return FrameOutput(result, image, mask, scaled, row_limit)

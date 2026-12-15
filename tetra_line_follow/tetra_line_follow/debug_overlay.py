"""화면용 겹쳐 그린 영상 (ROS 없음). 관제 선 따라가기 창이 web_video_server 로 본다.
색이 맞은 화소는 자홍, 고른 선의 중심선은 초록, 찾는 범위(max_range_m)의 위 경계는 노란 줄.
"""

from typing import Optional

import cv2
import numpy as np

from tetra_line_follow.floor_geometry import CameraPose, floor_to_pixels
from tetra_line_follow.pipeline import FrameOutput

MASK_COLOR = (255, 0, 255)
LINE_COLOR = (0, 230, 0)
LIMIT_COLOR = (0, 220, 255)


def draw_overlay(frame: FrameOutput, pose: Optional[CameraPose]) -> np.ndarray:
    image = frame.image.copy()
    tinted = image.copy()
    tinted[frame.mask.astype(bool)] = MASK_COLOR
    image = cv2.addWeighted(image, 0.55, tinted, 0.45, 0)
    if frame.row_limit is not None:
        cv2.line(image, (0, frame.row_limit), (image.shape[1] - 1, frame.row_limit), LIMIT_COLOR, 1)
    result = frame.result
    if result.found and result.line is not None and pose is not None:
        samples = result.line.samples(0.05)
        pixels, ahead = floor_to_pixels(frame.camera, pose, samples[:, :2])
        points = np.round(pixels[ahead]).astype(np.int32).reshape(-1, 1, 2)
        if len(points) >= 2:
            cv2.polylines(image, [points], False, LINE_COLOR, 2)
    text = f'{result.reason} {result.confidence:.2f}' if result.found else result.reason
    cv2.putText(image, text, (6, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 3)
    cv2.putText(image, text, (6, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
    return image

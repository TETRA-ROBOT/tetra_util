"""선 색 고르기 (ROS 없음, test/test_pipeline.py).

색은 이름(black·white·yellow·red·blue·green) 또는 '#rrggbb'. HSV(OpenCV: H 0~179, S·V 0~255)로 가른다:
RGB 거리보다 조명 밝기 변화(그늘·반사)에 덜 흔들리기 때문이다. 검정·흰색처럼 채도가 낮은 색은 색상(H)이 뜻이 없어 밝기·채도로만 본다.
허용 범위(tolerance 0~1, 기본 0.5)를 올리면 색상 폭은 넓히고 채도·밝기 하한은 낮춘다.
"""

from dataclasses import dataclass
from typing import Optional, Tuple

import cv2
import numpy as np

PRESET_NAMES = ('black', 'white', 'yellow', 'red', 'blue', 'green')
DEFAULT_TOLERANCE = 0.5


@dataclass(frozen=True)
class ChromaticRule:
    """색이 있는 선: 색상 창 + 채도·밝기 하한 (tolerance 0.5 기준값)"""
    hue: float
    hue_half: float
    s_min: float
    v_min: float


@dataclass(frozen=True)
class AchromaticRule:
    """검정·흰색·회색: 밝기 구간 + 채도 상한 (tolerance 0.5 기준값)"""
    v_low: float
    v_high: float
    s_max: float


ColorRule = ChromaticRule | AchromaticRule

# 실기 M(2026-12-15) 바닥: 붉은 에폭시(H 10~13, S 40~90)라 빨강은 채도 하한을 높게 둔다.
# 파란 테이프는 H 101~105, S 165 였다. 카메라 화이트밸런스가 차가워 노랑은 녹색 쪽으로 넓게 본다
PRESETS = {
    'black': AchromaticRule(v_low=0, v_high=70, s_max=255),
    'white': AchromaticRule(v_low=180, v_high=255, s_max=50),
    'yellow': ChromaticRule(hue=28, hue_half=10, s_min=80, v_min=80),
    'red': ChromaticRule(hue=0, hue_half=9, s_min=120, v_min=60),
    'blue': ChromaticRule(hue=108, hue_half=14, s_min=80, v_min=40),
    'green': ChromaticRule(hue=65, hue_half=18, s_min=70, v_min=40),
}

# '#rrggbb' 로 준 색의 채도·밝기가 이보다 낮으면 색상을 믿지 않고 밝기로 본다
CUSTOM_ACHROMATIC_S = 50
CUSTOM_ACHROMATIC_V = 50


def parse_hex(text: str) -> Optional[Tuple[int, int, int]]:
    """'#rrggbb' → (r, g, b). 모양이 다르면 None"""
    value = text.strip().lower()
    if len(value) != 7 or not value.startswith('#'):
        return None
    try:
        return int(value[1:3], 16), int(value[3:5], 16), int(value[5:7], 16)
    except ValueError:
        return None


def is_valid_color(text: str) -> bool:
    return text.strip().lower() in PRESETS or parse_hex(text) is not None


def _custom_rule(rgb: Tuple[int, int, int]) -> ColorRule:
    pixel = np.uint8([[[rgb[2], rgb[1], rgb[0]]]])
    hue, sat, val = (float(v) for v in cv2.cvtColor(pixel, cv2.COLOR_BGR2HSV)[0, 0])
    if val < CUSTOM_ACHROMATIC_V:
        return AchromaticRule(v_low=0, v_high=val + 40, s_max=255)
    if sat < CUSTOM_ACHROMATIC_S:
        return AchromaticRule(v_low=max(0.0, val - 45), v_high=min(255.0, val + 45), s_max=60)
    return ChromaticRule(hue=hue, hue_half=12, s_min=max(40.0, 0.6 * sat), v_min=max(30.0, 0.5 * val))


def rule_for(color: str) -> Optional[ColorRule]:
    """이름 또는 '#rrggbb' → 규칙. 모르는 값이면 None"""
    key = color.strip().lower()
    if key in PRESETS:
        return PRESETS[key]
    rgb = parse_hex(key)
    return _custom_rule(rgb) if rgb else None


def _hue_window(hsv: np.ndarray, center: float, half: float) -> np.ndarray:
    # OpenCV 색상은 0~179 에서 돈다 (빨강은 0 과 179 양쪽)
    diff = np.abs(hsv[:, :, 0].astype(np.int16) - int(round(center)))
    diff = np.minimum(diff, 180 - diff)
    return diff <= half


def color_mask(bgr: np.ndarray, rule: ColorRule, tolerance: float = DEFAULT_TOLERANCE) -> np.ndarray:
    """
    @param bgr - 컬러 영상 (H×W×3 uint8)
    @param tolerance - 0(엄격)~1(느슨)
    @returns 선 색으로 보이는 화소 (H×W bool)
    """
    loose = min(1.0, max(0.0, tolerance))
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    sat, val = hsv[:, :, 1], hsv[:, :, 2]
    if isinstance(rule, ChromaticRule):
        relax = 1.5 - loose
        return (_hue_window(hsv, rule.hue, rule.hue_half * (0.5 + loose))
                & (sat >= rule.s_min * relax) & (val >= rule.v_min * relax))
    # 밝기 구간은 양쪽으로 30*(tolerance-0.5) 만큼 넓히고, 채도 상한도 같이 늘린다
    widen = 60.0 * (loose - 0.5)
    v_low = rule.v_low - widen if rule.v_low > 0 else 0
    v_high = rule.v_high + widen if rule.v_high < 255 else 255
    return (val >= v_low) & (val <= v_high) & (sat <= rule.s_max + widen)

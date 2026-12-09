"""카메라 사람 검출: MobileNet-SSD(Caffe, MIT) + 깊이 영상 거리 + 상체 색 히스토그램.

모델은 패키지에 넣지 않았다 (23 MB). scripts/fetch_person_model.sh 로 받는다. 없으면 detector.available 이 False 이고
자동 모드는 라이다만 쓴다. OpenCV 4.6 dnn 으로 돌려 새 pip 의존이 없다.

RealSense 깊이는 컬러에 정렬(align)되어 있지 않다 (H·MH 는 160x120 으로 줄어든 깊이 광학 프레임).
D455 컬러·깊이 광학축은 거의 나란하고 기준선이 수 cm 라, 상자를 정규 좌표(x/z, y/z)로 바꿔 깊이 내부 파라미터로
다시 픽셀로 옮겨도 사람 몸통 가운데를 고르는 데는 충분하다 (1 m 에서 몇 cm 어긋남).
"""

import os
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

import numpy as np

PROTOTXT_NAME = 'deploy.prototxt'
WEIGHTS_NAME = 'mobilenet_iter_73000.caffemodel'
PERSON_CLASS_ID = 15  # VOC 20 종 중 person
INPUT_SIZE = 300
INPUT_SCALE = 0.007843
INPUT_MEAN = 127.5
MIN_DEPTH_M = 0.2
MAX_DEPTH_M = 8.0


@dataclass(frozen=True)
class Intrinsics:
    fx: float
    fy: float
    cx: float
    cy: float
    width: int
    height: int

    @staticmethod
    def from_k(k: Sequence[float], width: int, height: int) -> 'Intrinsics':
        return Intrinsics(float(k[0]), float(k[4]), float(k[2]), float(k[5]), int(width), int(height))

    def normalized(self, u: float, v: float) -> Tuple[float, float]:
        return ((u - self.cx) / self.fx, (v - self.cy) / self.fy)

    def pixel(self, xn: float, yn: float) -> Tuple[float, float]:
        return (self.fx * xn + self.cx, self.fy * yn + self.cy)


@dataclass(frozen=True)
class PersonBox:
    x1: float
    y1: float
    x2: float
    y2: float
    score: float

    def torso(self) -> Tuple[float, float, float, float]:
        """상자 가운데 위쪽(가슴·배). 팔·배경이 덜 섞이고, 가까이서 다리가 잘려도 남는다."""
        width, height = self.x2 - self.x1, self.y2 - self.y1
        return (self.x1 + 0.3 * width, self.y1 + 0.2 * height, self.x2 - 0.3 * width, self.y1 + 0.6 * height)


def find_model_files(model_dir: str, env_dir: Optional[str], home: str, share_dir: Optional[str]) -> Optional[Tuple[str, str]]:
    """모델 파일을 찾는다: 파라미터 → $TETRA_PERSON_MODEL_DIR → ~/.local/share/tetra/person_detector → 패키지 share/models."""
    candidates = [model_dir, env_dir or '', os.path.join(home, '.local', 'share', 'tetra', 'person_detector'),
                  os.path.join(share_dir, 'models') if share_dir else '']
    for directory in candidates:
        if not directory:
            continue
        prototxt, weights = os.path.join(directory, PROTOTXT_NAME), os.path.join(directory, WEIGHTS_NAME)
        if os.path.isfile(prototxt) and os.path.isfile(weights):
            return prototxt, weights
    return None


def parse_detections(raw: np.ndarray, width: int, height: int, min_score: float) -> List[PersonBox]:
    """SSD 출력 (1, 1, N, 7) → 사람 상자 (픽셀). [_, class, score, x1, y1, x2, y2] 는 0~1 비율."""
    boxes: List[PersonBox] = []
    for row in raw.reshape(-1, 7):
        if int(row[1]) != PERSON_CLASS_ID or float(row[2]) < min_score:
            continue
        x1, y1, x2, y2 = (float(np.clip(value, 0.0, 1.0)) for value in row[3:7])
        if x2 - x1 < 0.02 or y2 - y1 < 0.05:
            continue
        boxes.append(PersonBox(x1 * width, y1 * height, x2 * width, y2 * height, float(row[2])))
    return boxes


class PersonDetector:
    """cv2.dnn MobileNet-SSD. 모델이 없거나 못 읽으면 available False + detail(이유)."""

    def __init__(self, files: Optional[Tuple[str, str]], threads: int = 2, min_score: float = 0.5) -> None:
        self.min_score = min_score
        self.net = None
        self.detail: Optional[str] = None
        if files is None:
            self.detail = 'model_not_found'
            return
        try:
            import cv2
            cv2.setNumThreads(threads)
            self.net = cv2.dnn.readNetFromCaffe(files[0], files[1])
        except Exception as load_error:  # noqa: BLE001 - cv2.error 와 파일 오류를 모두 '못 씀'으로 알린다
            self.detail = f'model_load_failed: {load_error}'[:200]

    @property
    def available(self) -> bool:
        return self.net is not None

    def detect(self, bgr_image: np.ndarray) -> List[PersonBox]:
        if self.net is None:
            return []
        import cv2
        height, width = bgr_image.shape[:2]
        blob = cv2.dnn.blobFromImage(cv2.resize(bgr_image, (INPUT_SIZE, INPUT_SIZE)), INPUT_SCALE,
                                     (INPUT_SIZE, INPUT_SIZE), INPUT_MEAN)
        self.net.setInput(blob)
        return parse_detections(self.net.forward(), width, height, self.min_score)


def depth_in_meters(depth_image: np.ndarray) -> np.ndarray:
    """RealSense 16UC1 은 mm, 32FC1 은 m 다."""
    if depth_image.dtype == np.uint16:
        return depth_image.astype(np.float32) / 1000.0
    return depth_image.astype(np.float32)


def box_depth(box: PersonBox, color: Intrinsics, depth_m: np.ndarray, depth: Intrinsics) -> Optional[float]:
    """상체 영역 깊이 중앙값 (m, 광학축 방향). 유효한 깊이가 적으면 None."""
    left, top, right, bottom = box.torso()
    u1, v1 = depth.pixel(*color.normalized(left, top))
    u2, v2 = depth.pixel(*color.normalized(right, bottom))
    rows, cols = depth_m.shape[:2]
    c1, c2 = int(max(0, np.floor(u1))), int(min(cols, np.ceil(u2)))
    r1, r2 = int(max(0, np.floor(v1))), int(min(rows, np.ceil(v2)))
    if c2 <= c1 or r2 <= r1:
        return None
    region = depth_m[r1:r2, c1:c2]
    valid = region[(region > MIN_DEPTH_M) & (region < MAX_DEPTH_M)]
    # 상체 칸의 1/5 도 깊이가 없으면 (유리·검은 옷·너무 가까움) 믿지 않는다
    if valid.size < max(3, region.size // 5):
        return None
    return float(np.median(valid))


def box_center_ray(box: PersonBox, color: Intrinsics) -> Tuple[float, float, float]:
    """상체 가운데로 가는 광학 프레임 광선 (z = 1)."""
    left, top, right, bottom = box.torso()
    xn, yn = color.normalized((left + right) / 2.0, (top + bottom) / 2.0)
    return (xn, yn, 1.0)


def box_edge_rays(box: PersonBox, color: Intrinsics) -> Tuple[Tuple[float, float, float], Tuple[float, float, float]]:
    """상자 왼쪽·오른쪽 끝 광선 (영상 왼쪽 = 로봇 왼쪽). 방위 구간을 base 에서 구하는 데 쓴다."""
    v_mid = (box.y1 + box.y2) / 2.0
    left = color.normalized(box.x1, v_mid)
    right = color.normalized(box.x2, v_mid)
    return (left[0], left[1], 1.0), (right[0], right[1], 1.0)


def torso_histogram(bgr_image: np.ndarray, box: PersonBox) -> Optional[np.ndarray]:
    """상체 HSV 히스토그램 (H 16 x S 8, 합 1). 사람을 다시 알아보는 데만 쓰므로 거칠게 둔다."""
    import cv2
    left, top, right, bottom = (int(round(value)) for value in box.torso())
    patch = bgr_image[max(0, top):max(0, bottom), max(0, left):max(0, right)]
    if patch.size == 0 or patch.shape[0] < 4 or patch.shape[1] < 4:
        return None
    hsv = cv2.cvtColor(patch, cv2.COLOR_BGR2HSV)
    histogram = cv2.calcHist([hsv], [0, 1], None, [16, 8], [0, 180, 0, 256]).astype(np.float64)
    total = histogram.sum()
    return histogram / total if total > 0 else None


def histogram_distance(first: np.ndarray, second: np.ndarray) -> float:
    """Bhattacharyya 거리 0(같음)~1(전혀 다름). 합 1 히스토그램."""
    coefficient = float(np.sum(np.sqrt(first * second)))
    return float(np.sqrt(max(0.0, 1.0 - coefficient)))

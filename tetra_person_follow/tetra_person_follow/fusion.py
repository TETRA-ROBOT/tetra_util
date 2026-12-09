"""라이다 후보·카메라 상자를 모드에 맞게 '검출' 하나로 묶는다 (순수 계산, base 프레임).

- lidar: 라이다 후보 그대로. 짝지은 다리·넓은 덩어리만 잠글 수 있다 (외다리는 책상 다리일 수 있다).
- camera: 깊이로 거리를 구한 사람 상자만.
- fusion: 위치는 라이다(cm 단위), 사람인지는 카메라가 본다. 카메라 시야 안인데 사람 상자가 없는 라이다 후보는
  책상·의자 다리·기둥일 가능성이 커서 잠글 수 없고 신뢰를 낮춘다. 시야 밖은 라이다 규칙 그대로.
"""

import math
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

import numpy as np

from tetra_person_follow.geometry import normalize_angle
from tetra_person_follow.scan_people import PersonCandidate

LIDAR_LOCKABLE_CONFIDENCE = 0.6
UNCONFIRMED_CONFIDENCE = 0.2
CAMERA_ONLY_IN_FUSION_CONFIDENCE = 0.5
# 카메라와 라이다는 찍은 시각이 다르고 상자 끝이 몸 밖으로 조금 나간다. 그만큼 방위를 넉넉히 본다
BEARING_MARGIN = 0.08
# 시야 가장자리는 상자가 잘려 사람을 놓치기 쉽다. 그 띠의 후보는 '시야 밖'처럼 다룬다
FOV_EDGE_MARGIN = 0.05
# 상자 깊이 점과 라이다 후보가 이만큼 안이면 같은 사람
MATCH_DISTANCE = 0.6


@dataclass(frozen=True)
class CameraObservation:
    """사람 상자 하나를 base 프레임으로 옮긴 것. bearing_left > bearing_right (+ 왼쪽)."""
    bearing_left: float
    bearing_right: float
    point: Optional[Tuple[float, float]]
    appearance: Optional[np.ndarray]
    score: float

    def contains(self, bearing: float, margin: float = BEARING_MARGIN) -> bool:
        center = (self.bearing_left + self.bearing_right) / 2.0
        half = abs(normalize_angle(self.bearing_left - self.bearing_right)) / 2.0
        return abs(normalize_angle(bearing - center)) <= half + margin


@dataclass(frozen=True)
class CameraFrame:
    observations: Tuple[CameraObservation, ...]
    fov_left: float
    fov_right: float

    def in_view(self, bearing: float) -> bool:
        center = (self.fov_left + self.fov_right) / 2.0
        half = abs(normalize_angle(self.fov_left - self.fov_right)) / 2.0 - FOV_EDGE_MARGIN
        return abs(normalize_angle(bearing - center)) <= half


@dataclass(frozen=True)
class Detection:
    bx: float
    by: float
    confidence: float
    lockable: bool
    source: str
    appearance: Optional[np.ndarray] = None

    @property
    def distance(self) -> float:
        return math.hypot(self.bx, self.by)

    @property
    def bearing(self) -> float:
        return math.atan2(self.by, self.bx)


def lidar_detections(candidates: Sequence[PersonCandidate]) -> List[Detection]:
    return [Detection(c.x, c.y, c.confidence, c.confidence >= LIDAR_LOCKABLE_CONFIDENCE, 'lidar') for c in candidates]


def camera_detections(frame: CameraFrame) -> List[Detection]:
    return [Detection(o.point[0], o.point[1], o.score, True, 'camera', o.appearance)
            for o in frame.observations if o.point is not None]


def _best_observation(candidate: PersonCandidate, frame: CameraFrame) -> Optional[CameraObservation]:
    """후보 방위를 덮는 상자 중 깊이가 맞는 것, 없으면 방위 가운데가 가장 가까운 것."""
    covering = [o for o in frame.observations if o.contains(candidate.bearing)]
    if not covering:
        return None

    def mismatch(observation: CameraObservation) -> float:
        if observation.point is not None:
            return math.dist(observation.point, (candidate.x, candidate.y))
        center = (observation.bearing_left + observation.bearing_right) / 2.0
        return abs(normalize_angle(candidate.bearing - center))
    best = min(covering, key=mismatch)
    # 같은 방위에 앞뒤로 다른 사람이 서 있으면 깊이가 다르다. 그때 이 상자는 이 후보의 것이 아니다
    if best.point is not None and math.dist(best.point, (candidate.x, candidate.y)) > MATCH_DISTANCE:
        return None
    return best


def fusion_detections(candidates: Sequence[PersonCandidate], frame: Optional[CameraFrame]) -> List[Detection]:
    """frame 이 None(카메라 결과가 오래됨)이면 이번에는 라이다 규칙만 쓴다."""
    if frame is None:
        return lidar_detections(candidates)
    detections: List[Detection] = []
    used: List[CameraObservation] = []
    for candidate in candidates:
        if not frame.in_view(candidate.bearing):
            detections.extend(lidar_detections([candidate]))
            continue
        observation = _best_observation(candidate, frame)
        if observation is None:
            detections.append(Detection(candidate.x, candidate.y, UNCONFIRMED_CONFIDENCE, False, 'lidar'))
            continue
        used.append(observation)
        confidence = max(candidate.confidence, observation.score)
        detections.append(Detection(candidate.x, candidate.y, confidence, True, 'fusion', observation.appearance))
    # 라이다가 못 본 사람(다리가 물건에 가려짐)도 깊이가 있으면 따라가는 데는 쓴다. 잠그지는 않는다
    for observation in frame.observations:
        if observation.point is not None and all(observation is not other for other in used):
            detections.append(Detection(observation.point[0], observation.point[1], CAMERA_ONLY_IN_FUSION_CONFIDENCE,
                                        False, 'camera', observation.appearance))
    return detections

"""라이다 후보·카메라 상자를 모드에 맞게 '검출' 하나로 묶는다 (순수 계산, base 프레임).

- lidar: 라이다 후보 그대로. 짝지은 다리·넓은 덩어리만 잠글 수 있다 (외다리는 책상 다리일 수 있다).
- camera: 사람 상자(자리는 발)와, 상자가 없어도 깊이로 찾은 두 발.
- fusion: 위치는 라이다(cm 단위), 사람인지는 카메라가 본다. 카메라 시야 안인데 사람 상자가 없는 라이다 후보는
  책상·의자 다리·기둥일 가능성이 커서 잠글 수 없고 신뢰를 낮춘다. 시야 밖은 라이다 규칙 그대로.
  가까이서는 카메라가 낮아 무릎 아래만 보이고 상자가 빠진다. 그때는 깊이의 두 발과 라이다의 두 다리가 같은 자리면 사람으로 본다
  (라이다만 쓰는 모드는 다리 모양 하나로 잠그므로, 두 센서가 맞는 이 규칙이 더 엄하다).
카메라가 여럿이면 후보마다 그 방위를 보는 카메라들의 결과만 쓴다.
"""

import math
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

import numpy as np

from tetra_person_follow.geometry import normalize_angle
from tetra_person_follow.scan_people import PersonCandidate, Point

LIDAR_LOCKABLE_CONFIDENCE = 0.6
UNCONFIRMED_CONFIDENCE = 0.2
CAMERA_ONLY_IN_FUSION_CONFIDENCE = 0.5
# 카메라와 라이다는 찍은 시각이 다르고 상자 끝이 몸 밖으로 조금 나간다. 그만큼 방위를 넉넉히 본다
BEARING_MARGIN = 0.08
# 시야 가장자리는 상자가 잘려 사람을 놓치기 쉽다. 그 띠의 후보는 '시야 밖'처럼 다룬다
FOV_EDGE_MARGIN = 0.05
# 상자 깊이 점과 라이다 후보가 이만큼 안이면 같은 사람
MATCH_DISTANCE = 0.6
# 깊이의 발(신발 앞코)과 라이다의 다리(발목)는 같은 사람이면 신발 길이 안에서 어긋난다
FOOT_MATCH_DISTANCE = 0.35
FEET_CONFIDENCE = 0.7
LONE_FOOT_CONFIDENCE = 0.4


@dataclass(frozen=True)
class CameraObservation:
    """사람 상자 하나를 base 프레임으로 옮긴 것. bearing_left > bearing_right (+ 왼쪽)."""
    bearing_left: float
    bearing_right: float
    point: Optional[Tuple[float, float]]
    appearance: Optional[np.ndarray]
    score: float
    feet: Tuple[Point, ...] = ()

    def contains(self, bearing: float, margin: float = BEARING_MARGIN) -> bool:
        center = (self.bearing_left + self.bearing_right) / 2.0
        half = abs(normalize_angle(self.bearing_left - self.bearing_right)) / 2.0
        return abs(normalize_angle(bearing - center)) <= half + margin


@dataclass(frozen=True)
class CameraFrame:
    observations: Tuple[CameraObservation, ...]
    fov_left: float
    fov_right: float
    # 깊이로 찾은 발 (깊이가 없는 카메라는 비어 있다)
    feet: Tuple[PersonCandidate, ...] = ()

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
    feet: Tuple[Point, ...] = ()

    @property
    def distance(self) -> float:
        return math.hypot(self.bx, self.by)

    @property
    def bearing(self) -> float:
        return math.atan2(self.by, self.bx)


def lidar_detections(candidates: Sequence[PersonCandidate]) -> List[Detection]:
    return [Detection(c.x, c.y, c.confidence, c.confidence >= LIDAR_LOCKABLE_CONFIDENCE, 'lidar', feet=c.feet)
            for c in candidates]


def _is_new(point: Point, detections: Sequence[Detection], separation: float = MATCH_DISTANCE) -> bool:
    return all(math.dist(point, (d.bx, d.by)) > separation for d in detections)


def camera_detections(frames: Sequence[CameraFrame]) -> List[Detection]:
    detections: List[Detection] = []
    for observation in (o for frame in frames for o in frame.observations):
        # 두 카메라에 같이 보이는 사람은 하나로 센다
        if observation.point is not None and _is_new(observation.point, detections, FOOT_MATCH_DISTANCE):
            detections.append(Detection(*observation.point, observation.score, True, 'camera',
                                        observation.appearance, observation.feet))
    for foot in (f for frame in frames for f in frame.feet):
        if _is_new((foot.x, foot.y), detections):
            paired = foot.kind == 'pair'
            detections.append(Detection(foot.x, foot.y, FEET_CONFIDENCE if paired else LONE_FOOT_CONFIDENCE,
                                        paired, 'feet', feet=foot.feet))
    return detections


def _best_observation(candidate: PersonCandidate, frames: Sequence[CameraFrame]) -> Optional[CameraObservation]:
    """후보 방위를 덮는 상자 중 자리가 맞는 것, 없으면 방위 가운데가 가장 가까운 것."""
    covering = [o for frame in frames for o in frame.observations if o.contains(candidate.bearing)]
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


def _matching_foot(candidate: PersonCandidate, frames: Sequence[CameraFrame]) -> Optional[PersonCandidate]:
    near = [f for frame in frames for f in frame.feet
            if math.dist((f.x, f.y), (candidate.x, candidate.y)) <= FOOT_MATCH_DISTANCE]
    return min(near, key=lambda f: (f.kind != 'pair', math.dist((f.x, f.y), (candidate.x, candidate.y))), default=None)


def _seen_by_camera(candidate: PersonCandidate, frames: Sequence[CameraFrame]) -> Tuple[Detection, Optional[CameraObservation]]:
    """카메라 시야 안의 라이다 후보 하나를 상자 → 발 순서로 확인한다."""
    observation = _best_observation(candidate, frames)
    foot = _matching_foot(candidate, frames)
    feet = foot.feet if foot is not None and foot.kind == 'pair' else candidate.feet
    if observation is not None:
        confidence = max(candidate.confidence, observation.score)
        return Detection(candidate.x, candidate.y, confidence, True, 'fusion', observation.appearance, feet), observation
    if foot is None:
        return Detection(candidate.x, candidate.y, UNCONFIRMED_CONFIDENCE, False, 'lidar', feet=candidate.feet), None
    both_paired = foot.kind == 'pair' and candidate.confidence >= LIDAR_LOCKABLE_CONFIDENCE
    confidence = FEET_CONFIDENCE if both_paired else LONE_FOOT_CONFIDENCE
    return Detection(candidate.x, candidate.y, confidence, both_paired, 'feet', feet=feet), None


def fusion_detections(candidates: Sequence[PersonCandidate], frames: Sequence[CameraFrame]) -> List[Detection]:
    """frames 가 비면(카메라 결과가 모두 오래됨) 이번에는 라이다 규칙만 쓴다."""
    if not frames:
        return lidar_detections(candidates)
    detections: List[Detection] = []
    used: List[CameraObservation] = []
    for candidate in candidates:
        watching = [frame for frame in frames if frame.in_view(candidate.bearing)]
        if not watching:
            detections.extend(lidar_detections([candidate]))
            continue
        detection, observation = _seen_by_camera(candidate, watching)
        detections.append(detection)
        if observation is not None:
            used.append(observation)
    # 라이다가 못 본 사람(다리가 물건에 가려짐)도 자리를 알면 따라가는 데는 쓴다. 잠그지는 않는다
    for observation in (o for frame in frames for o in frame.observations):
        if observation.point is not None and all(observation is not other for other in used) \
                and _is_new(observation.point, [d for d in detections if d.source != 'lidar'], FOOT_MATCH_DISTANCE):
            detections.append(Detection(*observation.point, CAMERA_ONLY_IN_FUSION_CONFIDENCE, False, 'camera',
                                        observation.appearance, observation.feet))
    for foot in (f for frame in frames for f in frame.feet):
        if _is_new((foot.x, foot.y), detections):
            confidence = CAMERA_ONLY_IN_FUSION_CONFIDENCE if foot.kind == 'pair' else UNCONFIRMED_CONFIDENCE
            detections.append(Detection(foot.x, foot.y, confidence, False, 'feet', feet=foot.feet))
    return detections

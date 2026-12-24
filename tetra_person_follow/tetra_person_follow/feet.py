"""깊이 영상에서 사람 발 찾기 (순수 계산).

TETRA 카메라는 바닥에서 20 cm 남짓이라 1 m 앞 사람은 무릎 아래만 보인다. 그래서 사람 상자(MobileNet-SSD)가 가까이서 자주 빠지고,
상체 깊이로는 따라갈 자리를 잡을 수 없다. 대신 바닥 바로 위(6~30 cm)의 깊이 점만 모아 '발 높이의 스캔'을 만들고,
라이다와 같은 다리 규칙(scan_people)으로 두 발을 찾는다. 깊이가 없는 카메라는 사람 상자 아래 끝(발 끝)을 바닥에 내려 자리를 구한다.
"""

import math
from typing import List, Optional, Sequence, Tuple

import numpy as np

from tetra_person_follow.camera_people import MIN_DEPTH_M, Intrinsics, PersonBox
from tetra_person_follow.geometry import Pose2D, RigidTransform
from tetra_person_follow.scan_people import PersonCandidate, ScanSpec, detect_people_in_scan

# 6 cm 아래는 카메라가 1 도만 기울어도 바닥이 섞인다 (3 m 에서 5 cm)
FOOT_MIN_HEIGHT = 0.06
FOOT_MAX_HEIGHT = 0.30
# 160x120 깊이에서 다리(10 cm)가 3 픽셀 아래로 줄어드는 거리
FOOT_MAX_RANGE = 3.0
# 옆으로 선 신발은 28 cm 안팎이다. 라이다 다리 폭(25 cm)으로는 버려진다
FOOT_MAX_WIDTH = 0.32
MAX_COLUMNS = 320
# 상자 아래 끝은 몇 픽셀 흔들린다. 그 흔들림이 바닥에서 이만큼 넘게 번지면 거리를 믿지 않는다
BOX_BOTTOM_ERROR_PX = 8.0
MAX_FLOOR_ERROR_M = 0.35


def foot_height_scan(depth_m: np.ndarray, depth: Intrinsics, to_base: RigidTransform,
                     floor_z: float) -> Tuple[np.ndarray, ScanSpec, Pose2D]:
    """발 높이에 있는 점을 카메라에서 본 방위별 가장 가까운 거리로 (base 방향, 카메라 자리가 원점)."""
    step = max(1, int(math.ceil(depth_m.shape[1] / MAX_COLUMNS)))
    sampled = depth_m[::step, ::step]
    rows, cols = np.mgrid[0:sampled.shape[0], 0:sampled.shape[1]]
    valid = np.isfinite(sampled) & (sampled > MIN_DEPTH_M) & (sampled < FOOT_MAX_RANGE)
    z = sampled[valid].astype(np.float64)
    x = (cols[valid] * step - depth.cx) / depth.fx * z
    y = (rows[valid] * step - depth.cy) / depth.fy * z
    offsets = np.stack([x, y, z], axis=1) @ to_base.rotation.T
    height = offsets[:, 2] + to_base.translation[2] - floor_z
    offsets = offsets[(height >= FOOT_MIN_HEIGHT) & (height <= FOOT_MAX_HEIGHT)]

    # 깊이 한 열보다 조금 넓은 칸이라야 빈 칸 없이 이어진다
    increment = 1.2 * step / depth.fx
    count = int(math.ceil(2 * math.pi / increment))
    ranges = np.full(count, np.inf)
    if len(offsets):
        index = ((np.arctan2(offsets[:, 1], offsets[:, 0]) + math.pi) / increment).astype(int) % count
        np.minimum.at(ranges, index, np.hypot(offsets[:, 0], offsets[:, 1]))
    spec = ScanSpec(-math.pi + increment / 2, increment, MIN_DEPTH_M, FOOT_MAX_RANGE)
    return ranges, spec, Pose2D(float(to_base.translation[0]), float(to_base.translation[1]), 0.0)


def find_feet(depth_m: np.ndarray, depth: Intrinsics, to_base: RigidTransform, floor_z: float) -> List[PersonCandidate]:
    """@returns 발 모양 후보 (base, 가까운 순). 짝이 맞으면 kind 'pair' 이고 feet 에 두 발 자리가 있다."""
    ranges, spec, camera_in_base = foot_height_scan(depth_m, depth, to_base, floor_z)
    return detect_people_in_scan(ranges, spec, camera_in_base, FOOT_MAX_RANGE, FOOT_MAX_WIDTH)


def floor_point(box: PersonBox, color: Intrinsics, to_base: RigidTransform, floor_z: float) -> Optional[Tuple[float, float]]:
    """상자 아래 끝 가운데(발)를 바닥에 내린 자리 (base). 발이 화면 밖으로 잘렸거나 너무 멀어 부정확하면 None."""
    if box.y2 >= color.height - 4:
        return None
    xn, yn = color.normalized((box.x1 + box.x2) / 2.0, box.y2)
    ray = to_base.direction((xn, yn, 1.0))
    camera_height = float(to_base.translation[2]) - floor_z
    if ray[2] >= -1e-3 or camera_height <= 0.05:
        return None
    scale = camera_height / -float(ray[2])
    ground_range = scale * math.hypot(float(ray[0]), float(ray[1]))
    if ground_range ** 2 / (camera_height * color.fy) * BOX_BOTTOM_ERROR_PX > MAX_FLOOR_ERROR_M:
        return None
    return float(to_base.translation[0] + scale * ray[0]), float(to_base.translation[1] + scale * ray[1])


def feet_in_box(feet: Sequence[PersonCandidate], bearing_left: float, bearing_right: float,
                torso: Optional[Tuple[float, float]], max_distance: float) -> Optional[PersonCandidate]:
    """상자 방위 안의 발 중 상체 깊이와 맞는 가장 가까운 것 (두 발이 다 보이는 쪽을 먼저)."""
    inside = [foot for foot in feet if bearing_right <= foot.bearing <= bearing_left
              and (torso is None or math.dist(torso, (foot.x, foot.y)) <= max_distance)]
    return min(inside, key=lambda foot: (foot.kind != 'pair', foot.distance), default=None)

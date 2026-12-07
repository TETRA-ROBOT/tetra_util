"""ArUco·AR 태그 검출을 AprilTag 축으로 바꾸는 순수 계산 (ROS 없이 테스트: test/test_convert.py).

tetra_docking 플러그인의 태그 단계(staging·확인·탐색·yaw 고정)와 navigation_*.yaml 의 external_detection_rotation_* 는
apriltag_ros 태그 프레임 규약을 전제로 한다. 합성 영상(카메라 광학 프레임 x 오른쪽, y 아래, z 앞)으로 잰 축 (2026-12-07):

    apriltag_ros     정면일 때 x = 영상 왼쪽, y = 영상 아래, z = 카메라 쪽   (카메라 프레임을 y 축으로 180도)
    aruco_ros        정면일 때 x = 영상 오른쪽, y = 영상 위, z = 카메라 쪽  (카메라 프레임을 x 축으로 180도)
    ar_track_alvar   aruco_ros 와 같다

그래서 ArUco·AR 태그 자세에 자기 z 축 둘레 180도를 곱하면 AprilTag 와 같은 축이 된다.
"""

from dataclasses import dataclass
from typing import Iterable, List, Tuple

Quaternion = Tuple[float, float, float, float]  # x, y, z, w

# 마커 종류: (기본 프레임 접두어, 기본 출력 토픽). tetra_docking marker_sources.cpp 기본값과 같다
SOURCES = {
    'aruco': ('aruco:', '/dock_markers/aruco/detections'),
    'ar_track_alvar': ('alvar:', '/dock_markers/ar_track_alvar/detections'),
}


def to_apriltag_orientation(q: Quaternion) -> Quaternion:
    """q * Rz(180도). aruco_ros·ar_track_alvar 마커 자세를 apriltag_ros 축으로."""
    x, y, z, w = q
    return (y, -x, w, -z)


@dataclass
class RelayedMarker:
    marker_id: int
    parent_frame: str
    child_frame: str
    position: Tuple[float, float, float]
    orientation: Quaternion


def relay_markers(
    markers: Iterable[Tuple[int, str, Tuple[float, float, float], Quaternion]],
    default_frame: str,
    prefix: str,
) -> List[RelayedMarker]:
    """검출 목록을 TF 로 낼 값으로 바꾼다.

    markers: (번호, 마커 header 프레임(비면 메시지 프레임), 위치, 자세)
    default_frame: 메시지 header 프레임 (카메라 광학 프레임)
    prefix: 프레임 접두어 ("aruco:" → "aruco:5")
    프레임을 모르는 검출과 같은 번호가 두 번 나온 검출(뒤의 것)은 버린다.
    """
    relayed: List[RelayedMarker] = []
    seen = set()
    for marker_id, frame, position, orientation in markers:
        parent = frame or default_frame
        if not parent or marker_id in seen:
            continue
        seen.add(marker_id)
        relayed.append(RelayedMarker(
            marker_id=int(marker_id),
            parent_frame=parent,
            child_frame=f'{prefix}{int(marker_id)}',
            position=position,
            orientation=to_apriltag_orientation(orientation),
        ))
    return relayed

"""검출 결과 → /floor_markers/detections JSON 본문 (ROS 없이 테스트한다).

관제 API 가 이 모양에 기대므로 키 이름을 바꾸면 안 된다 (README '출력').
"""

from typing import Dict, List, NamedTuple, Optional, Sequence, Tuple, Union

from tetra_floor_markers.marker_detection import RawDetection
from tetra_floor_markers.marker_specs import KIND_BARCODE, MarkerSpecs, size_for
from tetra_floor_markers.pose_estimation import estimate_pose

JsonValue = Union[None, bool, int, float, str, List['JsonValue'], Dict[str, 'JsonValue']]


class CameraModel(NamedTuple):
    frame_id: str
    camera_matrix: Sequence[float]   # K 9 개
    distortion: Sequence[float]      # D (비어도 됨)


class SizeDefaults(NamedTuple):
    default_size: float
    default_barcode_height_ratio: float


def is_calibrated(camera_model: Optional[CameraModel]) -> bool:
    """camera_info 를 받았고 fx, fy 가 양수일 때만 보정된 것으로 본다 (보정 안 된 드라이버는 K 를 0 으로 낸다)."""
    if camera_model is None or len(camera_model.camera_matrix) != 9:
        return False
    # rclpy 의 CameraInfo.k 는 numpy 배열이라 비교 결과가 numpy.bool_ 이 되어 json.dumps 가 실패했다 (실행 확인)
    return bool(camera_model.camera_matrix[0] > 0.0 and camera_model.camera_matrix[4] > 0.0)


def _pose_json(raw_detection: RawDetection, size_m: Tuple[float, float],
               camera_model: Optional[CameraModel]) -> Tuple[JsonValue, JsonValue]:
    """(pose, reprojection_px). 보정 안 됐거나 꼭짓점을 믿을 수 없거나 PnP 가 실패하면 둘 다 null."""
    if not raw_detection.corners_exact or not is_calibrated(camera_model):
        return None, None
    marker_pose = estimate_pose(raw_detection.corners, size_m, camera_model.camera_matrix, camera_model.distortion)
    if marker_pose is None:
        return None, None
    tx, ty, tz = marker_pose.translation
    qx, qy, qz, qw = marker_pose.rotation
    pose = {'translation': {'x': tx, 'y': ty, 'z': tz},
            'rotation': {'x': qx, 'y': qy, 'z': qz, 'w': qw}}
    return pose, marker_pose.reprojection_px


def detection_json(raw_detection: RawDetection, marker_specs: MarkerSpecs, size_defaults: SizeDefaults,
                   camera_model: Optional[CameraModel]) -> Dict[str, JsonValue]:
    """검출 하나를 JSON 객체로."""
    size_m = size_for(raw_detection.kind, raw_detection.code, marker_specs,
                      size_defaults.default_size, size_defaults.default_barcode_height_ratio)
    pose, reprojection_px = _pose_json(raw_detection, size_m, camera_model)
    return {
        'kind': raw_detection.kind,
        'code': raw_detection.code,
        'corners': [[float(u), float(v)] for u, v in raw_detection.corners],
        'size': [float(size_m[0]), float(size_m[1])],
        'pose': pose,
        'reprojection_px': reprojection_px,
        # 1D 바코드는 거꾸로 읽어도 같은 글자라 인쇄물 위·아래를 알 수 없다 (yaw 180° 모호)
        'yaw_ambiguous': raw_detection.kind == KIND_BARCODE,
    }


def build_report(image_frame_id: str, stamp: Tuple[int, int], latency_ms: float, image_size: Tuple[int, int],
                 camera_model: Optional[CameraModel], raw_detections: Sequence[RawDetection],
                 marker_specs: MarkerSpecs, size_defaults: SizeDefaults) -> Dict[str, JsonValue]:
    """프레임 하나의 보고. 검출이 없어도 낸다 (API 가 살아 있음·보정 상태를 이것으로 안다).

    @param image_frame_id camera_info 가 없거나 frame_id 가 비었을 때 쓸 영상 frame_id
    @param stamp 영상 header stamp (sec, nanosec)
    @param latency_ms 노드 시각 - 영상 시각 (음수는 0)
    """
    frame_id = camera_model.frame_id if camera_model is not None and camera_model.frame_id else image_frame_id
    return {
        'frame_id': frame_id,
        'stamp': {'sec': int(stamp[0]), 'nanosec': int(stamp[1])},
        'latency_ms': max(0.0, float(latency_ms)),
        'image_size': [int(image_size[0]), int(image_size[1])],
        'calibrated': is_calibrated(camera_model),
        'detections': [detection_json(raw_detection, marker_specs, size_defaults, camera_model)
                       for raw_detection in raw_detections],
    }

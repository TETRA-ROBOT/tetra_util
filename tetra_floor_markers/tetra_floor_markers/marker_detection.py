"""영상에서 QR·1D 바코드·AprilTag(36h11) 찾기 (ROS 없이 테스트한다).

꼭짓점은 모두 인쇄물 기준 왼쪽 위, 오른쪽 위, 오른쪽 아래, 왼쪽 아래 순서로 맞춘다.
OpenCV 4.6 합성 영상으로 확인한 순서:
- QR detectAndDecodeMulti: 영상을 90° 씩 돌려도 첫 점이 늘 인쇄물 왼쪽 위(파인더 패턴 셋 중 직각 꼭짓점)라 그대로 쓴다.
- aruco detectMarkers(AprilTag 36h11): 마찬가지로 drawMarker 로 그린 그림의 왼쪽 위부터 시계 방향이라 그대로 쓴다.
- barcode: 순서가 기울기마다 바뀌고 상자가 막대와 크기가 달라 barcode_corners 에서 다시 구한다.
"""

from typing import List, NamedTuple, Optional, Sequence, Tuple

import cv2
import numpy as np

from tetra_floor_markers.barcode_corners import order_barcode_box, refine_barcode_corners
from tetra_floor_markers.marker_specs import KIND_APRILTAG, KIND_BARCODE, KIND_QR


class RawDetection(NamedTuple):
    kind: str
    code: str
    corners: np.ndarray       # (4, 2) 픽셀, TL, TR, BR, BL
    corners_exact: bool       # False 면 꼭짓점이 표식 외곽이 아니라 PnP 에 쓰면 안 된다 (바코드 정리 실패)


def refine_qr_corners(gray_image: np.ndarray, qr_corners: np.ndarray) -> np.ndarray:
    """QR 의 왼쪽 위·오른쪽 위·왼쪽 아래 꼭짓점을 부화소로 다듬는다.

    4.6 QR 검출기 꼭짓점은 합성 영상에서 0.5~1.8 px 어긋나 PnP 각도가 몇 도씩 틀렸다.
    세 꼭짓점은 파인더 패턴 바깥 모서리(검정·흰 여백 경계)라 cornerSubPix 로 0.1~0.3 px 까지 줄었다.
    오른쪽 아래는 실제 모서리가 아니라(데이터 칸) 다듬지 않는다.
    창은 1 모듈 안쪽이어야 파인더 안쪽 고리에 끌리지 않아 한 변의 1/45 로 둔다 (v1 21 모듈 ~ v4 33 모듈에서 확인).
    """
    corners = np.asarray(qr_corners, dtype=np.float32).reshape(4, 2).copy()
    side_px = float(np.mean([np.linalg.norm(corners[index] - corners[(index + 1) % 4]) for index in range(4)]))
    half_window = int(np.clip(round(side_px / 45.0), 2, 8))
    finder_corners = corners[[0, 1, 3]].reshape(-1, 1, 2).copy()
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_COUNT, 30, 0.01)
    try:
        cv2.cornerSubPix(gray_image, finder_corners, (half_window, half_window), (-1, -1), criteria)
    except cv2.error:
        return corners.astype(np.float64)
    refined = finder_corners.reshape(-1, 2)
    # 창 밖으로 멀리 간 점은 다른 모서리에 끌린 것이라 원래 값을 둔다
    moved = np.linalg.norm(refined - corners[[0, 1, 3]], axis=1) <= half_window
    corners[[0, 1, 3]] = np.where(moved[:, None], refined, corners[[0, 1, 3]])
    return corners.astype(np.float64)


class MarkerDetector:
    """검출기 객체는 만들 때 비용이 있어 한 번 만들어 프레임마다 다시 쓴다.

    OpenCV 빌드에 barcode·aruco 모듈이 없으면 그 종류만 꺼지고 unavailable_kinds 에 남는다.
    """

    def __init__(self) -> None:
        self.qr_detector = cv2.QRCodeDetector()
        self.barcode_detector = cv2.barcode.BarcodeDetector() if hasattr(cv2, 'barcode') else None
        self.apriltag_dictionary = None
        self.aruco_parameters = None
        self.aruco_detector = None
        if hasattr(cv2, 'aruco'):
            self.apriltag_dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
            if hasattr(cv2.aruco, 'ArucoDetector'):  # 4.7 이상 새 API
                self.aruco_parameters = cv2.aruco.DetectorParameters()
                self.aruco_parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
                self.aruco_detector = cv2.aruco.ArucoDetector(self.apriltag_dictionary, self.aruco_parameters)
            else:  # 로봇의 4.6 은 옛 함수 API 뿐이다
                self.aruco_parameters = cv2.aruco.DetectorParameters_create()
                self.aruco_parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.unavailable_kinds = []
        if self.barcode_detector is None:
            self.unavailable_kinds.append(KIND_BARCODE)
        if self.apriltag_dictionary is None:
            self.unavailable_kinds.append(KIND_APRILTAG)

    def detect(self, gray_image: np.ndarray, kinds: Sequence[str]) -> List[RawDetection]:
        """찾을 종류만 돌린다. 같은 글자가 한 프레임에 두 번 보이면 둘 다 낸다.

        @param gray_image 8 bit 흑백 영상
        @param kinds marker_specs.ALL_KINDS 의 부분집합
        @returns 검출 목록 (글자를 못 읽은 QR·바코드는 뺀다)
        """
        detections: List[RawDetection] = []
        if KIND_QR in kinds:
            detections.extend(self._detect_qr(gray_image))
        if KIND_BARCODE in kinds and self.barcode_detector is not None:
            detections.extend(self._detect_barcodes(gray_image))
        if KIND_APRILTAG in kinds and self.apriltag_dictionary is not None:
            detections.extend(self._detect_apriltags(gray_image))
        return detections

    def _detect_qr(self, gray_image: np.ndarray) -> List[RawDetection]:
        """여러 개를 먼저 찾고, 하나도 없으면 한 개짜리 검출기로 다시 본다.

        4.6 의 detectAndDecodeMulti 는 합성 영상에서 1 m 넘거나 30° 넘게 비스듬하면 자주 놓쳤고
        같은 영상을 detectAndDecode 는 읽었다. 꼭짓점 순서는 둘 다 인쇄물 TL, TR, BR, BL 이었다.
        """
        decoded_codes: List[Tuple[str, np.ndarray]] = []
        try:
            found, decoded_texts, corner_sets, _ = self.qr_detector.detectAndDecodeMulti(gray_image)
            if found and corner_sets is not None:
                decoded_codes = list(zip(decoded_texts, corner_sets))
            if not any(text for text, _ in decoded_codes):
                single_text, single_corners, _ = self.qr_detector.detectAndDecode(gray_image)
                decoded_codes = [(single_text, single_corners)] if single_corners is not None else []
        except cv2.error:
            return []
        return [RawDetection(KIND_QR, text, refine_qr_corners(gray_image, np.asarray(corners).reshape(4, 2)), True)
                for text, corners in decoded_codes if text]

    def _detect_barcodes(self, gray_image: np.ndarray) -> List[RawDetection]:
        try:
            found, decoded_texts, _, box_sets = self.barcode_detector.detectAndDecode(gray_image)
        except cv2.error:
            return []
        if not found or box_sets is None:
            return []
        detections: List[RawDetection] = []
        for text, box_points in zip(decoded_texts, box_sets):
            if not text:
                continue
            ordered_box = order_barcode_box(box_points)
            refined_corners: Optional[np.ndarray] = refine_barcode_corners(gray_image, ordered_box)
            if refined_corners is None:
                detections.append(RawDetection(KIND_BARCODE, text, ordered_box, False))
            else:
                detections.append(RawDetection(KIND_BARCODE, text, refined_corners, True))
        return detections

    def _detect_apriltags(self, gray_image: np.ndarray) -> List[RawDetection]:
        if self.aruco_detector is not None:
            corner_sets, marker_ids, _ = self.aruco_detector.detectMarkers(gray_image)
        else:
            corner_sets, marker_ids, _ = cv2.aruco.detectMarkers(
                gray_image, self.apriltag_dictionary, parameters=self.aruco_parameters)
        if marker_ids is None:
            return []
        return [RawDetection(KIND_APRILTAG, str(int(marker_id)), np.asarray(corners, dtype=np.float64).reshape(4, 2), True)
                for corners, marker_id in zip(corner_sets, marker_ids.ravel())]


_default_detector: Optional[MarkerDetector] = None


def detect_markers(gray_image: np.ndarray, kinds: Sequence[str]) -> List[RawDetection]:
    """모듈 하나에 검출기 하나를 두고 쓰는 간단한 입구 (테스트·도구용)."""
    global _default_detector
    if _default_detector is None:
        _default_detector = MarkerDetector()
    return _default_detector.detect(gray_image, kinds)

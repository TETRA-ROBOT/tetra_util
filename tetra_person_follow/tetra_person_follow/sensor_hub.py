"""입력이 살아 있는지 모으기 (순수 계산). 노드는 메시지를 받을 때 mark 만 부르고, 1 초마다 health()·report() 로 묻는다.

카메라가 여럿이면 모드 판단에는 '가장 많이 갖춰진 한 대'를 쓴다: 한 대의 컬러와 다른 한 대의 깊이를 섞어 된다고 하지 않게.
"""

import threading
from dataclasses import dataclass
from typing import Dict, List, Sequence

from tetra_person_follow.camera_topics import CameraTopics
from tetra_person_follow.mode_select import MIN_IMAGE_HZ, MIN_SCAN_HZ, RateMeter, SensorHealth
from tetra_person_follow.status_report import CameraReport, SensorReport, StreamState


@dataclass(frozen=True)
class CameraFacts:
    """영상 도착 말고 카메라마다 아는 것 (내부 파라미터·TF·마지막 결과)."""
    color_info: bool
    depth_info: bool
    tf: bool
    people: int = 0
    feet: int = 0


@dataclass(frozen=True)
class StaticFacts:
    detector: bool
    detector_detail: str
    lidar_tf: bool
    cameras: Sequence[CameraFacts]


class SensorHub:
    def __init__(self, scan_topic: str, cameras: Sequence[CameraTopics]) -> None:
        self.scan_topic = scan_topic
        self.cameras = list(cameras)
        self._lock = threading.Lock()
        self._topics: Dict[str, str] = {'scan': scan_topic}
        for index, camera in enumerate(self.cameras):
            self._topics[f'color:{index}'] = camera.color
            self._topics[f'depth:{index}'] = camera.depth
        self._meters = {stream: RateMeter() for stream in self._topics}

    def mark(self, stream: str, now: float) -> None:
        # 스캔과 영상 콜백이 다른 스레드에서 부르므로 deque 를 잠가서 고친다
        with self._lock:
            self._meters[stream].mark(now)

    def _stream(self, stream: str, min_hz: float, now: float, has_info: bool) -> StreamState:
        with self._lock:
            meter = self._meters[stream]
            return StreamState(self._topics[stream], meter.alive(now, min_hz), meter.rate(now), has_info)

    def camera_reports(self, facts: StaticFacts, now: float) -> List[CameraReport]:
        return [CameraReport(self._stream(f'color:{index}', MIN_IMAGE_HZ, now, camera.color_info),
                             self._stream(f'depth:{index}', MIN_IMAGE_HZ, now, camera.depth_info),
                             camera.tf, camera.people, camera.feet)
                for index, camera in enumerate(facts.cameras)]

    @staticmethod
    def _best(cameras: Sequence[CameraReport]) -> CameraReport:
        # max 는 같은 점수면 앞의 것을 준다 (먼저 고른 카메라)
        return max(cameras, key=lambda c: (c.ready, c.color.alive, c.color.has_info, c.tf_ok,
                                           c.depth.alive and c.depth.has_info, c.depth.alive))

    def health(self, facts: StaticFacts, now: float) -> SensorHealth:
        camera = self._best(self.camera_reports(facts, now))
        with self._lock:
            lidar = self._meters['scan'].alive(now, MIN_SCAN_HZ)
        return SensorHealth(
            lidar=lidar, color=camera.color.alive, color_info=bool(camera.color.has_info),
            depth=camera.depth.alive, depth_info=bool(camera.depth.has_info),
            detector=facts.detector, lidar_tf=facts.lidar_tf, camera_tf=camera.tf_ok)

    def report(self, facts: StaticFacts, now: float) -> SensorReport:
        cameras = self.camera_reports(facts, now)
        best = self._best(cameras)
        with self._lock:
            meter = self._meters['scan']
            lidar = StreamState(self.scan_topic, meter.alive(now, MIN_SCAN_HZ), meter.rate(now))
        return SensorReport(
            lidar=lidar, color=best.color, depth=best.depth,
            detector_available=facts.detector, detector_detail=facts.detector_detail or None,
            tf_ok=facts.lidar_tf and (best.tf_ok or not best.color.alive), cameras=tuple(cameras))

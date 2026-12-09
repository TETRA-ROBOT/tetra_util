"""입력이 살아 있는지 모으기 (순수 계산). 노드는 메시지를 받을 때 mark_* 만 부르고, 1 초마다 health()·report() 로 묻는다."""

import threading
from dataclasses import dataclass

from tetra_person_follow.mode_select import MIN_IMAGE_HZ, MIN_SCAN_HZ, RateMeter, SensorHealth
from tetra_person_follow.status_report import SensorReport, StreamState


@dataclass(frozen=True)
class TopicNames:
    scan: str
    color: str
    depth: str


@dataclass(frozen=True)
class StaticFacts:
    """메시지 도착 말고 다른 곳에서 아는 것 (내부 파라미터·모델·TF)."""
    color_info: bool
    depth_info: bool
    detector: bool
    detector_detail: str
    lidar_tf: bool
    camera_tf: bool


class SensorHub:
    def __init__(self, topics: TopicNames) -> None:
        self.topics = topics
        self._lock = threading.Lock()
        self._meters = {'scan': RateMeter(), 'color': RateMeter(), 'depth': RateMeter()}

    def mark(self, stream: str, now: float) -> None:
        # 스캔과 영상 콜백이 다른 스레드에서 부르므로 deque 를 잠가서 고친다
        with self._lock:
            self._meters[stream].mark(now)

    def _alive_rate(self, stream: str, min_hz: float, now: float) -> StreamState:
        with self._lock:
            meter = self._meters[stream]
            return StreamState(getattr(self.topics, stream), meter.alive(now, min_hz), meter.rate(now))

    def health(self, facts: StaticFacts, now: float) -> SensorHealth:
        return SensorHealth(
            lidar=self._alive_rate('scan', MIN_SCAN_HZ, now).alive,
            color=self._alive_rate('color', MIN_IMAGE_HZ, now).alive,
            color_info=facts.color_info,
            depth=self._alive_rate('depth', MIN_IMAGE_HZ, now).alive,
            depth_info=facts.depth_info,
            detector=facts.detector,
            lidar_tf=facts.lidar_tf,
            camera_tf=facts.camera_tf)

    def report(self, facts: StaticFacts, now: float) -> SensorReport:
        lidar = self._alive_rate('scan', MIN_SCAN_HZ, now)
        color = self._alive_rate('color', MIN_IMAGE_HZ, now)
        depth = self._alive_rate('depth', MIN_IMAGE_HZ, now)
        return SensorReport(
            lidar=lidar,
            color=StreamState(color.topic, color.alive, color.rate_hz, facts.color_info),
            depth=StreamState(depth.topic, depth.alive, depth.rate_hz, facts.depth_info),
            detector_available=facts.detector,
            detector_detail=facts.detector_detail or None,
            tf_ok=facts.lidar_tf and (facts.camera_tf or not color.alive))

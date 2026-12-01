"""찾기를 실행기 밖 스레드에서 돌린다. ROS 없이 테스트한다 (test/test_search_worker.py).

넓은 탐색(±3 m 를 0.1 m, 전 방향을 3° 간격)은 수 초 걸린다. 예전에는 타이머 콜백 안에서 돌아 그동안 단일 스레드 실행기가 멈춰
스캔·오도메트리·지도·/initialpose·AMCL 상태 확인이 밀렸다. 계산은 그대로 두고(결과가 같다) 한 번에 하나씩 별도 스레드에서 돌린다.
"""

from __future__ import annotations

import threading
from typing import Callable, Generic, TypeVar

Result = TypeVar('Result')


class SearchWorker(Generic[Result]):
    def __init__(self, on_error: Callable[[BaseException], None]) -> None:
        self._on_error = on_error
        self._lock = threading.Lock()
        self._thread: threading.Thread | None = None

    def busy(self) -> bool:
        with self._lock:
            return self._thread is not None and self._thread.is_alive()

    def start(self, task: Callable[[], Result], on_done: Callable[[Result], None]) -> bool:
        """task 를 스레드에서 돌리고 끝나면 그 스레드에서 on_done(결과)를 부른다. 이미 돌고 있으면 시작하지 않고 False"""
        with self._lock:
            if self._thread is not None and self._thread.is_alive():
                return False
            # 노드가 끝날 때 탐색이 끝나기를 기다리지 않는다
            self._thread = threading.Thread(target=self._run, args=(task, on_done), daemon=True,
                                            name='relocalization_search')
            self._thread.start()
        return True

    def join(self, timeout: float | None = None) -> None:
        with self._lock:
            thread = self._thread
        if thread is not None:
            thread.join(timeout)

    def _run(self, task: Callable[[], Result], on_done: Callable[[Result], None]) -> None:
        try:
            on_done(task())
        except BaseException as error:  # noqa: BLE001 - 스레드 밖으로 던지면 아무도 못 본다
            try:
                self._on_error(error)
            except BaseException:  # noqa: BLE001 - 종료 중 로거가 없을 수 있다
                pass

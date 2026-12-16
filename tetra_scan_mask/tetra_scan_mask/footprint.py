"""로봇 외곽(footprint) 안의 스캔 점 지우기 (ROS 없음).

몸체 안에는 실제 장애물이 있을 수 없다. 그 안에 잡히는 점은 라이다가 제 몸체·모서리를 스치거나 섞인 반사(mixed pixel)다.
이 점이 Nav2 costmap 에서는 로봇 자리 장애물이 되고, 작업대(ㄷ 자 포트) 도킹은 다리 사이 여유가 모자란 것으로 보고 멈췄다
(실기 M 2026-12-16: base x 0.21, y 0.18~0.20 에 점 하나가 서 있어도 계속 보여 도킹이 10 초 기다린 뒤 실패).
그래서 마스크 노드는 관리자 구역과 함께 외곽 다각형 안의 점을 기본으로 지운다. 외곽은 브링업이 모델 내비게이션 YAML
(local_costmap footprint, base_footprint 기준. base_link 와 xy 가 같다)에서 읽어 `footprint` 파라미터로 넘긴다.
외곽 문자열은 Nav2 footprint 형식 "[[x, y], [x, y], ...]" 이다.
"""

from __future__ import annotations

import json
import math
from typing import Optional, Tuple

FootprintPolygon = Tuple[Tuple[float, float], ...]


class FootprintError(ValueError):
    pass


def parse_footprint(text: str) -> Optional[FootprintPolygon]:
    """빈 문자열이면 None (외곽 지우기 없음). 형식이 틀리면 FootprintError."""
    if not text or not text.strip():
        return None
    try:
        value = json.loads(text)
    except json.JSONDecodeError as error:
        raise FootprintError(f'footprint is not [[x, y], ...]: {error.msg}') from error
    if not isinstance(value, list) or len(value) < 3:
        raise FootprintError('footprint needs at least 3 points')
    points = []
    for index, point in enumerate(value):
        if (not isinstance(point, list) or len(point) != 2
                or not all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for v in point)):
            raise FootprintError(f'footprint point {index} must be [x, y] numbers')
        points.append((float(point[0]), float(point[1])))
    return tuple(points)

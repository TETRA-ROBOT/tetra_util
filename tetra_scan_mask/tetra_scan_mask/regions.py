"""라이다 마스크 구역 JSON 읽기 (ROS 없음).

관제 API 가 PERSISTENT_DIR/lidar_masks.json 에 쓰고(TetraSingleManagement lib/robot/lidar-masks/lidar-mask-regions.ts),
같은 JSON 을 노드 파라미터 regions_json 으로도 넣는다. 두 쪽의 검사 규칙(개수·꼭짓점·좌표 범위)을 같게 둔다.

모양: {"version": 1, "frame": "base_link", "regions": [{"id", "name", "enabled", "points": [[x, y], ...]}],
       "isolated_points": {"enabled", "max_cluster_points", "max_gap", "max_range"}}
  points 는 frame(로봇 몸체 좌표, m, x 앞·y 왼쪽)의 다각형 꼭짓점. 목록만([...]) 줘도 regions 로 본다.
  isolated_points 는 외톨이 점 지우기 (isolated.py). 빠지면 기본값(켬): 예전 파일·모델 기본 파일도 모든 모델에서 켜진다.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

from .isolated import DEFAULT_FILTER, IsolatedFilter, IsolatedFilterError, isolated_filter_to_dict, parse_isolated_filter

MAX_REGIONS = 20
MIN_POINTS = 3
MAX_POINTS = 32
# 몸체 좌표 구역이라 로봇 둘레만 쓴다. 이보다 먼 값은 단위를 잘못 넣은 것(cm·mm)으로 본다
MAX_COORDINATE_M = 10.0


class RegionError(ValueError):
    """JSON 이 깨졌거나 규칙에 어긋난다 (set_parameters 가 거부 이유로 돌려준다)."""


@dataclass(frozen=True)
class MaskRegion:
    region_id: str
    name: str
    enabled: bool
    points: Tuple[Tuple[float, float], ...]


@dataclass(frozen=True)
class MaskConfig:
    frame: Optional[str]
    regions: Tuple[MaskRegion, ...]
    isolated: IsolatedFilter = DEFAULT_FILTER

    @property
    def active_polygons(self) -> List[Tuple[Tuple[float, float], ...]]:
        return [region.points for region in self.regions if region.enabled]


def _point(value: object, where: str) -> Tuple[float, float]:
    if not isinstance(value, (list, tuple)) or len(value) != 2:
        raise RegionError(f'{where}: point must be [x, y]')
    try:
        x, y = float(value[0]), float(value[1])
    except (TypeError, ValueError) as error:
        raise RegionError(f'{where}: point must be numbers') from error
    if not (math.isfinite(x) and math.isfinite(y)) or abs(x) > MAX_COORDINATE_M or abs(y) > MAX_COORDINATE_M:
        raise RegionError(f'{where}: point out of range (|x|, |y| <= {MAX_COORDINATE_M} m)')
    return x, y


def _region(value: object, index: int) -> MaskRegion:
    where = f'regions[{index}]'
    if not isinstance(value, dict):
        raise RegionError(f'{where}: must be an object')
    points = value.get('points')
    if not isinstance(points, (list, tuple)) or not MIN_POINTS <= len(points) <= MAX_POINTS:
        raise RegionError(f'{where}: needs {MIN_POINTS}..{MAX_POINTS} points')
    return MaskRegion(
        region_id=str(value.get('id') or f'region-{index + 1}'),
        name=str(value.get('name') or ''),
        # 빠진 값은 켠 것으로 본다 (손으로 쓴 파일에 enabled 를 빼먹어도 지우려던 점이 지워지게)
        enabled=value.get('enabled', True) is not False,
        points=tuple(_point(point, f'{where}.points[{number}]') for number, point in enumerate(points)),
    )


def parse_mask_config(text: str) -> MaskConfig:
    """빈 문자열은 구역 없음(외톨이 점 지우기는 기본값). 규칙에 어긋나면 RegionError (일부만 쓰지 않는다: 관리자가 본 것과 다르게 지우면 안 된다)."""
    if not text or not text.strip():
        return MaskConfig(frame=None, regions=())
    try:
        data = json.loads(text)
    except ValueError as error:
        raise RegionError(f'invalid JSON: {error}') from error
    if isinstance(data, list):
        data = {'regions': data}
    if not isinstance(data, dict):
        raise RegionError('must be an object or a list of regions')
    regions = data.get('regions', [])
    if not isinstance(regions, list) or len(regions) > MAX_REGIONS:
        raise RegionError(f'regions must be a list of at most {MAX_REGIONS}')
    frame = data.get('frame')
    try:
        isolated = parse_isolated_filter(data.get('isolated_points'))
    except IsolatedFilterError as error:
        raise RegionError(str(error)) from error
    return MaskConfig(
        frame=frame if isinstance(frame, str) and frame else None,
        regions=tuple(_region(region, index) for index, region in enumerate(regions)),
        isolated=isolated,
    )


def load_first_config(paths: Sequence[str]) -> Tuple[Optional[str], MaskConfig, List[str]]:
    """앞에서부터 읽히고 규칙에 맞는 첫 파일. @returns (읽은 경로, 설정, 건너뛴 파일의 오류). 없으면 (None, 빈 설정, ...)

    로봇별 파일(관제가 씀)이 없을 때만 모델 기본 파일을 쓴다. 관리자가 구역을 모두 지우면 빈 목록 파일이 남아 기본값으로 돌아가지 않는다.
    로봇별 파일이 깨졌으면 기본 파일로 간다 (M 전방 SICK 오검출처럼 기본으로 지우던 점이 다시 나오지 않게).
    """
    errors: List[str] = []
    for path in paths:
        if not path:
            continue
        try:
            with open(path, 'r', encoding='utf-8') as stream:
                text = stream.read()
        except OSError:
            continue
        try:
            return path, parse_mask_config(text), errors
        except RegionError as error:
            errors.append(f'{path}: {error}')
    return None, MaskConfig(frame=None, regions=()), errors


def config_to_json(config: MaskConfig) -> str:
    """노드가 지금 쓰는 구역을 regions_json 파라미터로 보인다 (관제가 파일이 없을 때 읽는다)."""
    return json.dumps({
        'version': 1,
        **({'frame': config.frame} if config.frame else {}),
        'regions': [{
            'id': region.region_id, 'name': region.name, 'enabled': region.enabled,
            'points': [list(point) for point in region.points],
        } for region in config.regions],
        'isolated_points': isolated_filter_to_dict(config.isolated),
    }, ensure_ascii=False)

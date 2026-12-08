"""표식 종류·크기 설정 해석 (ROS 없이 테스트한다).

관제 API 가 등록한 표식마다 실제 인쇄 크기를 marker_specs JSON 으로 넘긴다.
크기가 틀리면 solvePnP 거리가 같은 비율로 틀리므로, 잘못된 값은 조용히 넘기지 않고 거부한다.
"""

import json
import math
from typing import Dict, List, Optional, Tuple

KIND_QR = 'QR'
KIND_BARCODE = 'BARCODE'
KIND_APRILTAG = 'APRILTAG'
ALL_KINDS = (KIND_QR, KIND_BARCODE, KIND_APRILTAG)

# (가로 m, 세로 m 또는 None) — None 이면 종류별 기본 규칙으로 세로를 정한다
SizeSpec = Tuple[float, Optional[float]]
MarkerSpecs = Dict[str, SizeSpec]


def parse_kinds(kinds_text: str) -> List[str]:
    """'QR,BARCODE' 같은 쉼표 목록을 종류 목록으로 바꾼다.

    @param kinds_text 쉼표로 나눈 종류 이름 (대소문자 무시, 빈 칸 무시)
    @returns 중복 없이 입력 순서대로 정리한 종류 목록
    @throws ValueError 모르는 종류가 있을 때 (오타로 검출이 꺼진 채 heartbeat 만 나가는 것을 막는다)
    """
    selected_kinds: List[str] = []
    for raw_name in kinds_text.split(','):
        kind_name = raw_name.strip().upper()
        if not kind_name:
            continue
        if kind_name not in ALL_KINDS:
            raise ValueError(f'unknown marker kind {raw_name.strip()!r}; expected one of {list(ALL_KINDS)}')
        if kind_name not in selected_kinds:
            selected_kinds.append(kind_name)
    return selected_kinds


def _positive_length(value: object, label: str) -> float:
    """JSON 값이 양의 유한한 길이(m)인지 확인한다. bool 은 숫자로 받지 않는다."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f'{label} must be a number, got {value!r}')
    length_m = float(value)
    if not math.isfinite(length_m) or length_m <= 0.0:
        raise ValueError(f'{label} must be > 0, got {value!r}')
    return length_m


def _parse_size_value(spec_key: str, size_value: object) -> SizeSpec:
    """[가로, 세로|null] 또는 숫자 하나(가로)를 받는다."""
    if isinstance(size_value, list):
        if len(size_value) not in (1, 2):
            raise ValueError(f'{spec_key}: size list must be [width_m, height_m]')
        width_m = _positive_length(size_value[0], f'{spec_key} width')
        height_value = size_value[1] if len(size_value) == 2 else None
        height_m = None if height_value is None else _positive_length(height_value, f'{spec_key} height')
        return width_m, height_m
    return _positive_length(size_value, f'{spec_key} width'), None


def spec_key(kind: str, code: str) -> str:
    """marker_specs 의 키 모양 '<KIND>:<code>'."""
    return f'{kind}:{code}'


def parse_marker_specs(specs_json: str) -> MarkerSpecs:
    """marker_specs 파라미터(JSON 객체)를 읽는다.

    @param specs_json '{"QR:A-01": [0.2, null], "APRILTAG:7": [0.15, 0.15]}' 모양
    @returns 정규화한 키('<KIND 대문자>:<code 그대로>') → (가로, 세로|None)
    @throws ValueError JSON 이 아니거나 키·크기가 잘못됐을 때
    """
    try:
        parsed_specs = json.loads(specs_json) if specs_json.strip() else {}
    except json.JSONDecodeError as decode_error:
        raise ValueError(f'marker_specs is not valid JSON: {decode_error}') from decode_error
    if not isinstance(parsed_specs, dict):
        raise ValueError('marker_specs must be a JSON object')
    marker_specs: MarkerSpecs = {}
    for raw_key, size_value in parsed_specs.items():
        kind_part, separator, code_part = raw_key.partition(':')
        kind_name = kind_part.strip().upper()
        if not separator or kind_name not in ALL_KINDS or code_part == '':
            raise ValueError(f'marker_specs key {raw_key!r} must look like "<QR|BARCODE|APRILTAG>:<code>"')
        marker_specs[spec_key(kind_name, code_part)] = _parse_size_value(raw_key, size_value)
    return marker_specs


def size_for(kind: str, code: str, marker_specs: MarkerSpecs,
             default_size: float, default_barcode_height_ratio: float) -> Tuple[float, float]:
    """PnP 에 쓸 표식 크기 (가로, 세로) m.

    세로가 없으면 QR·AprilTag 는 정사각형, 바코드는 가로 × 비율이다.
    바코드는 막대가 1차원이라 인쇄물마다 막대 높이가 달라 따로 비율을 둔다.
    """
    width_m, height_m = marker_specs.get(spec_key(kind, code), (default_size, None))
    if height_m is None:
        height_m = width_m * default_barcode_height_ratio if kind == KIND_BARCODE else width_m
    return width_m, height_m

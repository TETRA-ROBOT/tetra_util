import math

import pytest

from tetra_scan_mask.footprint import FootprintError, parse_footprint
from tetra_scan_mask.geometry import PlanarTransform, beam_directions, mask_ranges

M_FOOTPRINT = '[[0.219575,0.245], [-0.3955,0.245], [-0.3955,-0.245], [0.219575,-0.245]]'
# M 전방 SICK: base 앞 0.1372 m
M_LIDAR = PlanarTransform.from_translation_quaternion((0.1372, 0.0, 0.142), (0.0, 0.0, 0.0, 1.0))


def test_empty_text_means_no_footprint_mask() -> None:
    assert parse_footprint('') is None
    assert parse_footprint('  ') is None


def test_nav2_footprint_string_parses() -> None:
    polygon = parse_footprint(M_FOOTPRINT)
    assert polygon == ((0.219575, 0.245), (-0.3955, 0.245), (-0.3955, -0.245), (0.219575, -0.245))


@pytest.mark.parametrize('text', ['[[0,0],[1,0]]', 'not json', '[[0,0],[1,"a"],[1,1]]', '[[0,0],[1,0],[1,true]]', '{"x":1}'])
def test_bad_footprint_is_rejected(text: str) -> None:
    with pytest.raises(FootprintError):
        parse_footprint(text)


def test_ghost_inside_m_body_is_removed_and_leg_outside_kept() -> None:
    # 실기 M 2026-12-16 의 점(base 0.208, 0.183)과 작업대 다리 안쪽 면(base 0.0, 0.31)
    targets = [(0.208, 0.183), (0.0, 0.31)]
    angles = [math.atan2(y, x - 0.1372) for x, y in targets]
    ranges = [math.hypot(x - 0.1372, y) for x, y in targets]
    footprint = parse_footprint(M_FOOTPRINT)
    removed = []
    for angle, distance in zip(angles, ranges):
        directions = beam_directions(angle, 0.0, 1, M_LIDAR)
        values, count = mask_ranges([distance], directions, M_LIDAR, [footprint], 0.05, 25.0)
        removed.append(count == 1 and math.isnan(values[0]))
    assert removed == [True, False]

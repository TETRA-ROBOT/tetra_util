import pytest

from tetra_floor_markers.marker_specs import parse_kinds, parse_marker_specs, size_for
from tetra_floor_markers.topics import camera_info_topic_for


def test_kinds_are_case_insensitive_deduplicated_and_skip_blanks():
    assert parse_kinds(' qr, AprilTag,,QR ') == ['QR', 'APRILTAG']
    assert parse_kinds('') == []


def test_unknown_kind_is_rejected():
    with pytest.raises(ValueError):
        parse_kinds('QR,DATAMATRIX')


def test_specs_accept_null_height_and_normalise_kind():
    specs = parse_marker_specs('{"qr:A-01": [0.2, null], "APRILTAG:7": [0.1, 0.12], "BARCODE:880": 0.3}')
    assert specs == {'QR:A-01': (0.2, None), 'APRILTAG:7': (0.1, 0.12), 'BARCODE:880': (0.3, None)}


def test_code_part_keeps_colons_and_case():
    # QR 글자에 ':' 가 들어갈 수 있어 첫 ':' 에서만 나눈다
    assert parse_marker_specs('{"QR:http://x/Ab": [0.2, null]}') == {'QR:http://x/Ab': (0.2, None)}


@pytest.mark.parametrize('bad_json', [
    'not json', '[1, 2]', '{"QR:A": [0, null]}', '{"QR:A": [-0.1]}', '{"QR:A": ["0.2"]}',
    '{"QR:A": [0.2, 0.1, 0.3]}', '{"FOO:A": [0.2]}', '{"QR": [0.2]}', '{"QR:": [0.2]}', '{"QR:A": true}',
])
def test_invalid_specs_are_rejected(bad_json):
    with pytest.raises(ValueError):
        parse_marker_specs(bad_json)


def test_empty_specs_text_means_no_specs():
    assert parse_marker_specs('{}') == {}
    assert parse_marker_specs('  ') == {}


def test_size_rules_per_kind():
    specs = parse_marker_specs('{"QR:A": [0.2, null], "BARCODE:1": [0.3, null], "BARCODE:2": [0.3, 0.05]}')
    assert size_for('QR', 'A', specs, 0.15, 0.4) == (0.2, 0.2)
    assert size_for('QR', 'other', specs, 0.15, 0.4) == (0.15, 0.15)
    assert size_for('APRILTAG', '3', specs, 0.15, 0.4) == (0.15, 0.15)
    assert size_for('BARCODE', '1', specs, 0.15, 0.4) == pytest.approx((0.3, 0.12))
    assert size_for('BARCODE', '2', specs, 0.15, 0.4) == (0.3, 0.05)
    assert size_for('BARCODE', 'unknown', specs, 0.15, 0.5) == pytest.approx((0.15, 0.075))


def test_camera_info_topic_replaces_last_segment():
    assert camera_info_topic_for('/camera/image_raw') == '/camera/camera_info'
    assert camera_info_topic_for('/a/b/color/image_raw') == '/a/b/color/camera_info'
    assert camera_info_topic_for('image') == 'camera_info'
    assert camera_info_topic_for('/image') == '/camera_info'

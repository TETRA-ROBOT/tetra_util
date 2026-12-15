import json

import pytest

from tetra_scan_mask.regions import (
    MAX_POINTS, MAX_REGIONS, RegionError, config_to_json, load_first_config, parse_mask_config,
)

TRIANGLE = [[0.3, -0.2], [0.4, -0.2], [0.35, -0.1]]


def test_empty_text_means_no_regions() -> None:
    assert parse_mask_config('').regions == ()
    assert parse_mask_config('  ').active_polygons == []


def test_parses_file_shape_and_skips_disabled() -> None:
    config = parse_mask_config(json.dumps({
        'version': 1, 'frame': 'base_link',
        'regions': [
            {'id': 'a', 'name': 'cable', 'enabled': True, 'points': TRIANGLE},
            {'id': 'b', 'name': 'off', 'enabled': False, 'points': TRIANGLE},
        ],
    }))
    assert config.frame == 'base_link'
    assert len(config.regions) == 2
    assert config.active_polygons == [((0.3, -0.2), (0.4, -0.2), (0.35, -0.1))]


def test_plain_list_and_missing_enabled_count_as_enabled() -> None:
    config = parse_mask_config(json.dumps([{'points': TRIANGLE}]))
    assert config.frame is None and len(config.active_polygons) == 1


@pytest.mark.parametrize('text', [
    '{not json',
    json.dumps({'regions': 'x'}),
    json.dumps({'regions': [{'points': TRIANGLE[:2]}]}),
    json.dumps({'regions': [{'points': [[0, 0]] * (MAX_POINTS + 1)}]}),
    json.dumps({'regions': [{'points': [[0, 0], [1, 0], [0, 'a']]}]}),
    json.dumps({'regions': [{'points': [[0, 0], [1, 0], [0, 11]]}]}),
    json.dumps({'regions': [{'points': TRIANGLE}] * (MAX_REGIONS + 1)}),
    '3',
])
def test_rejects_bad_input(text: str) -> None:
    with pytest.raises(RegionError):
        parse_mask_config(text)


def test_round_trip_json() -> None:
    config = parse_mask_config(json.dumps({'frame': 'base_link', 'regions': [{'id': 'a', 'name': '케이블', 'points': TRIANGLE}]}))
    again = parse_mask_config(config_to_json(config))
    assert again == config


def test_robot_file_wins_over_default_and_empty_robot_file_is_respected(tmp_path) -> None:
    robot_file = tmp_path / 'lidar_masks.json'
    default_file = tmp_path / 'default.json'
    default_file.write_text(json.dumps({'regions': [{'points': TRIANGLE}]}), encoding='utf-8')
    path, config, _ = load_first_config([str(robot_file), str(default_file)])
    assert path == str(default_file) and len(config.regions) == 1
    robot_file.write_text(json.dumps({'regions': []}), encoding='utf-8')
    path, config, _ = load_first_config([str(robot_file), str(default_file)])
    assert path == str(robot_file) and config.regions == ()


def test_broken_robot_file_falls_back_to_default(tmp_path) -> None:
    robot_file = tmp_path / 'lidar_masks.json'
    robot_file.write_text('{broken', encoding='utf-8')
    default_file = tmp_path / 'default.json'
    default_file.write_text(json.dumps({'regions': [{'points': TRIANGLE}]}), encoding='utf-8')
    path, config, errors = load_first_config([str(robot_file), str(default_file), ''])
    assert path == str(default_file) and len(config.regions) == 1 and len(errors) == 1


def test_no_files_means_no_regions(tmp_path) -> None:
    path, config, errors = load_first_config([str(tmp_path / 'missing.json'), ''])
    assert path is None and config.regions == () and errors == []

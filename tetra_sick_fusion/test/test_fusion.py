import math
import os

import numpy as np

from tetra_sick_fusion.cloud import cloud_xyzi, parse_offsets, quaternion_matrix, scan_points
from tetra_sick_fusion.grid import Grid, grid_from_flat, load_map_yaml, merge_grids


def test_scan_points_moves_into_target_frame_and_makes_a_curtain():
    # 스캔 프레임이 대상 프레임에서 z 로 -0.15 아래(S: SICK 0.35 m, Livox 0.50 m)
    rot = quaternion_matrix(0, 0, 0, 1)
    pts = scan_points([1.0, float('inf'), 2.0], 0.0, math.pi / 2, 0.05, 25.0, [], rot, (0.1, 0.0, -0.15),
                      z_offsets=(-0.1, 0.0, 0.1))
    assert pts.shape == (6, 4)  # 유효한 빔 2 개 × 높이 3
    first = pts[np.isclose(pts[:, 2], -0.15)]
    np.testing.assert_allclose(first[:, :2], [[1.1, 0.0], [-1.9, 0.0]], atol=1e-5)
    np.testing.assert_allclose(sorted(set(np.round(pts[:, 2].astype(float), 3))), [-0.25, -0.15, -0.05])


def test_scan_points_drops_out_of_range_and_rotates():
    rot = quaternion_matrix(0, 0, math.sin(math.pi / 4), math.cos(math.pi / 4))  # 90°
    pts = scan_points([0.01, 1.0, 30.0], 0.0, 0.0, 0.05, 25.0, [5, 6, 7], rot, (0, 0, 0))
    assert pts.shape == (1, 4)
    np.testing.assert_allclose(pts[0], [0.0, 1.0, 0.0, 6.0], atol=1e-6)


def test_cloud_xyzi_skips_nan_points():
    rows = np.array([[1, 2, 3, 9], [np.nan, 0, 0, 1]], dtype=np.float32)
    out = cloud_xyzi(rows.tobytes(), 16, (0, 4, 8), 12)
    np.testing.assert_allclose(out, [[1, 2, 3, 9]])


def test_parse_offsets():
    assert parse_offsets('-0.1, 0,0.1') == (-0.1, 0.0, 0.1)
    assert parse_offsets('') == (0.0,)


def grid(origin_x, origin_y, rows):
    return Grid(0.05, origin_x, origin_y, np.array(rows, dtype=np.int8))


def test_merge_keeps_sick_obstacles_that_livox_cleared():
    # Livox 격자는 칸을 비웠는데(0) SICK 은 낮은 물체를 봤다(100) → 막힘
    livox = grid(0.0, 0.0, [[0, 0], [0, 100]])
    sick = grid(0.0, 0.0, [[90, -1], [10, 0]])
    merged = merge_grids(livox, sick)
    np.testing.assert_array_equal(merged.data, [[100, 0], [0, 100]])


def test_merge_covers_both_extents_and_unknown_stays_unknown():
    livox = grid(0.0, 0.0, [[0]])
    sick = grid(0.10, 0.05, [[100]])
    merged = merge_grids(livox, sick)
    assert (merged.origin_x, merged.origin_y) == (0.0, 0.0)
    assert (merged.width, merged.height) == (3, 2)
    np.testing.assert_array_equal(merged.data, [[0, -1, -1], [-1, -1, 100]])


def test_merge_with_one_layer_normalizes_values():
    only = merge_grids(None, grid(1.0, 2.0, [[40, 20, -1, 70]]))
    np.testing.assert_array_equal(only.data, [[-1, 0, -1, 100]])
    assert merge_grids(None, None) is None


def test_grid_from_flat_is_row_major_from_the_bottom():
    g = grid_from_flat(0.05, 0, 0, 2, 2, [1, 2, 3, 4])
    np.testing.assert_array_equal(g.data, [[1, 2], [3, 4]])


def test_load_map_yaml_flips_pgm_rows(tmp_path):
    from PIL import Image
    # PGM 첫 줄(위)이 벽(0), 아랫줄이 빈칸(254)
    Image.fromarray(np.array([[0, 0], [254, 205]], dtype=np.uint8)).save(tmp_path / 'm.pgm')
    (tmp_path / 'm.yaml').write_text('image: m.pgm\nresolution: 0.05\norigin: [-1.0, -2.0, 0.0]\n'
                                     'mode: trinary\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
    g = load_map_yaml(os.fspath(tmp_path / 'm.yaml'))
    assert (g.origin_x, g.origin_y) == (-1.0, -2.0)
    np.testing.assert_array_equal(g.data, [[0, -1], [100, 100]])


def test_merge_crops_unknown_border():
    """SICK 격자가 큰 빈 판이어도 합친 지도는 본 곳 + 1 m 만 남는다"""
    from tetra_sick_fusion.grid import Grid, merge_grids
    big = np.full((800, 800), -1, dtype=np.int8)  # 40 m, 0.05 m
    big[400:420, 400:440] = 0
    big[410, 430] = 100
    merged = merge_grids(None, Grid(0.05, -20.0, -20.0, big))
    assert merged.height == 20 + 40 and merged.width == 40 + 40
    assert np.isclose(merged.origin_x, -20.0 + (400 - 20) * 0.05)
    assert np.isclose(merged.origin_y, -20.0 + (400 - 20) * 0.05)
    assert merged.data[10 + 20, 30 + 20] == 100

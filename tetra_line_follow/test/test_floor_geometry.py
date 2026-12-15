import numpy as np

from synthetic import CAMERA, POSE
from tetra_line_follow.floor_geometry import floor_row_limit, floor_to_pixels, pixels_to_floor


def test_round_trip_floor_pixel_floor():
    points = np.array([[0.6, 0.0], [1.0, 0.2], [2.0, -0.3]])
    pixels, ahead = floor_to_pixels(CAMERA, POSE, points)
    assert ahead.all()
    back, valid = pixels_to_floor(CAMERA, POSE, pixels[:, 0], pixels[:, 1])
    assert valid.all()
    assert np.allclose(back, points, atol=1e-6)


def test_sky_rows_do_not_hit_floor():
    _, valid = pixels_to_floor(CAMERA, POSE, np.array([320.0]), np.array([10.0]))
    assert not valid[0]


def test_row_limit_moves_up_with_range():
    near = floor_row_limit(CAMERA, POSE, 1.0)
    far = floor_row_limit(CAMERA, POSE, 3.0)
    assert near is not None and far is not None and far < near

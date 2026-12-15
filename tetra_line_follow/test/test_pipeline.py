import math

import numpy as np

from synthetic import BLACK, BLUE, CAMERA, POSE, YELLOW, render, straight
from tetra_line_follow.pipeline import DetectionSettings, detect


def run(image, **kwargs):
    return detect(image, CAMERA, POSE, DetectionSettings(**kwargs)).result


def test_straight_yellow_tape_ahead():
    result = run(render([(straight(0.0), 0.05, YELLOW, None)]), color='yellow', width_m=0.05)
    assert result.found, result.reason
    line = result.line
    assert abs(line.offset()) < 0.02
    assert abs(line.heading_at(line.x_near)) < math.radians(3)
    assert abs(line.width_m - 0.05) < 0.015
    assert line.x_far > 1.5
    assert not line.end_ahead
    assert result.confidence > 0.6


def test_offset_and_heading_are_measured():
    result = run(render([(straight(0.15, 10.0), 0.05, YELLOW, None)]), color='yellow', width_m=0.05)
    assert result.found, result.reason
    line = result.line
    assert abs(line.offset() - 0.15) < 0.03
    assert abs(line.heading_at(1.0) - math.radians(10)) < math.radians(3)


def test_curve_follows_second_order():
    result = run(render([(lambda x: 0.15 * x * x - 0.05, 0.05, BLUE, None)]), color='blue', width_m=0.05)
    assert result.found, result.reason
    assert abs(result.line.y_at(1.2) - (0.15 * 1.44 - 0.05)) < 0.04


def test_width_filter_rejects_wide_band_and_picks_the_right_tape():
    image = render([(straight(-0.25), 0.15, YELLOW, None), (straight(0.20), 0.03, YELLOW, None)])
    result = run(image, color='yellow', width_m=0.03)
    assert result.found, result.reason
    assert abs(result.line.offset() - 0.20) < 0.03
    wide_only = run(render([(straight(0.0), 0.15, YELLOW, None)]), color='yellow', width_m=0.03)
    assert not wide_only.found and wide_only.reason == 'width_mismatch'


def test_color_choice_matters():
    image = render([(straight(-0.2), 0.05, BLUE, None), (straight(0.2), 0.05, YELLOW, None)])
    assert abs(run(image, color='blue', width_m=0.05).line.offset() + 0.2) < 0.03
    assert abs(run(image, color='yellow', width_m=0.05).line.offset() - 0.2) < 0.03


def test_custom_hex_and_black():
    image = render([(straight(0.0), 0.04, BLACK, None)])
    assert run(image, color='black', width_m=0.04).found
    assert run(render([(straight(0.0), 0.04, YELLOW, None)]), color='#e6c81e', width_m=0.04).found


def test_crosswise_line_is_not_followed():
    result = run(render([(lambda x: (x - 1.0) * 1e4, 0.05, BLUE, None)]), color='blue', width_m=0.05)
    assert not result.found
    assert result.reason in ('crosswise', 'width_mismatch', 'too_short')


def test_line_end_is_reported():
    result = run(render([(straight(0.0), 0.05, YELLOW, (0.0, 1.2))]), color='yellow', width_m=0.05)
    assert result.found, result.reason
    assert result.line.end_ahead
    assert abs(result.line.x_far - 1.2) < 0.1


def test_no_line_and_bad_color():
    plain = render([])
    assert run(plain, color='yellow').reason == 'no_color'
    assert run(plain, color='purple').reason == 'bad_color'


def test_previous_offset_keeps_the_same_line():
    image = render([(straight(-0.15), 0.05, YELLOW, None), (straight(0.15), 0.05, YELLOW, None)])
    settings = DetectionSettings(color='yellow', width_m=0.05)
    left = detect(image, CAMERA, POSE, settings, previous_offset=0.14).result
    right = detect(image, CAMERA, POSE, settings, previous_offset=-0.14).result
    assert left.line.offset() > 0.1 and right.line.offset() < -0.1


def test_samples_run_near_to_far_with_heading():
    line = run(render([(straight(0.0, 5.0), 0.05, YELLOW, None)]), color='yellow', width_m=0.05).line
    samples = line.samples(0.05)
    assert np.all(np.diff(samples[:, 0]) > 0)
    assert abs(samples[-1, 2] - math.radians(5)) < math.radians(3)


def test_far_streak_is_not_a_line():
    # 윤나는 바닥에 비친 조명은 멀리서 세로 줄로 보인다. 가까운 끝이 1 m 밖이면 쓰지 않는다
    result = run(render([(straight(0.0), 0.03, YELLOW, (1.5, 3.0))]), color='yellow', width_m=0.03)
    assert not result.found and result.reason == 'too_far'

import pytest

from tetra_person_follow.mode_select import ModeSelector, RateMeter, SensorHealth

ALL = dict(lidar=True, color=True, color_info=True, depth=True, depth_info=True, detector=True,
           lidar_tf=True, camera_tf=True)


def health(**changes):
    return SensorHealth(**{**ALL, **changes})


def test_auto_prefers_fusion_then_camera_then_lidar():
    assert ModeSelector('auto').update(health(), 0.0).mode == 'fusion'
    assert ModeSelector('auto').update(health(lidar=False), 0.0).mode == 'camera'
    decision = ModeSelector('auto').update(health(detector=False), 0.0)
    assert decision.mode == 'lidar' and decision.reason == 'no_detector'
    decision = ModeSelector('auto').update(health(color=False), 0.0)
    assert decision.mode == 'lidar' and decision.reason == 'no_camera'
    assert ModeSelector('auto').update(health(lidar=False, color=False), 0.0).reason == 'no_sensor'


def test_sm_without_depth_still_fuses():
    decision = ModeSelector('auto').update(health(depth=False, depth_info=False), 0.0)
    assert decision.mode == 'fusion'


def test_degrade_immediately_and_upgrade_after_hold():
    selector = ModeSelector('auto')
    assert selector.update(health(), 0.0).mode == 'fusion'
    degraded = selector.update(health(color=False), 1.0)
    assert degraded.mode == 'lidar' and degraded.degraded_from == 'fusion'
    assert selector.update(health(), 2.0).mode == 'lidar'
    assert selector.update(health(), 4.0).mode == 'lidar'
    recovered = selector.update(health(), 5.1)
    assert recovered.mode == 'fusion' and recovered.degraded_from is None


def test_forced_mode_does_not_switch_silently():
    selector = ModeSelector('fusion')
    assert selector.update(health(), 0.0).reason == 'forced'
    decision = selector.update(health(detector=False), 1.0)
    assert decision.mode == 'none' and decision.reason == 'forced_unavailable' and decision.degraded_from == 'fusion'


def test_invalid_request():
    with pytest.raises(ValueError):
        ModeSelector('magic')


def test_rate_meter():
    meter = RateMeter()
    for index in range(30):
        meter.mark(index * 0.1)
    assert meter.alive(3.0, 3.0)
    assert not meter.alive(4.5, 3.0)

"""Unit tests for core.Arbiter. Run without ROS: cd unified_arbiter && python3 -m pytest test"""
import pytest

from unified_arbiter.core import Arbiter, Limits, Twist2D, ZERO

BASE = Twist2D(0.7, 0.1)  # constant_speed.py publishes linear.x = 0.7
NO_ACCEL_LIMIT = Limits(max_linear=5.0, max_angular=5.0, max_accel=1e9)


def make(limits=NO_ACCEL_LIMIT):
    arb = Arbiter(limits=limits)
    arb.update_base(BASE, now=0.0)
    return arb


def test_base_passes_through():
    assert make().select(0.1) == (BASE, 'base')


def test_no_base_means_stop():
    arb = Arbiter()
    assert arb.select(0.0) == (ZERO, 'no_base')


def test_stale_base_means_stop_even_with_detector_active():
    arb = make()
    arb.update('lidar', Twist2D(0.5, 1.0), now=0.55)
    assert arb.select(0.6) == (ZERO, 'no_base')


def test_stop_sign_holds_zero_for_three_seconds():
    arb = make()
    arb.update('stop_sign', Twist2D(0.9, 0.9), now=0.0)  # contents ignored
    for t in (0.0, 1.5, 2.99):
        arb.update_base(BASE, t)
        assert arb.select(t) == (ZERO, 'stop_sign')
    arb.update_base(BASE, 3.0)
    assert arb.select(3.0) == (BASE, 'base')


def test_lidar_overrides_fully_for_200ms():
    arb = make()
    avoid = Twist2D(0.5, -1.2)
    arb.update('lidar', avoid, now=0.0)
    assert arb.select(0.19) == (avoid, 'lidar')
    assert arb.select(0.2) == (BASE, 'base')


def test_color_overrides_speed_only():
    arb = make()
    arb.update('color', Twist2D(0.17, 0.0), now=0.0)  # blue -> slow
    assert arb.select(0.4) == (Twist2D(0.17, BASE.angular), 'color')


def test_red_color_stops_but_keeps_steering():
    arb = make()
    arb.update('color', Twist2D(0.0, 0.0), now=0.0)
    assert arb.select(0.1) == (Twist2D(0.0, BASE.angular), 'color')


def test_priority_stop_over_lidar_over_color():
    arb = make()
    arb.update('color', Twist2D(1.0, 0.0), now=0.0)
    assert arb.select(0.0)[1] == 'color'
    arb.update('lidar', Twist2D(0.5, 1.0), now=0.0)
    assert arb.select(0.0)[1] == 'lidar'
    arb.update('stop_sign', ZERO, now=0.0)
    assert arb.select(0.0)[1] == 'stop_sign'
    # Lidar expires first, color is still held underneath.
    arb.update_base(BASE, 0.4)
    assert arb.select(0.4)[1] == 'stop_sign'


def test_color_resumes_after_lidar_expires():
    arb = make()
    arb.update('color', Twist2D(1.0, 0.0), now=0.0)
    arb.update('lidar', Twist2D(0.5, 1.0), now=0.0)
    assert arb.select(0.3) == (Twist2D(1.0, BASE.angular), 'color')


def test_unknown_detector_raises():
    with pytest.raises(KeyError):
        make().update('lane', BASE, now=0.0)


def test_output_is_clamped():
    arb = make(Limits(max_linear=0.5, max_angular=1.0, max_accel=1e9))
    arb.update('lidar', Twist2D(2.0, -3.0), now=0.0)
    assert arb.step(0.0, 0.05) == (Twist2D(0.5, -1.0), 'lidar')


def test_acceleration_is_rate_limited():
    arb = make(Limits(max_accel=1.0))
    cmd, _ = arb.step(0.0, 0.05)
    assert cmd.linear == pytest.approx(0.05)
    cmd, _ = arb.step(0.05, 0.05)
    assert cmd.linear == pytest.approx(0.10)


def test_braking_is_immediate():
    arb = make(Limits(max_accel=1.0))
    t = 0.0
    for _ in range(40):  # ramp up to 0.7 m/s
        arb.update_base(BASE, t)
        arb.step(t, 0.05)
        t += 0.05
    arb.update('stop_sign', ZERO, now=t)
    assert arb.step(t, 0.05)[0] == ZERO


def test_reversing_goes_through_zero():
    arb = make(Limits(max_accel=1.0))
    arb._last_linear = 0.5
    arb.update('lidar', Twist2D(-0.5, 0.0), now=0.0)
    cmd, _ = arb.step(0.0, 0.05)
    assert cmd.linear == pytest.approx(-0.05)

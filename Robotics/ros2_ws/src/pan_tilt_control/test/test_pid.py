import math

import pytest

from pan_tilt_control.pid import PID, wrap_pi


@pytest.mark.parametrize('deg, expected', [(0, 0), (190, -170), (-190, 170), (359, -1), (720, 0)])
def test_wrap_pi(deg, expected):
    assert math.degrees(wrap_pi(math.radians(deg))) == pytest.approx(expected, abs=1e-9)


def test_proportional_and_feedforward():
    assert PID(kp=2.0).update(0.1, 0.02) == pytest.approx(0.2)
    assert PID(kp=2.0).update(0.1, 0.02, feedforward=0.3) == pytest.approx(0.5)


def test_output_is_clamped_both_ways():
    pid = PID(kp=10.0, out_limit=1.0)
    assert pid.update(3.0, 0.02) == 1.0
    assert pid.update(-3.0, 0.02) == -1.0


def test_integral_accumulates():
    pid = PID(kp=0.0, ki=1.0, i_zone=1.0)
    for _ in range(50):
        out = pid.update(0.1, 0.02)
    assert out == pytest.approx(0.1)


def test_integral_is_limited():
    pid = PID(kp=0.0, ki=1.0, i_limit=0.2, i_zone=1.0)
    for _ in range(1000):
        out = pid.update(0.5, 0.02)
    assert out == pytest.approx(0.2)


def test_no_windup_while_saturated():
    pid = PID(kp=5.0, ki=2.0, out_limit=1.0, i_zone=10.0)
    for _ in range(200):
        assert pid.update(1.0, 0.02) == 1.0
    assert pid.i_term == 0.0
    assert pid.update(-0.1, 0.02) < 0.0      # reverses at once


def test_integral_waits_until_error_is_small():
    pid = PID(kp=1.0, ki=1.0, out_limit=10.0, i_zone=0.1)
    pid.update(0.5, 0.02)
    assert pid.i_term == 0.0
    pid.update(0.05, 0.02)
    assert pid.i_term == pytest.approx(0.001)


def test_derivative_is_filtered():
    pid = PID(kp=0.0, kd=1.0, out_limit=100.0, d_tau=0.1)
    pid.update(0.0, 0.02)
    first = pid.update(0.1, 0.02)            # raw derivative would be 5
    assert 0.0 < first < 1.0


def test_zero_dt_is_safe():
    assert PID(kp=1.0, ki=1.0, kd=1.0).update(0.2, 0.0) == pytest.approx(0.2)

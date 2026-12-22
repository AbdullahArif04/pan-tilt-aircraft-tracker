import math
import pathlib
import sys

import pytest

from pan_tilt_control.simulation import pointing_error_deg, simulate
from pan_tilt_control.tracking import (DEFAULT_GAINS, DEFAULT_SETTINGS, TrackingController,
                                       point_to_pan_tilt)

PKG = pathlib.Path(__file__).resolve().parents[1]


def at_pan(deg, ground=5000.0, z=0.0):
    a = math.radians(deg)
    return ground * math.cos(a), ground * math.sin(a), z


@pytest.mark.parametrize('xyz, pan, tilt', [
    ((1000, 0, 0), 0, 0), ((0, 1000, 0), 90, 0), ((0, -1000, 0), -90, 0),
    ((3000, 4000, 5000), 53.130102, 45), ((1000, 0, -1000), 0, -5)])   # last one hits the limit
def test_point_to_pan_tilt(xyz, pan, tilt):
    p, t = point_to_pan_tilt(*xyz)
    assert math.degrees(p) == pytest.approx(pan)
    assert math.degrees(t) == pytest.approx(tilt)


def test_overhead_keeps_last_pan():
    assert point_to_pan_tilt(0.0, 0.0, 5000.0, last_pan=1.2) == pytest.approx((1.2, math.pi / 2))


def test_agrees_with_teleop_angles():
    """Same answer as the degrees version used by the keyboard node (pan = 90 - az, tilt = el)."""
    teleop = PKG.parents[2] / 'pan_tilt_teleop'
    if not teleop.is_dir():
        pytest.skip('pan_tilt_teleop not next to ros2_ws')
    sys.path.insert(0, str(teleop))
    from pan_tilt_teleop.angles import az_el_to_pan_tilt, enu_to_az_el
    for xyz in [(1e3, 2e3, 5e2), (-5e3, 3e2, 8e3), (1e2, -9e3, 2e3), (-4e3, -4e3, 1e3)]:
        mine = [math.degrees(a) for a in point_to_pan_tilt(*xyz)]
        assert mine == pytest.approx(az_el_to_pan_tilt(*enu_to_az_el(*xyz)))


def test_holds_still_without_target():
    assert TrackingController().step(0.3, 0.2, 0.0) == (0.0, 0.0)


def test_bad_targets_are_ignored():
    c = TrackingController()
    assert not c.set_target(float('nan'), 1.0, 1.0, 0.0)
    assert not c.set_target(0.0, 0.0, 0.0, 0.0)
    assert c.goal is None


def test_pan_turns_the_short_way():
    c = TrackingController()
    c.set_target(*at_pan(-170), now=0.0)
    assert c.step(math.radians(170), 0.0, 0.0)[0] > 0      # +20 deg, not -340


def test_short_way_after_many_turns():
    """The pan joint is continuous, so Gazebo reports angles far outside +-180 deg."""
    c = TrackingController()
    c.set_target(*at_pan(10), now=0.0)
    assert c.step(math.radians(3 * 360 + 5), 0.0, 0.0)[0] == pytest.approx(3 * math.radians(5))


def test_stale_target_is_held_without_feedforward():
    c = TrackingController(use_feedforward=True)
    for k in range(30):
        c.set_target(*at_pan(2.0 * k), now=0.1 * k)
    now = 2.9
    goal = c.goal
    assert c.rates[0].rate > 0.2
    assert c.step(*goal, now)[0] > 0.2                # moving with the target
    assert c.is_stale(now + 1.0)
    assert c.step(*goal, now + 1.0)[0] == pytest.approx(0.0)
    assert c.goal == goal


def test_flight_restart_does_not_kick_feedforward():
    c = TrackingController(use_feedforward=True)
    c.set_target(*at_pan(0), now=0.0)
    c.set_target(*at_pan(120), now=0.1)
    assert c.rates[0].rate == 0.0


@pytest.mark.parametrize('ff', [False, True])
def test_settles_on_a_fixed_target(ff):
    points = [at_pan(120, z=5000.0)] * 101
    rows = simulate(TrackingController(use_feedforward=ff), points)
    assert pointing_error_deg(rows[-1]) < 0.1
    assert max(abs(v) for r in rows for v in r[5:7]) <= 1.0


@pytest.mark.parametrize('ff', [False, True])
def test_follows_a_circle_through_the_wrap(ff):
    points = [at_pan(6.0 * 0.1 * k, z=2500.0) for k in range(600)]    # one full turn in 60 s
    rows = simulate(TrackingController(use_feedforward=ff), points)
    assert max(pointing_error_deg(r) for r in rows[len(rows) // 3:]) < 1.0


def test_yaml_matches_code_defaults():
    yaml = pytest.importorskip('yaml')
    p = yaml.safe_load((PKG / 'config/controller.yaml').read_text())
    p = p['pan_tilt_controller']['ros__parameters']
    assert {j: p[j] for j in ('pan', 'tilt')} == DEFAULT_GAINS
    assert {k: p[k] for k in DEFAULT_SETTINGS} == DEFAULT_SETTINGS

import math

import pytest

from pan_tilt_teleop.angles import (az_el_to_pan_tilt, enu_to_az_el, pan_tilt_to_az_el,
                                    wrap_180, wrap_360)


@pytest.mark.parametrize('deg, expected', [
    (0, 0), (179, 179), (180, -180), (-180, -180), (181, -179), (-181, 179),
    (360, 0), (540, -180), (725, 5), (-725, -5)])
def test_wrap_180(deg, expected):
    assert wrap_180(deg) == pytest.approx(expected)


@pytest.mark.parametrize('deg, expected', [
    (0, 0), (359, 359), (360, 0), (-90, 270), (450, 90), (-1e-15, 0)])
def test_wrap_360(deg, expected):
    out = wrap_360(deg)
    assert 0 <= out < 360
    assert out == pytest.approx(expected)


@pytest.mark.parametrize('xyz, az', [
    ((0, 1000, 0), 0),      # North
    ((1000, 0, 0), 90),     # East
    ((0, -1000, 0), 180),   # South
    ((-1000, 0, 0), 270),   # West
    ((1000, 1000, 0), 45)])
def test_azimuth_clockwise_from_north(xyz, az):
    got, el = enu_to_az_el(*xyz)
    assert got == pytest.approx(az)
    assert el == pytest.approx(0)


def test_elevation():
    _, el = enu_to_az_el(3000, 4000, 5000)     # horizontal range 5000
    assert el == pytest.approx(45)
    _, el = enu_to_az_el(0, 0, 100)
    assert el == pytest.approx(90)


@pytest.mark.parametrize('az, pan', [(90, 0), (0, 90), (180, -90), (270, -180), (300, 150)])
def test_az_to_pan(az, pan):
    p, t = az_el_to_pan_tilt(az, 12.0)
    assert p == pytest.approx(pan)
    assert t == 12.0


def test_round_trip():
    for az in range(0, 360, 7):
        for el in (-5, 0, 30, 89):
            pan, tilt = az_el_to_pan_tilt(az, el)
            assert -180 <= pan < 180
            az2, el2 = pan_tilt_to_az_el(pan, tilt)
            assert az2 == pytest.approx(az)
            assert el2 == el


def test_pointer_geometry_matches_convention():
    """Line of sight from the URDF (pan about +z, tilt about -y) hits the target."""
    for xyz in [(1000, 2000, 500), (-5000, 300, 8000), (100, -9000, 2000)]:
        az, el = enu_to_az_el(*xyz)
        pan, tilt = (math.radians(a) for a in az_el_to_pan_tilt(az, el))
        d = (math.cos(tilt) * math.cos(pan), math.cos(tilt) * math.sin(pan), math.sin(tilt))
        n = math.sqrt(sum(c * c for c in xyz))
        for di, ci in zip(d, xyz):
            assert di == pytest.approx(ci / n, abs=1e-9)

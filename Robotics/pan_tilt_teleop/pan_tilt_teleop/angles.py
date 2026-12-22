"""Angle conventions shared with the team (pure Python, no ROS).

All angles here are in DEGREES.
  ENU frame: x=East, y=North, z=Up, head at the origin.
  azimuth   = clockwise from North, in [0, 360)
  elevation = above the horizon
  pan  = 90 - az, wrapped to [-180, 180)   (pan is CCW from East)
  tilt = el
"""
import math


def wrap_180(deg):
    """Wrap an angle to [-180, 180)."""
    return (deg + 180.0) % 360.0 - 180.0


def wrap_360(deg):
    """Wrap an angle to [0, 360)."""
    r = deg % 360.0
    # tiny negative inputs can round up to exactly 360.0
    return 0.0 if r >= 360.0 else r


def enu_to_az_el(x, y, z):
    """ENU point (m) -> (azimuth, elevation) in degrees."""
    az = wrap_360(math.degrees(math.atan2(x, y)))
    el = math.degrees(math.atan2(z, math.hypot(x, y)))
    return az, el


def az_el_to_pan_tilt(az, el):
    """(azimuth, elevation) -> (pan, tilt) joint angles, degrees."""
    return wrap_180(90.0 - az), el


def pan_tilt_to_az_el(pan, tilt):
    """(pan, tilt) joint angles -> (azimuth, elevation), degrees."""
    return wrap_360(90.0 - pan), tilt

"""All the maths of this package, with no ROS in it, so it can be tested anywhere.

Frames/units: ENU metres. pan = radians counter-clockwise about +Z from East; tilt = radians
above the horizon. az/el for logs = degrees, az clockwise from North.
Must agree with Robotics/flights/trajectory.py (tests/test_core.py checks that).
"""
# read flight CSV files
import csv
# trigonometry
import math
# random numbers for the radar noise
import random


# load a flight file
def read_flight(path):
    """Flight CSV (t,x,y,z,vx,vy,vz) -> list of (t, x, y, z)."""
    # open the CSV
    with open(path) as f:
        return [(float(r["t"]), float(r["x"]), float(r["y"]), float(r["z"])) for r in csv.DictReader(f)]


# built-in circular flight for tests without a file
def demo_flight(seconds=60.0, dt=0.1):
    """A built-in circular flight, used when no flight file is given."""
    # list of (t, x, y, z) points
    out = []
    # one point every 0.1 s
    for i in range(int(seconds / dt) + 1):
        # angle along the circle, growing with time
        a = 0.02 * i * dt
        # position on a circle at 4 km height
        out.append((i * dt, 6000 * math.cos(a), 8000 + 6000 * math.sin(a), 4000.0))
    # give back the whole flight
    return out


# simulate radar measurement error
def add_noise(p, sigma, rng=random):
    # add Gaussian noise (sigma metres) to x, y and z
    return tuple(c + rng.gauss(0.0, sigma) for c in p)


# joint angles that point at position p
def pan_tilt_for(p):
    # split the position into its three coordinates
    x, y, z = p
    # pan = direction on the ground, tilt = elevation above the horizon
    return math.atan2(y, x), math.atan2(z, math.hypot(x, y))


# wrap an angle to -180..180 degrees
def wrap_pi(a):
    # so the head always turns the short way
    return (a + math.pi) % (2 * math.pi) - math.pi


# one time step of the stand-in head
def lag_step(angle, cmd, dt, tau=0.15, max_rate=2.0):
    """First-order lag toward cmd with a rate limit (rad/s). Pan takes the short way round."""
    # move a fraction of the error: the head reacts with a delay tau
    step = wrap_pi(cmd - angle) * (1 - math.exp(-dt / tau))
    # the most the head can turn in one step
    limit = max_rate * dt
    # apply the step, capped by the speed limit
    return angle + max(-limit, min(limit, step))


# azimuth and elevation in degrees for position p
def az_el_deg(p):
    x, y, z = p
    # azimuth clockwise from North (0-360), elevation above horizon
    return math.degrees(math.atan2(x, y)) % 360.0, math.degrees(math.atan2(z, math.hypot(x, y)))


# convert joint angles to the same azimuth/elevation form
def az_el_from_pan_tilt(pan, tilt):
    # pan is counter-clockwise from East, so azimuth = 90 - pan
    return (90.0 - math.degrees(pan)) % 360.0, math.degrees(tilt)


# writes the CSV that the accuracy scripts read
class PointingLog:
    """CSV writer for Mohammad's metrics script: t,az_true,el_true,az_pointing,el_pointing (degrees)."""

    # column names of the log
    HEADER = "t,az_true,el_true,az_pointing,el_pointing"

    # open the file for a new run
    def __init__(self, path):
        self.f = open(path, "w", buffering=1)   # line-buffered: rows reach disk even if the run is killed
        # write the column names first
        self.f.write(self.HEADER + "\n")
        # start time, set by the first row
        self.t0 = None
        # count of rows written
        self.rows = 0

    # add one row: where the aircraft is and where the head points
    def add(self, t, true_xyz, pan, tilt):
        # first row of the run
        if self.t0 is None:
            # make times start at zero
            self.t0 = t
        # true direction of the aircraft
        az_t, el_t = az_el_deg(true_xyz)
        # direction the head actually points
        az_p, el_p = az_el_from_pan_tilt(pan, tilt)
        # write the row
        self.f.write(f"{t - self.t0:.3f},{az_t:.4f},{el_t:.4f},{az_p:.4f},{el_p:.4f}\n")
        # count it
        self.rows += 1

    # finish the run
    def close(self):
        # flush and close the file
        self.f.close()

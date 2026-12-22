"""Small offline model of the head for tuning without Gazebo (pure Python, no ROS).

Each joint follows its velocity command with a short lag, like the Gazebo joint does.
"""
import csv
import math
import random

from pan_tilt_control.pid import wrap_pi
from pan_tilt_control.tracking import point_to_pan_tilt


def read_flight(path):
    """Flight CSV (t,x,y,z,vx,vy,vz) -> list of (x, y, z), one row per 0.1 s."""
    with open(path, newline='') as f:
        return [(float(r['x']), float(r['y']), float(r['z'])) for r in csv.DictReader(f)]


def simulate(controller, points, noise_m=0.0, seed=0, start=(0.0, 0.0), dt=0.02, lag=0.02,
             target_every=5):
    """Run the controller against target points sent at 10 Hz.

    Returns rows (t, pan, tilt, pan_true, tilt_true, pan_vel, tilt_vel) in rad and rad/s.
    """
    rng = random.Random(seed)
    angle, vel = list(start), [0.0, 0.0]
    rows = []
    for k in range((len(points) - 1) * target_every):
        t = k * dt
        i, part = divmod(k, target_every)
        if part == 0:
            controller.set_target(*(c + rng.gauss(0.0, noise_m) for c in points[i]), now=t)
        # true position between two flight rows, so the error is measured fairly
        f = part / target_every
        true = [a + f * (b - a) for a, b in zip(points[i], points[i + 1])]
        cmd = controller.step(angle[0], angle[1], t)
        rows.append((t, *angle, *point_to_pan_tilt(*true), *cmd))
        for j in (0, 1):
            vel[j] += (cmd[j] - vel[j]) * dt / (lag + dt)
            angle[j] += vel[j] * dt
    return rows


def pointing_error_deg(row):
    """Angle between where the head points and the true target, degrees."""
    _, pan, tilt, pan_t, tilt_t = row[:5]
    c = (math.sin(tilt) * math.sin(tilt_t)
         + math.cos(tilt) * math.cos(tilt_t) * math.cos(wrap_pi(pan - pan_t)))
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))

"""Target position in, joint velocities out (pure Python, no ROS).

Conventions (Robotics/ros2_ws/TOPICS.md): ENU metres, head at the origin.
pan = rad counter-clockwise from East (= 90 deg - azimuth), tilt = rad above the horizon.
"""
import math

from pan_tilt_control.pid import PID, wrap_pi

TILT_MIN = math.radians(-5.0)
TILT_MAX = math.radians(90.0)

# Used when no YAML file is given. test_tracking.py checks that config/controller.yaml agrees.
DEFAULT_GAINS = {
    'pan': {'kp': 3.0, 'ki': 0.2, 'kd': 0.0, 'i_limit': 0.3, 'i_zone': 0.09, 'd_tau': 0.1},
    'tilt': {'kp': 3.0, 'ki': 0.2, 'kd': 0.0, 'i_limit': 0.3, 'i_zone': 0.09, 'd_tau': 0.1},
}
DEFAULT_SETTINGS = {
    'max_velocity': 1.0,        # rad/s, the joint limit in the URDF
    'use_feedforward': True,
    'ff_tau': 1.0,              # s, smoothing of the target's angular rate
    'stale_timeout': 0.5,       # s without a target message before feed-forward is dropped
}


def point_to_pan_tilt(x, y, z, last_pan=0.0):
    """Joint angles (rad) that point the head at an ENU position (m)."""
    ground = math.hypot(x, y)
    # Straight overhead every pan angle is equally good, so keep the one we had.
    pan = math.atan2(y, x) if ground > 1.0 else last_pan
    tilt = math.atan2(z, ground)
    return pan, min(TILT_MAX, max(TILT_MIN, tilt))


class RateEstimator:
    """Smoothed angular rate (rad/s) of a target angle, used for feed-forward."""

    MAX_RATE = 2.0   # faster than this is a jump (e.g. the flight restarted), not motion

    def __init__(self, tau):
        self.tau = tau
        self.reset()

    def reset(self):
        self.rate = 0.0

    def update(self, change, dt):
        raw = change / dt
        if abs(raw) > self.MAX_RATE:
            self.rate = 0.0
        else:
            self.rate += (raw - self.rate) * dt / (self.tau + dt)


class TrackingController:
    """Two PIDs plus the rules for missing and stale targets.

    No target yet    -> zero velocity (hold still).
    Target goes stale -> keep pointing at the last target, without feed-forward.
    """

    def __init__(self, gains=None, **settings):
        gains = gains or DEFAULT_GAINS
        s = {**DEFAULT_SETTINGS, **settings}
        self.use_feedforward = s['use_feedforward']
        self.stale_timeout = s['stale_timeout']
        self.pids = [PID(out_limit=s['max_velocity'], **gains[j]) for j in ('pan', 'tilt')]
        self.rates = [RateEstimator(s['ff_tau']) for _ in self.pids]
        self.goal = None          # (pan, tilt) in rad
        self.goal_time = None
        self.step_time = None

    def set_target(self, x, y, z, now):
        """New target position (m) received at time now (s). Returns False if it is unusable."""
        if not all(map(math.isfinite, (x, y, z))) or (x, y, z) == (0.0, 0.0, 0.0):
            return False
        goal = point_to_pan_tilt(x, y, z, self.goal[0] if self.goal else 0.0)
        if self.goal is not None:
            dt = now - self.goal_time
            if dt < 0.0 or dt > self.stale_timeout:
                for r in self.rates:
                    r.reset()
            elif dt > 0.0:
                for r, new, old in zip(self.rates, goal, self.goal):
                    r.update(wrap_pi(new - old), dt)
        self.goal, self.goal_time = goal, now
        return True

    def is_stale(self, now):
        return self.goal_time is not None and now - self.goal_time > self.stale_timeout

    def step(self, pan, tilt, now):
        """Velocity command (pan, tilt) in rad/s for the measured joint angles."""
        dt = 0.0 if self.step_time is None else now - self.step_time
        self.step_time = now
        if self.goal is None:
            return 0.0, 0.0
        if dt < 0.0 or dt > 0.5:     # clock restarted or the loop was blocked
            for p in self.pids:
                p.reset()
            dt = 0.0
        use_ff = self.use_feedforward and not self.is_stale(now)
        errors = (wrap_pi(self.goal[0] - pan), self.goal[1] - tilt)
        return tuple(p.update(e, dt, r.rate if use_ff else 0.0)
                     for p, e, r in zip(self.pids, errors, self.rates))

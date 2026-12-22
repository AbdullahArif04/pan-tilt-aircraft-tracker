"""PID controller for one joint (pure Python, no ROS). Error in rad, output in rad/s."""
import math


def wrap_pi(angle):
    """Wrap an angle to [-pi, pi), so the joint always turns the short way."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def clamp(value, limit):
    return max(-limit, min(limit, value))


class PID:
    """out = feedforward + kp*e + ki*integral(e) + kd*de/dt, clamped to +-out_limit.

    - The derivative is low-pass filtered (time constant d_tau) because the target is noisy.
    - Anti-windup: the integral only builds up when the error is already small (i_zone, rad)
      and the output is not saturated, and it is never larger than i_limit (rad/s).
      Otherwise it charges up during a big turn and leaves a slow overshoot.
    """

    def __init__(self, kp, ki=0.0, kd=0.0, out_limit=1.0, i_limit=0.3, i_zone=0.09, d_tau=0.1):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.out_limit, self.i_limit = out_limit, i_limit
        self.i_zone, self.d_tau = i_zone, d_tau
        self.reset()

    def reset(self):
        self.i_term = 0.0        # already multiplied by ki, in rad/s
        self.d_filtered = 0.0    # filtered de/dt
        self.last_error = None

    def update(self, error, dt, feedforward=0.0):
        if dt > 0.0:
            if self.last_error is not None:
                raw = wrap_pi(error - self.last_error) / dt
                self.d_filtered += (raw - self.d_filtered) * dt / (self.d_tau + dt)
            self.last_error = error

        without_i = feedforward + self.kp * error + self.kd * self.d_filtered
        new_i = clamp(self.i_term + self.ki * error * dt, self.i_limit)
        # Accept the new integral unless the output is saturated and it would push further.
        saturated = abs(without_i + new_i) > self.out_limit
        pushes_further = error * (without_i + new_i) > 0.0
        if abs(error) < self.i_zone and not (saturated and pushes_further):
            self.i_term = new_i
        return clamp(without_i + self.i_term, self.out_limit)

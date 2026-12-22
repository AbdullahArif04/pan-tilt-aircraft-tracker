"""Keyboard hold-to-move logic (pure Python, no ROS).

A terminal does not report key releases. Holding a key gives one character,
then a pause (the key-repeat delay, typically 250-600 ms), then a steady
stream of repeats (~30 Hz). HoldAxis treats a key as held until no
character has arrived for:
  - first_timeout  after a single press (must exceed the repeat delay), or
  - repeat_timeout once repeats are flowing (short, so release feels instant).
"""


class HoldAxis:
    """One axis (pan or tilt) driven by a +/- key pair."""

    def __init__(self, first_timeout=0.6, repeat_timeout=0.15):
        self.first_timeout = first_timeout
        self.repeat_timeout = repeat_timeout
        self.direction = 0
        self._last = None
        self._repeating = False

    def press(self, direction, now):
        """Register a key event. direction is +1 or -1."""
        same = (direction == self.direction and self._last is not None
                and now - self._last <= self.first_timeout)
        self._repeating = same
        self.direction = direction
        self._last = now

    def release(self):
        self.direction = 0
        self._last = None
        self._repeating = False

    def update(self, now):
        """Return the current direction (-1, 0, +1), expiring it if stale."""
        if self.direction != 0:
            timeout = self.repeat_timeout if self._repeating else self.first_timeout
            if now - self._last > timeout:
                self.release()
        return self.direction


def step_speed(speed, delta, lo, hi):
    """Change the speed by delta, clamped to [lo, hi]; rounded so 0.1 steps stay clean."""
    return round(min(hi, max(lo, speed + delta)), 3)


def axis_command(direction, speed, position=None, lower=None, upper=None):
    """Velocity command for one axis; zero if it would push past a joint limit."""
    cmd = direction * speed
    if position is not None:
        if upper is not None and cmd > 0 and position >= upper:
            return 0.0
        if lower is not None and cmd < 0 and position <= lower:
            return 0.0
    return float(cmd)

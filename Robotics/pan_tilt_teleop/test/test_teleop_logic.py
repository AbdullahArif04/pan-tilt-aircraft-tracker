import pytest

from pan_tilt_teleop.teleop_logic import HoldAxis, axis_command, step_speed


def test_single_press_survives_repeat_delay():
    ax = HoldAxis(first_timeout=0.6, repeat_timeout=0.15)
    ax.press(+1, 0.0)
    assert ax.update(0.5) == +1     # still inside the terminal repeat delay
    assert ax.update(0.61) == 0     # never repeated -> released


def test_held_key_stops_quickly_after_release():
    ax = HoldAxis(first_timeout=0.6, repeat_timeout=0.15)
    ax.press(+1, 0.0)
    ax.press(+1, 0.5)               # first auto-repeat
    for k in range(1, 10):          # ~30 Hz repeats
        ax.press(+1, 0.5 + k * 0.033)
    t_release = 0.5 + 9 * 0.033
    assert ax.update(t_release + 0.1) == +1
    assert ax.update(t_release + 0.16) == 0


def test_direction_change_is_not_a_repeat():
    ax = HoldAxis(first_timeout=0.6, repeat_timeout=0.15)
    ax.press(+1, 0.0)
    ax.press(+1, 0.5)
    ax.press(-1, 0.55)              # reversed: back to the long first timeout
    assert ax.update(1.0) == -1
    assert ax.update(1.2) == 0


def test_release():
    ax = HoldAxis()
    ax.press(-1, 0.0)
    ax.release()
    assert ax.update(0.01) == 0


def test_step_speed_clamped_and_clean():
    assert step_speed(0.5, 0.1, 0.1, 1.0) == 0.6
    assert step_speed(0.95, 0.1, 0.1, 1.0) == 1.0
    assert step_speed(0.1, -0.1, 0.1, 1.0) == 0.1
    s = 0.1
    for _ in range(5):
        s = step_speed(s, 0.1, 0.1, 1.0)
    assert s == 0.6


@pytest.mark.parametrize('direction, pos, expected', [
    (+1, 0.5, 0.4), (-1, 0.5, -0.4), (0, 0.5, 0.0),
    (+1, 1.58, 0.0),    # at upper limit, can't go further up
    (-1, 1.58, -0.4),   # but can come back down
    (-1, -0.1, 0.0),    # at lower limit
    (+1, None, 0.4)])   # no joint state yet: no clamping
def test_axis_command_limits(direction, pos, expected):
    assert axis_command(direction, 0.4, pos, -0.0873, 1.5708) == pytest.approx(expected)

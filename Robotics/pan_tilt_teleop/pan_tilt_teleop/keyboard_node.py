"""Keyboard teleop for the pan-tilt head (run in its own terminal).

    ros2 run pan_tilt_teleop keyboard
"""
import math
import os
import select
import sys
import termios
import threading
import time
import tty

import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

from pan_tilt_teleop.angles import pan_tilt_to_az_el
from pan_tilt_teleop.teleop_logic import HoldAxis, axis_command, step_speed

KEYMAP = """
Pan-tilt keyboard teleop  (hold a key to move, release to stop)
  A / D : pan left (CCW) / pan right (CW)
  W / S : tilt up / tilt down
  space : stop
  + / - : speed up / down   (= also works as +)
  Q     : quit             (Ctrl-C also works)
Note: a terminal only repeats the last key held, so move one axis at a time.
"""

PAN_KEYS = {'a': +1, 'd': -1}
TILT_KEYS = {'w': +1, 's': -1}


class KeyboardTeleop(Node):

    def __init__(self):
        super().__init__('pan_tilt_keyboard')
        p = self.declare_parameter
        self.cmd_topic = p('command_topic', '/velocity_controller/commands').value
        self.js_topic = p('joint_states_topic', '/pan_tilt/joint_states').value
        self.pan_name = p('pan_joint', 'pan_joint').value
        self.tilt_name = p('tilt_joint', 'tilt_joint').value
        self.speed = float(p('speed', 0.5).value)            # rad/s
        self.speed_step = float(p('speed_step', 0.1).value)
        self.min_speed = float(p('min_speed', 0.1).value)
        self.max_speed = float(p('max_speed', 1.0).value)    # joint velocity limit
        self.rate = float(p('publish_rate', 20.0).value)     # Hz
        first = float(p('first_hold_timeout', 0.6).value)    # s, > terminal repeat delay
        repeat = float(p('repeat_hold_timeout', 0.15).value)  # s, > repeat interval
        self.tilt_lower = math.radians(float(p('tilt_min_deg', -5.0).value))
        self.tilt_upper = math.radians(float(p('tilt_max_deg', 90.0).value))

        self.pan_axis = HoldAxis(first, repeat)
        self.tilt_axis = HoldAxis(first, repeat)
        self.pan = None   # rad, from joint states
        self.tilt = None
        self._lock = threading.Lock()

        self.pub = self.create_publisher(Float64MultiArray, self.cmd_topic, 10)
        self.create_subscription(JointState, self.js_topic, self._on_joint_states, 10)

    def _on_joint_states(self, msg):
        with self._lock:
            for name, pos in zip(msg.name, msg.position):
                if name == self.pan_name:
                    self.pan = pos
                elif name == self.tilt_name:
                    self.tilt = pos

    def joints(self):
        with self._lock:
            return self.pan, self.tilt

    def send(self, pan_vel, tilt_vel):
        self.pub.publish(Float64MultiArray(data=[float(pan_vel), float(tilt_vel)]))

    def handle_key(self, ch, now):
        """Return False to quit."""
        ch = ch.lower()
        if ch in PAN_KEYS:
            self.pan_axis.press(PAN_KEYS[ch], now)
        elif ch in TILT_KEYS:
            self.tilt_axis.press(TILT_KEYS[ch], now)
        elif ch == ' ':
            self.pan_axis.release()
            self.tilt_axis.release()
        elif ch in ('+', '='):
            self.speed = step_speed(self.speed, self.speed_step, self.min_speed, self.max_speed)
        elif ch in ('-', '_'):
            self.speed = step_speed(self.speed, -self.speed_step, self.min_speed, self.max_speed)
        elif ch == 'q':
            return False
        return True

    def commands(self, now):
        pan, tilt = self.joints()
        pan_cmd = axis_command(self.pan_axis.update(now), self.speed)
        tilt_cmd = axis_command(self.tilt_axis.update(now), self.speed,
                                tilt, self.tilt_lower, self.tilt_upper)
        return pan_cmd, tilt_cmd

    def status_line(self, pan_cmd, tilt_cmd):
        pan, tilt = self.joints()
        if pan is None or tilt is None:
            state = f'waiting for {self.js_topic} ...'
        else:
            pan_d, tilt_d = math.degrees(pan), math.degrees(tilt)
            az, el = pan_tilt_to_az_el(pan_d, tilt_d)
            state = (f'pan {pan_d:+8.2f}°  tilt {tilt_d:+7.2f}°  |  '
                     f'az {az:6.2f}°  el {el:+6.2f}°')
        return (f'\r{state}  |  speed {self.speed:.2f} rad/s  '
                f'cmd [{pan_cmd:+.2f}, {tilt_cmd:+.2f}]\033[K')


def run(node):
    fd = sys.stdin.fileno()
    old_attrs = termios.tcgetattr(fd)
    period = 1.0 / node.rate
    zero_sends_left = 0
    last_status = 0.0
    try:
        tty.setcbreak(fd)  # keys arrive immediately, Ctrl-C still works
        while rclpy.ok():
            ready, _, _ = select.select([fd], [], [], period)
            now = time.monotonic()
            if ready:
                for ch in os.read(fd, 64).decode(errors='ignore'):
                    if not node.handle_key(ch, now):
                        return
            pan_cmd, tilt_cmd = node.commands(now)
            if pan_cmd or tilt_cmd:
                node.send(pan_cmd, tilt_cmd)
                zero_sends_left = 3        # stop cleanly when released
            elif zero_sends_left:
                node.send(0.0, 0.0)
                zero_sends_left -= 1       # then go quiet so other publishers can be used
            if now - last_status > 0.1:
                sys.stdout.write(node.status_line(pan_cmd, tilt_cmd))
                sys.stdout.flush()
                last_status = now
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_attrs)
        node.send(0.0, 0.0)
        sys.stdout.write('\nStopped.\n')


def _spin_quietly(executor):
    try:
        executor.spin()
    except ExternalShutdownException:
        pass  # normal on quit: main thread shut the context down


def main(args=None):
    if not sys.stdin.isatty():
        print('pan_tilt_keyboard needs an interactive terminal (run it with ros2 run).')
        return 1
    rclpy.init(args=args)
    node = KeyboardTeleop()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin = threading.Thread(target=_spin_quietly, args=(executor,), daemon=True)
    spin.start()
    print(KEYMAP)
    print(f'Publishing to {node.cmd_topic}, reading {node.js_topic}\n')
    try:
        run(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Shut down the context first: this wakes the spinning thread so it can
        # exit before the process does (otherwise rclpy aborts on exit).
        if rclpy.ok():
            rclpy.shutdown()
        spin.join(timeout=2.0)
        executor.shutdown()
        node.destroy_node()
    return 0


if __name__ == '__main__':
    sys.exit(main())

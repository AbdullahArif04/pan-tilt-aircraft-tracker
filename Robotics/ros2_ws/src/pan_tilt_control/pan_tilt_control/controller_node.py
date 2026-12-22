"""Tracking controller node: target position -> joint velocities, so the head follows the aircraft.

    ros2 run pan_tilt_control controller --ros-args -p target_topic:=/aircraft/predicted

Reads the target (PointStamped, ENU metres) and /pan_tilt/joint_states.
Publishes velocities for the robot and, as TOPICS.md asks, target angles on /pan_tilt/joint_cmd.
"""
import signal
import time

import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

from pan_tilt_control.tracking import DEFAULT_GAINS, DEFAULT_SETTINGS, TrackingController


class ControllerNode(Node):

    def __init__(self):
        super().__init__('pan_tilt_controller')
        p = self.declare_parameter
        target_topic = p('target_topic', '/aircraft/measured').value
        rate = p('control_rate', 50.0).value
        self.joint_timeout = p('joint_timeout', 0.5).value
        settings = {k: p(k, v).value for k, v in DEFAULT_SETTINGS.items()}
        gains = {joint: {k: p(f'{joint}.{k}', v).value for k, v in g.items()}
                 for joint, g in DEFAULT_GAINS.items()}
        self.tracker = TrackingController(gains, **settings)

        # WSL's wall clock can jump by a second; the steady clock never does.
        self.clock = Clock(clock_type=ClockType.STEADY_TIME)

        self.joints = None          # (pan, tilt) in rad
        self.joints_time = None
        self.status = None

        self.vel_pub = self.create_publisher(
            Float64MultiArray, '/velocity_controller/commands', 10)
        self.angle_pub = self.create_publisher(Float64MultiArray, '/pan_tilt/joint_cmd', 10)
        self.create_subscription(JointState, '/pan_tilt/joint_states', self.on_joints, 10)
        self.create_subscription(PointStamped, target_topic, self.on_target, 10)
        self.create_timer(1.0 / rate, self.on_timer, clock=self.clock)
        self.get_logger().info(
            f'tracking {target_topic} at {rate:.0f} Hz, '
            f'feed-forward {"on" if settings["use_feedforward"] else "off"}')

    def now(self):
        return self.clock.now().nanoseconds * 1e-9

    def on_joints(self, msg):
        angles = dict(zip(msg.name, msg.position))
        if 'pan_joint' in angles and 'tilt_joint' in angles:
            self.joints = angles['pan_joint'], angles['tilt_joint']
            self.joints_time = self.now()

    def on_target(self, msg):
        if not self.tracker.set_target(msg.point.x, msg.point.y, msg.point.z, self.now()):
            self.get_logger().warning('ignored an invalid target', throttle_duration_sec=2.0)

    def on_timer(self):
        now = self.now()
        if self.joints is None or now - self.joints_time > self.joint_timeout:
            self.report('no joint states: holding still')
            self.send_velocity(0.0, 0.0)
            return
        velocity = self.tracker.step(*self.joints, now)
        self.send_velocity(*velocity)
        if self.tracker.goal is None:
            self.report('waiting for a target: holding still')
            return
        self.angle_pub.publish(Float64MultiArray(data=list(self.tracker.goal)))
        self.report('target lost: holding the last one' if self.tracker.is_stale(now)
                    else 'tracking')

    def send_velocity(self, pan, tilt):
        self.vel_pub.publish(Float64MultiArray(data=[float(pan), float(tilt)]))

    def report(self, status):
        """Log only when the situation changes."""
        if status != self.status:
            self.status = status
            self.get_logger().info(status)


def main(args=None):
    # Handle Ctrl-C ourselves: the robot keeps its last velocity, so a final zero must go out
    # before ROS shuts down.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    for sig in (signal.SIGINT, signal.SIGTERM):     # also when started from a script with &
        signal.signal(sig, signal.default_int_handler)
    node = ControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)    # a second Ctrl-C must not skip the stop
        node.send_velocity(0.0, 0.0)
        time.sleep(0.1)             # let the message leave
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

"""Fake aircraft circling the head, to test the controller without anyone else's node.

    ros2 run pan_tilt_control dummy_target --ros-args -p period_s:=60.0 -p noise_sigma_m:=10.0

Do not run it together with the real replay node: both publish the same topics.
"""
import math
import random
import time

import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from visualization_msgs.msg import Marker


class DummyTarget(Node):

    def __init__(self):
        super().__init__('dummy_target')
        p = self.declare_parameter
        topic = p('topic', '/aircraft/measured').value
        self.radius = p('radius_m', 6000.0).value
        self.center = p('center_x', 0.0).value, p('center_y', 2000.0).value
        self.altitude = p('altitude_m', 3000.0).value
        self.period = p('period_s', 120.0).value          # seconds per circle
        self.noise = p('noise_sigma_m', 0.0).value
        self.pub = self.create_publisher(PointStamped, topic, 10)
        self.true_pub = self.create_publisher(PointStamped, '/aircraft/true', 10)
        self.marker_pub = self.create_publisher(Marker, '/aircraft/marker', 10)
        self.start = time.monotonic()                      # unlike the wall clock, never jumps
        self.create_timer(0.1, self.tick)                 # 10 Hz, like the replay node
        self.get_logger().info(f'circling on {topic}, one turn per {self.period:.0f} s')

    def tick(self):
        now = self.get_clock().now()
        a = 2.0 * math.pi * (time.monotonic() - self.start) / self.period
        point = (self.center[0] + self.radius * math.cos(a),
                 self.center[1] + self.radius * math.sin(a), self.altitude)
        self.true_pub.publish(self.message(now, point))
        self.pub.publish(self.message(now, [c + random.gauss(0.0, self.noise) for c in point]))
        self.marker_pub.publish(self.marker(now, point))

    @staticmethod
    def marker(now, point):
        """Orange ball for RViz, the same as the replay node draws."""
        m = Marker()
        m.header.stamp = now.to_msg()
        m.header.frame_id = 'enu'
        m.ns, m.type, m.action = 'aircraft', Marker.SPHERE, Marker.ADD
        m.pose.position.x, m.pose.position.y, m.pose.position.z = point
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 300.0
        m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.3, 0.1, 1.0
        return m

    @staticmethod
    def message(now, point):
        m = PointStamped()
        m.header.stamp = now.to_msg()
        m.header.frame_id = 'enu'
        m.point.x, m.point.y, m.point.z = point
        return m


def main(args=None):
    rclpy.init(args=args)
    node = DummyTarget()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

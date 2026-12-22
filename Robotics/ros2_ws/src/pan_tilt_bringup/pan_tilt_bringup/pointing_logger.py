"""Writes the pointing log (CSV) used to measure accuracy.

Listens to the true aircraft position and the actual joint angles, and writes one row per
joint-state message. One file per run: <out_dir>/<method>_<flight>.csv
"""
# file paths and folders
import os

# ROS 2 Python library
import rclpy
# message type for the aircraft's true position
from geometry_msgs.msg import PointStamped
# base class for every ROS node
from rclpy.node import Node
# message type for the head's joint angles
from sensor_msgs.msg import JointState

# the CSV writer and angle maths (no ROS inside)
from pan_tilt_bringup.core import PointingLog


# node that records how well the head points at the aircraft
class PointingLogger(Node):
    def __init__(self):
        # register this node under the name pointing_logger
        super().__init__("pointing_logger")
        self.declare_parameter("method", "pid_only")      # pid_only | kalman | ai
        self.declare_parameter("flight", "demo")           # name used in the file name
        # folder where the logs are saved
        self.declare_parameter("out_dir", os.path.expanduser("~/pointing_logs"))
        # read the method parameter
        method = self.get_parameter("method").value
        # read the flight parameter
        flight = self.get_parameter("flight").value
        # read the folder and expand the ~
        out_dir = os.path.expanduser(self.get_parameter("out_dir").value)
        # create the folder if it does not exist
        os.makedirs(out_dir, exist_ok=True)
        # one file per run, e.g. kalman_turn_001.csv
        path = os.path.join(out_dir, f"{method}_{flight}.csv")
        # open the CSV and write its header row
        self.log = PointingLog(path)
        # no true position received yet
        self.true = None
        # listen to the aircraft's true position
        self.create_subscription(PointStamped, "/aircraft/true", self.on_true, 10)
        # listen to the head's actual pan and tilt angles
        self.create_subscription(JointState, "/pan_tilt/joint_states", self.on_joints, 50)
        # tell the user where the log goes
        self.get_logger().info(f"logging to {path}")

    # called for every true-position message
    def on_true(self, msg):
        # remember the latest true position
        self.true = (msg.point.x, msg.point.y, msg.point.z)

    # called for every joint-state message; one log row per call
    def on_joints(self, msg):
        # skip until we have both a true position and head angles
        if self.true is None or "pan_joint" not in msg.name:
            return
        # map joint name to angle
        pos = dict(zip(msg.name, msg.position))
        # current time in seconds
        t = self.get_clock().now().nanoseconds * 1e-9
        # write true direction and pointing direction as one row
        self.log.add(t, self.true, pos["pan_joint"], pos["tilt_joint"])

    # called on shutdown
    def destroy_node(self):
        # flush and close the CSV file
        self.log.close()
        # report how many rows were saved
        self.get_logger().info(f"wrote {self.log.rows} rows")
        # let ROS finish the shutdown
        super().destroy_node()


# entry point: ros2 run pan_tilt_bringup pointing_logger
def main():
    # start ROS
    rclpy.init()
    # create the logger node
    node = PointingLogger()
    try:
        # keep running and handle messages until Ctrl-C
        rclpy.spin(node)
    # Ctrl-C is the normal way to stop
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    # shut ROS down
    rclpy.try_shutdown()

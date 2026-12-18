"""
Print what the robot knows about itself once a second.

Subscribes to /odom (where the wheels say the robot is and how fast it moves) and to
/scan (the LiDAR) and prints speed, odometry position, heading and the nearest obstacle.
"""

import math

from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import LaserScan

PRINT_PERIOD = 1.0   # seconds between lines


def nearest_obstacle(scan):
    """Return (distance, angle) of the closest valid LiDAR hit, or None if there is none."""
    best = None
    for index, distance in enumerate(scan.ranges):
        if not math.isfinite(distance):
            continue  # no hit at this angle
        if distance < scan.range_min or distance > scan.range_max:
            continue
        if best is None or distance < best[0]:
            best = (distance, scan.angle_min + index * scan.angle_increment)
    return best


def yaw_from_quaternion(q):
    """Return the heading in radians of a planar orientation."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Monitor(Node):
    """Keeps the latest odometry and scan and prints a summary every second."""

    def __init__(self):
        # follow Gazebo's clock like every other node
        super().__init__(
            'monitor', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.odom = None
        self.scan = None
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, 10)
        self.create_timer(PRINT_PERIOD, self.report)

    def on_odom(self, msg):
        """Remember the newest odometry message."""
        self.odom = msg

    def on_scan(self, msg):
        """Remember the newest scan."""
        self.scan = msg

    def report(self):
        """Print one summary line."""
        if self.odom is None:
            self.get_logger().info('waiting for /odom')
            return
        pose = self.odom.pose.pose
        speed = self.odom.twist.twist.linear.x
        heading = math.degrees(yaw_from_quaternion(pose.orientation))
        line = (f'speed {speed:+.2f} m/s  odom x {pose.position.x:+.2f} '
                f'y {pose.position.y:+.2f}  heading {heading:+.0f} deg')
        hit = nearest_obstacle(self.scan) if self.scan is not None else None
        if hit is None:
            line += '  nearest obstacle: none'
        else:
            line += f'  nearest obstacle {hit[0]:.2f} m at {math.degrees(hit[1]):+.0f} deg'
        self.get_logger().info(line)


def main():
    """Run the monitor until Ctrl+C."""
    rclpy.init()
    node = Monitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

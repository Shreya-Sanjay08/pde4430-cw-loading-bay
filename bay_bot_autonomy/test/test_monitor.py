"""Tests for the monitor helpers."""

import math

from bay_bot_autonomy.monitor import nearest_obstacle, yaw_from_quaternion
from geometry_msgs.msg import Quaternion
from sensor_msgs.msg import LaserScan


def make_scan(ranges):
    scan = LaserScan()
    scan.angle_min = -math.pi / 2
    scan.angle_increment = math.pi / 2
    scan.range_min = 0.12
    scan.range_max = 8.0
    scan.ranges = ranges
    return scan


def test_nearest_obstacle_picks_the_smallest_range_and_its_angle():
    distance, angle = nearest_obstacle(make_scan([2.0, 0.7, 3.0]))
    assert distance == 0.7
    assert angle == 0.0


def test_nearest_obstacle_ignores_misses_and_too_close_readings():
    scan = make_scan([float('inf'), 0.05, 4.0])
    assert nearest_obstacle(scan) == (4.0, math.pi / 2)


def test_nearest_obstacle_is_none_without_hits():
    assert nearest_obstacle(make_scan([float('inf'), float('inf')])) is None


def test_yaw_of_a_quarter_turn():
    q = Quaternion(x=0.0, y=0.0, z=math.sin(math.pi / 4), w=math.cos(math.pi / 4))
    assert abs(yaw_from_quaternion(q) - math.pi / 2) < 1e-6

"""Checks on the robot model, run without starting any simulator."""

import math
import os
import xml.etree.ElementTree as ET

import xacro
import yaml

XACRO_FILE = os.path.join(
    os.path.dirname(__file__), '..', 'urdf', 'bay_bot.urdf.xacro')


def load_robot():
    """Expand the xacro file and return the URDF root element."""
    return ET.fromstring(xacro.process_file(XACRO_FILE).toxml())


def test_xacro_expands():
    robot = load_robot()
    assert robot.get('name') == 'bay_bot'


def test_every_joint_links_exist():
    robot = load_robot()
    links = {link.get('name') for link in robot.findall('link')}
    for joint in robot.findall('joint'):
        assert joint.find('parent').get('link') in links
        assert joint.find('child').get('link') in links


def test_physical_links_have_mass_and_collision():
    robot = load_robot()
    for link in robot.findall('link'):
        if link.get('name') == 'base_footprint':
            continue  # this one is only a reference frame
        assert link.find('collision') is not None, link.get('name')
        mass = float(link.find('inertial/mass').get('value'))
        assert mass > 0, link.get('name')


def test_wheel_joints_are_continuous():
    robot = load_robot()
    joints = {j.get('name'): j for j in robot.findall('joint')}
    for name in ('left_wheel_joint', 'right_wheel_joint'):
        assert joints[name].get('type') == 'continuous'


def pusher_extent():
    """Return the front x, full width and top height of the robot in metres."""
    robot = load_robot()
    joints = {j.get('name'): j for j in robot.findall('joint')}
    arm = robot.find("link[@name='left_arm']/collision/geometry/box")
    arm_length, arm_thick, arm_height = [float(v) for v in arm.get('size').split()]
    origin = joints['left_arm_joint'].find('origin')
    x, y, z = [float(v) for v in origin.get('xyz').split()]
    yaw = float(origin.get('rpy').split()[2])
    # far end of the arm and the thickness of its corner
    reach_x = x + arm_length / 2 * math.cos(yaw) + arm_thick / 2 * math.sin(yaw)
    reach_y = y + arm_length / 2 * math.sin(yaw) + arm_thick / 2 * math.cos(yaw)
    # base_link sits 0.05 m (one wheel radius) above the floor
    top = 0.05 + z + arm_height / 2
    return reach_x, 2 * reach_y, top


def test_fits_in_spawn_footprint():
    front, width, _ = pusher_extent()
    length = front + 0.15  # the chassis back is 0.15 m behind its centre
    assert length <= 0.5
    assert width <= 0.5


def test_pusher_is_lower_than_cylinder_height_limit():
    _, _, top = pusher_extent()
    assert top < 0.2


def test_chassis_does_not_touch_the_floor():
    robot = load_robot()
    box = robot.find("link[@name='base_link']/collision/geometry/box")
    height = float(box.get('size').split()[2])
    origin = robot.find("link[@name='base_link']/collision/origin")
    centre = float(origin.get('xyz').split()[2])
    # base_link sits 0.05 m (one wheel radius) above the floor
    underside = 0.05 + centre - height / 2
    assert underside >= 0.02


def test_lidar_is_above_the_pusher_arms():
    robot = load_robot()
    joints = {j.get('name'): j for j in robot.findall('joint')}
    z = float(joints['lidar_joint'].find('origin').get('xyz').split()[2])
    # base_link sits 0.05 m above the floor; the arms top out below 0.2 m
    assert 0.05 + z - 0.02 > pusher_extent()[2]


def test_camera_looks_forward_from_the_front():
    robot = load_robot()
    joints = {j.get('name'): j for j in robot.findall('joint')}
    origin = joints['camera_joint'].find('origin')
    x = float(origin.get('xyz').split()[0])
    assert x > 0
    assert origin.get('rpy').split() == ['0', '0', '0']  # x axis is forward


def test_imu_sensor_publishes_on_imu():
    robot = load_robot()
    sensors = {s.get('name'): s for s in robot.iter('sensor')}
    assert sensors['imu'].get('type') == 'imu'
    assert sensors['imu'].find('topic').text == 'imu'


def test_model_text_can_be_read_as_a_launch_parameter():
    # launch reads robot_description as YAML, which fails on a ": " inside a comment
    yaml.safe_load(xacro.process_file(XACRO_FILE).toxml())

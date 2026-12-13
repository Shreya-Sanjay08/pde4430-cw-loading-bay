"""Show the robot model in RViz with sliders for the wheel joints."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import Command
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('bay_bot_description')
    xacro_file = os.path.join(share, 'urdf', 'bay_bot.urdf.xacro')
    rviz_file = os.path.join(share, 'rviz', 'display.rviz')

    # xacro turns our .xacro file into plain URDF text
    robot_description = Command(['xacro ', xacro_file])

    return LaunchDescription([
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description}],
        ),
        # Sliders to spin the wheels by hand, only for this display check
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_file],
        ),
    ])

"""Start the assessment_bay world and spawn the robot on the start pad."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bay_share = get_package_share_directory('assessment_bay')
    description_share = get_package_share_directory('bay_bot_description')
    xacro_file = os.path.join(description_share, 'urdf', 'bay_bot.urdf.xacro')

    # The supplied launch file starts Gazebo and puts the three objects in the arena
    world = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bay_share, 'launch', 'assessment_bay.launch.py')),
        launch_arguments={'render_engine': LaunchConfiguration('render_engine')}.items(),
    )

    # Publishes the robot model and the TF frames of its links
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': Command(['xacro ', xacro_file]),
            'use_sim_time': True,
        }],
    )

    # Puts the robot on the start pad at (0, -2.6), facing +y (yaw 1.5708)
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', 'bay_bot',
            '-topic', 'robot_description',
            '-x', '0.0', '-y', '-2.6', '-z', '0.02', '-Y', '1.5708',
        ],
        parameters=[{'use_sim_time': True}],
    )

    return LaunchDescription([
        DeclareLaunchArgument('render_engine', default_value='ogre',
                              description='ogre works in the VM'),
        world,
        robot_state_publisher,
        spawn_robot,
    ])

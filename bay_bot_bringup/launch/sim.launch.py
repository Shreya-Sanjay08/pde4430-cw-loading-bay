"""Start the assessment_bay world and spawn the robot on the start pad."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bay_share = get_package_share_directory('assessment_bay')
    description_share = get_package_share_directory('bay_bot_description')
    bringup_share = get_package_share_directory('bay_bot_bringup')
    xacro_file = os.path.join(description_share, 'urdf', 'bay_bot.urdf.xacro')
    controllers_file = os.path.join(bringup_share, 'config', 'controllers.yaml')
    bridge_file = os.path.join(bringup_share, 'config', 'bridge.yaml')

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
            # controllers_file tells the Gazebo plugin where the controller settings are
            'robot_description': Command(
                ['xacro ', xacro_file, ' controllers_file:=', controllers_file]),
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

    # Sends /clock from Gazebo to ROS so nodes can follow simulation time
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{'config_file': bridge_file}],
    )

    # The controllers can only start after the robot exists in Gazebo.
    # joint_state_broadcaster publishes the wheel angles, diff_drive_controller drives.
    joint_state_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster'],
    )

    # The controller listens on /diff_drive_controller/cmd_vel and publishes
    # /diff_drive_controller/odom. Remap them to the usual /cmd_vel and /odom.
    diff_drive_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'diff_drive_controller',
            '--controller-ros-args',
            '-r /diff_drive_controller/cmd_vel:=/cmd_vel '
            '-r /diff_drive_controller/odom:=/odom',
        ],
    )

    # Optional RViz window with the robot, LiDAR scan and camera image
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', os.path.join(bringup_share, 'rviz', 'operate.rviz')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    start_controllers = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_robot,
            on_exit=[joint_state_broadcaster, diff_drive_controller],
        )
    )

    return LaunchDescription([
        DeclareLaunchArgument('render_engine', default_value='ogre',
                              description='ogre works in the VM'),
        DeclareLaunchArgument('rviz', default_value='false',
                              description='true opens RViz with the sensors'),
        world,
        rviz,
        robot_state_publisher,
        bridge,
        spawn_robot,
        start_controllers,
    ])

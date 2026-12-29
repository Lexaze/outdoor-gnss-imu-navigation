"""Gazebo Harmonic world, ROS bridge and robot frames (shared simulation, no autonomy)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('husky_navigation')
    world = os.path.join(
        get_package_share_directory('terrain_perception'), 'worlds', 'rough_terrain.sdf')
    with open(os.path.join(share, 'urdf', 'husky_nav.urdf')) as f:
        urdf = f.read()

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Open the Gazebo window.'),
        DeclareLaunchArgument('world', default_value=world, description='SDF world file.'),
        # Server and window are separate processes: the combined `gz sim <world>` can leave the
        # window waiting for a server that never starts, and then nothing gets a /clock.
        ExecuteProcess(
            cmd=['gz', 'sim', '-s', '-r', '--headless-rendering', LaunchConfiguration('world')],
            output='screen'),
        ExecuteProcess(
            cmd=['gz', 'sim', '-g'], output='screen',
            condition=IfCondition(LaunchConfiguration('gui'))),
        Node(
            package='ros_gz_bridge', executable='parameter_bridge', name='gz_bridge',
            output='screen',
            parameters=[{
                'config_file': os.path.join(share, 'config', 'gz_bridge_nav.yaml'),
                'use_sim_time': True}]),
        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            parameters=[{'robot_description': urdf, 'use_sim_time': True}]),
    ])

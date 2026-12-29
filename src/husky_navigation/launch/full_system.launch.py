"""Integrated pipeline (Task 3.10): simulation + localization + terrain perception + Nav2.

    ros2 launch husky_navigation full_system.launch.py
    ros2 launch husky_navigation full_system.launch.py localization:=external   # Person 1's EKF
    ros2 launch husky_navigation full_system.launch.py terrain_aware:=false     # comparison run
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('husky_navigation')
    terrain_share = get_package_share_directory('terrain_perception')

    def include(name, **args):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', name)),
            launch_arguments=args.items())

    # Person 1's module replaces this group; it must provide map -> odom -> base_link
    # and /odometry/filtered.
    standin = GroupAction(
        condition=LaunchConfigurationEquals('localization', 'standin'),
        actions=[
            Node(
                package='robot_localization', executable='ekf_node', name='ekf_filter_node',
                output='screen',
                parameters=[os.path.join(share, 'config', 'ekf_standin.yaml')]),
            Node(
                package='tf2_ros', executable='static_transform_publisher',
                name='map_to_odom_standin',
                arguments=['--frame-id', 'map', '--child-frame-id', 'odom']),
        ])

    terrain = Node(
        package='terrain_perception', executable='terrain_perception_node',
        name='terrain_perception_node', output='screen',
        parameters=[
            os.path.join(terrain_share, 'config', 'terrain_perception.yaml'),
            {
                'input_cloud_topic': '/lidar/points',
                'target_frame': 'odom',
                'use_sim_time': True,
                # The fallback would write sensor-frame points into the persistent map.
                'allow_tf_fallback': False,
                # Nav2's inflation layer adds the safety margin; doing it twice traps the robot.
                'obstacle_inflation_cells': 0,
            },
        ])

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Open the Gazebo window.'),
        DeclareLaunchArgument('rviz', default_value='true', description='Open RViz.'),
        DeclareLaunchArgument('terrain_aware', default_value='true'),
        DeclareLaunchArgument(
            'localization', default_value='standin', choices=['standin', 'external'],
            description='standin: wheel + IMU EKF; external: started separately (Person 1).'),
        include('simulation.launch.py', gui=LaunchConfiguration('gui')),
        standin,
        terrain,
        include('navigation.launch.py', terrain_aware=LaunchConfiguration('terrain_aware')),
        Node(
            package='rviz2', executable='rviz2', name='rviz2',
            arguments=['-d', os.path.join(share, 'rviz', 'navigation.rviz')],
            parameters=[{'use_sim_time': True}],
            condition=IfCondition(LaunchConfiguration('rviz'))),
    ])

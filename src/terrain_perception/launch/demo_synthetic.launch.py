"""Standalone demo launch (no Docker or Gazebo required).

Runs synthetic_lidar_node + terrain_perception_node + optional RViz2 so Person 2
can visually inspect preprocessing, ground segmentation, elevation, slope,
roughness, and traversability maps right on native ROS 2 Humble.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('terrain_perception')
    default_params = os.path.join(pkg_share, 'config', 'terrain_perception.yaml')
    default_rviz = os.path.join(pkg_share, 'rviz', 'terrain_perception.rviz')

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'scenario',
                default_value='dev',
                description="Synthetic terrain scenario: 'dev' or 'unseen'.",
            ),
            DeclareLaunchArgument(
                'rviz',
                default_value='true',
                description='Launch RViz2 for live visualization.',
            ),
            Node(
                package='terrain_perception',
                executable='synthetic_lidar_node',
                name='synthetic_lidar_node',
                output='screen',
                parameters=[
                    {
                        'output_topic': '/points',
                        'frame_id': 'odom',
                        'scenario': LaunchConfiguration('scenario'),
                        'publish_rate_hz': 1.0,
                    }
                ],
            ),
            Node(
                package='terrain_perception',
                executable='terrain_perception_node',
                name='terrain_perception_node',
                output='screen',
                parameters=[
                    default_params,
                    {
                        'input_cloud_topic': '/points',
                        'target_frame': 'odom',
                        'use_tf': False,
                        'use_sim_time': False,
                    },
                ],
            ),
            Node(
                package='rviz2',
                executable='rviz2',
                name='rviz2',
                arguments=['-d', default_rviz],
                condition=IfCondition(LaunchConfiguration('rviz')),
            ),
        ]
    )

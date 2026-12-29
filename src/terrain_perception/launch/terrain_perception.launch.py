"""Launch the Person 2 terrain_perception node (for Gazebo or real 3D LiDAR)."""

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
                'params_file',
                default_value=default_params,
                description='Path to terrain_perception YAML parameters.',
            ),
            DeclareLaunchArgument(
                'input_cloud_topic',
                default_value='/points',
                description='Incoming 3D LiDAR PointCloud2 topic.',
            ),
            DeclareLaunchArgument(
                'target_frame',
                default_value='odom',
                description='Fixed frame used to accumulate the terrain map.',
            ),
            DeclareLaunchArgument(
                'use_sim_time',
                default_value='true',
                description='Use Gazebo /clock simulation time.',
            ),
            DeclareLaunchArgument(
                'rviz',
                default_value='false',
                description='Open RViz2 with the terrain perception display config.',
            ),
            Node(
                package='terrain_perception',
                executable='terrain_perception_node',
                name='terrain_perception_node',
                output='screen',
                parameters=[
                    LaunchConfiguration('params_file'),
                    {
                        'input_cloud_topic': LaunchConfiguration('input_cloud_topic'),
                        'target_frame': LaunchConfiguration('target_frame'),
                        'use_sim_time': LaunchConfiguration('use_sim_time'),
                    },
                ],
            ),
            Node(
                package='rviz2',
                executable='rviz2',
                name='rviz2',
                arguments=['-d', default_rviz],
                condition=IfCondition(LaunchConfiguration('rviz')),
                parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
            ),
        ]
    )

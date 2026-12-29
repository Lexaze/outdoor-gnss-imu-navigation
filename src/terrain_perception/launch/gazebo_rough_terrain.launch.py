"""Launch native Gazebo Harmonic rough-terrain simulation + terrain_perception (no Docker)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('terrain_perception')
    default_world = os.path.join(pkg_share, 'worlds', 'rough_terrain.sdf')
    default_bridge = os.path.join(pkg_share, 'config', 'gz_bridge.yaml')
    default_params = os.path.join(pkg_share, 'config', 'terrain_perception.yaml')
    default_rviz = os.path.join(pkg_share, 'rviz', 'terrain_perception.rviz')

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'world',
                default_value=default_world,
                description='Path to Gazebo Harmonic SDF world file.',
            ),
            DeclareLaunchArgument(
                'gui',
                default_value='true',
                description='Launch Gazebo Harmonic GUI window.',
            ),
            DeclareLaunchArgument(
                'rviz',
                default_value='true',
                description='Launch RViz2 with terrain perception displays.',
            ),
            # Gazebo Harmonic (GUI mode)
            ExecuteProcess(
                cmd=['gz', 'sim', '-r', LaunchConfiguration('world')],
                output='screen',
                condition=IfCondition(LaunchConfiguration('gui')),
            ),
            # Gazebo Harmonic (headless server-only mode)
            ExecuteProcess(
                cmd=['gz', 'sim', '-s', '-r', LaunchConfiguration('world')],
                output='screen',
                condition=UnlessCondition(LaunchConfiguration('gui')),
            ),
            # Bridge Gazebo Harmonic topics (gz.msgs.*) to ROS 2
            Node(
                package='ros_gz_bridge',
                executable='parameter_bridge',
                name='gz_bridge',
                output='screen',
                parameters=[{'config_file': default_bridge}],
            ),
            # Static TF matching the 3D gpu_lidar mount on husky_a200_sim (z = 0.50 m)
            Node(
                package='tf2_ros',
                executable='static_transform_publisher',
                name='lidar_static_tf',
                arguments=['0', '0', '0.50', '0', '0', '0', 'base_link', 'lidar3d_link'],
                parameters=[{'use_sim_time': True}],
            ),
            # Terrain perception pipeline
            Node(
                package='terrain_perception',
                executable='terrain_perception_node',
                name='terrain_perception_node',
                output='screen',
                parameters=[
                    default_params,
                    {
                        'input_cloud_topic': '/lidar/points',
                        'target_frame': 'odom',
                        'use_tf': True,
                        'use_sim_time': True,
                    },
                ],
            ),
            # Optional RViz2
            Node(
                package='rviz2',
                executable='rviz2',
                name='rviz2',
                arguments=['-d', default_rviz],
                condition=IfCondition(LaunchConfiguration('rviz')),
                parameters=[{'use_sim_time': True}],
            ),
        ]
    )

"""Nav2 with the Husky configuration. Needs map -> odom -> base_link and the terrain topics."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    share = get_package_share_directory('husky_navigation')
    terrain_aware = LaunchConfiguration('terrain_aware')
    params = RewrittenYaml(
        source_file=LaunchConfiguration('params_file'),
        param_rewrites={
            'global_costmap.global_costmap.ros__parameters.terrain_layer.enabled': terrain_aware,
        },
        convert_types=True)

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file', default_value=os.path.join(share, 'config', 'nav2_params.yaml')),
        DeclareLaunchArgument(
            'terrain_aware', default_value='true',
            description='Use /traversability_map in the global costmap (false = obstacles only).'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('nav2_bringup'), 'launch', 'navigation_launch.py')),
            launch_arguments={'params_file': params, 'use_sim_time': 'true'}.items()),
    ])

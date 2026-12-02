from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from fast_lio_sam.bringup import mapping_config


def generate_launch_description():
    config = mapping_config()
    with config.open() as stream:
        root = yaml.safe_load(stream)['fast_lio_sam']['ros__parameters']['map_path']
    rviz = Path(get_package_share_directory('fast_lio_sam')) / 'rviz_cfg/map_ros2.rviz'
    return LaunchDescription([
        DeclareLaunchArgument('map_path', default_value=root),
        DeclareLaunchArgument('map_name', default_value=''),
        DeclareLaunchArgument('start_rviz', default_value='true', choices=['true', 'false']),
        Node(package='fast_lio_sam', executable='fastlio_sam_ros2', prefix=['stdbuf -o L'],
             output='screen', sigterm_timeout='120', parameters=[str(config), {
                 'showOptimizedPose': True, 'globalMapVisualizationSearchRadius': 1000.,
                 'globalMapVisualizationPoseDensity': 3., 'globalMapVisualizationLeafSize': .2,
                 'map_name': ParameterValue(LaunchConfiguration('map_name'), value_type=str),
                 'map_path': ParameterValue(LaunchConfiguration('map_path'), value_type=str),
             }]),
        Node(package='rviz2', executable='rviz2', arguments=['-d', str(rviz)],
             condition=IfCondition(LaunchConfiguration('start_rviz'))),
    ])

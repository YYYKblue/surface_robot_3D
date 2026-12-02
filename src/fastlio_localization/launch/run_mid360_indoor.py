import os
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, LogInfo, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from fastlio_localization.bringup import localization_node, mounting_file, mounting_node

def generate_launch_description():
    config = os.path.join(get_package_share_directory('fastlio_localization'), 'config', 'ros2_mid360_indoor.yaml')
    rviz_config = os.path.join(get_package_share_directory('fastlio_localization'), 'rviz_cfg', 'localization_ros2.rviz')
    with open(config, encoding='utf-8') as stream:
        default_map_path = yaml.safe_load(stream)['fastlio_localization']['ros__parameters']['map_path']

    fastlio_localization = localization_node(config=config, parameters=[{
        'map_name': ParameterValue(LaunchConfiguration('map_name'), value_type=str),
        'map_path': ParameterValue(LaunchConfiguration('map_path'), value_type=str),
    }])
    rviz2 = Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_config],
                 condition=IfCondition(LaunchConfiguration('start_rviz')))
    with mounting_file().open(encoding='utf-8') as stream:
        static_tf = mounting_node(yaml.safe_load(stream), {})
    return LaunchDescription([
        DeclareLaunchArgument(
            "map_name",
            default_value="",
            description="Map directory under map_path; required when multiple maps exist. Leave empty to auto-select the only map.",
        ),
        DeclareLaunchArgument('map_path', default_value=str(default_map_path),
                              description='Root directory containing the selected map.'),
        DeclareLaunchArgument('start_rviz', default_value='true', choices=['true', 'false']),
        RegisterEventHandler(OnProcessExit(target_action=fastlio_localization,
            on_exit=lambda event, context: [] if context.is_shutdown else [
                LogInfo(msg=f'FAST-LIO localization exited with code {event.returncode}; ending localization launch.'),
                EmitEvent(event=Shutdown(reason=f'FAST-LIO exited ({event.returncode})'))])),
        static_tf,
        fastlio_localization,
        rviz2,
    ])

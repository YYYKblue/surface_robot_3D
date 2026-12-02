from pathlib import Path
import math

from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node


def mounting_file():
    return Path(get_package_share_directory('fastlio_localization')) / 'config/lidar_mounting.yaml'


def mounting_node(mounting, parameters, name='static_tf_publisher'):
    args = []
    for key in ('x', 'y', 'z', 'roll', 'pitch', 'yaw'):
        value = float(mounting[key])
        if not math.isfinite(value):
            raise ValueError(f'invalid lidar mounting {key}')
        args.extend(('--' + key, str(value)))
    args.extend(('--frame-id', mounting['base_frame'], '--child-frame-id', mounting['lidar_frame']))
    return Node(package='tf2_ros', executable='static_transform_publisher', name=name,
                arguments=args, parameters=[parameters])


def localization_node(parameters, *, config=None, remappings=()):
    config = config or str(Path(get_package_share_directory('fastlio_localization')) /
                           'config/ros2_mid360_indoor.yaml')
    return Node(package='fastlio_localization', executable='fastlio_localization_ros2',
                name='fastlio_localization', output='screen', prefix=['stdbuf -o L'],
                parameters=[config, *parameters], remappings=list(remappings))

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    settings = {
        'serial_port': ('/dev/serial/by-path/platform-3610000.usb-usb-0:2.4:1.0-port0', str),
        'serial_enabled': ('true', bool), 'output_enabled': ('false', bool),
        'under_model': ('auto', str), 'ui_enabled': ('true', bool), 'start_under': ('true', bool), 'under_config': ('', str),
    }
    declarations = [DeclareLaunchArgument(key, default_value=value) for key, (value, _) in settings.items()]
    params = {key: ParameterValue(LaunchConfiguration(key), value_type=kind) for key, (_, kind) in settings.items()}
    return LaunchDescription(declarations + [
        Node(package='h7_rs485_bridge', executable='fleet_bridge', name='pool_h7_bridge',
             parameters=[params], output='screen'),
    ])

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from livox_ros_driver2.bringup import lidar_node


def start_driver(context):
    def value(key):
        return LaunchConfiguration(key).perform(context)

    return [lidar_node(value('lidar_config'), value('cloud_topic'), value('imu_topic'),
                       value('frame_id'), {'use_sim_time': False})]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('lidar_config', default_value=''),
        DeclareLaunchArgument('cloud_topic', default_value='/livox/lidar'),
        DeclareLaunchArgument('imu_topic', default_value='/livox/imu'),
        DeclareLaunchArgument('frame_id', default_value='livox_frame'),
        OpaqueFunction(function=start_driver),
    ])

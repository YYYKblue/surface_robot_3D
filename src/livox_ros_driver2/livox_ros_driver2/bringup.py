from pathlib import Path
import shlex
import sys

from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node


def lidar_node(config, cloud_topic, imu_topic, sensor, sim):
    driver_share = Path(get_package_share_directory("livox_ros_driver2"))
    driver_config = config or str(driver_share/"config/MID360s_config.json")
    if not Path(driver_config).is_file():
        raise ValueError("MID360 JSON configuration not found")
    return Node(package="livox_ros_driver2", executable="livox_ros_driver2_node",
        prefix=[shlex.join([sys.executable, '-m', 'livox_ros_driver2.lidar_guard',
                            '--config', driver_config, '--'])],
        respawn=True, respawn_delay=5., sigterm_timeout='12', sigkill_timeout='3',
        name="livox_lidar_publisher", output="screen", parameters=[sim, {
            "xfer_format": 1, "multi_topic": 0, "data_src": 0, "publish_freq": 10.,
            "output_data_type": 0, "frame_id": sensor, "user_config_path": driver_config,
            "cmdline_input_bd_code": "livox0000000001"}],
        remappings=[("/livox/lidar", cloud_topic), ("/livox/imu", imu_topic)])

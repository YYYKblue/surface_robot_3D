"""MID360 mapping entry points for terminal launch and the operator process supervisor."""
import json
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory


def mapping_config():
    return Path(get_package_share_directory('fast_lio_sam')) / 'config/ros2_mid360.yaml'


def mapping_command(map_root, map_name):
    # The gateway owns the mapper PID so SIGINT waits for map saving and its real exit code.
    executable = Path(get_package_prefix('fast_lio_sam')) / 'lib/fast_lio_sam/fastlio_sam_ros2'
    config = mapping_config()
    if not executable.is_file() or not config.is_file():
        raise ValueError('FAST-LIO 建图程序或配置未安装')
    return [str(executable), '--ros-args', '--params-file', str(config),
            '-p', 'map_path:=' + json.dumps(str(map_root), ensure_ascii=False),
            '-p', 'map_name:=' + json.dumps(map_name, ensure_ascii=False),
            '-p', 'save_globalmap_en:=true', '-p', 'save_pgm:=true', '-p', 'showOptimizedPose:=true']

#!/usr/bin/env bash
# Run the synchronized Python sources with the workspace's existing ROS interfaces.
set -e

robot_package="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
robot_workspace="$(cd -- "$robot_package/../.." && pwd)"
if [ ! -f "$robot_workspace/install/local_setup.bash" ]; then
  printf '%s\n' 'Missing installed ROS interfaces: install/local_setup.bash' >&2
  exit 1
fi

source /opt/ros/humble/setup.bash
source "$robot_workspace/install/local_setup.bash"
export PYTHONPATH="$robot_workspace/src/h7_rs485_bridge/surface/H7_boat_nano_bradge/rs485:$robot_package:$robot_workspace/src/h7_rs485_bridge/underwater/black/H7_under_nano_bradge:$robot_workspace/src/h7_underwater_motion:$robot_workspace/src/h7_surface_coverage:$robot_workspace/src/fastlio_localization:$robot_workspace/src/fast_lio_sam:$robot_workspace/src/livox_ros_driver2${PYTHONPATH:+:$PYTHONPATH}"
export PYTHONDONTWRITEBYTECODE=1
cd -- "$robot_workspace"

# The absolute source launch and PYTHONPATH avoid stale installed launch/Python
# copies after rsync. Generated ROS messages and the lidar binary remain installed.
# Use robot_bringup's hardware defaults, exactly like docs/总.md. The YAML's
# disabled standalone-node defaults must not override the integrated ROS launch.
# Explicit caller overrides remain last (e.g. serial_enabled:=false for tests).
exec ros2 launch "$robot_package/launch/robot_bringup.launch.py" \
  "bridge_config:=$robot_package/config/h7_bridge.yaml" \
  start_under:=true \
  start_ui:=true \
  "ui_workspace:=$robot_workspace" \
  "under_config:=$robot_workspace/src/h7_rs485_bridge/underwater/black/H7_under_nano_bradge/config.json" \
  "$@"

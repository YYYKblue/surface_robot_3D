#!/usr/bin/env bash
set -eu
case "${1:-humble}" in
  humble|ROS2|jazzy) ;;
  *) echo "Usage: bash build.sh [humble|ROS2|jazzy]" >&2; exit 2 ;;
esac
cd -- "$(dirname -- "$0")/../.."
exec colcon build --base-paths src --packages-up-to livox_ros_driver2

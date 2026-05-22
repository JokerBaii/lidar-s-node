#!/usr/bin/env bash
set -euo pipefail

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"

set +u
source /opt/ros/humble/setup.bash
source "${WS_DIR}/install/setup.bash"
set -u

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-10}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-0}"

exec ros2 launch mapping_runtime_pkg mapping.launch.py \
  launch_livox:="${LAUNCH_LIVOX:-true}" \
  launch_fastlivo:="${LAUNCH_FASTLIVO:-true}" \
  launch_depth_camera:="${LAUNCH_DEPTH_CAMERA:-false}" \
  fastlivo_params_file:="${FASTLIVO_PARAMS_FILE:-}" \
  fastlivo_camera_params_file:="${FASTLIVO_CAMERA_PARAMS_FILE:-}" \
  fastlivo_use_rviz:="${FASTLIVO_USE_RVIZ:-false}" \
  "$@"

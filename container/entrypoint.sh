#!/usr/bin/env bash
set -e

WS_DIR="${WS_DIR:-/workspace/multi_sensor_mapping_ws}"

source /opt/ros/humble/setup.bash
if [[ -f "${WS_DIR}/install/setup.bash" ]]; then
  source "${WS_DIR}/install/setup.bash"
fi

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-10}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-0}"

if [[ $# -gt 0 ]]; then
  exec "$@"
fi

case "${ROLE:-shell}" in
  fedora)
    exec ros2 launch sensor_bringup sensor_bringup.launch.py \
      use_sim_time:="${USE_SIM_TIME:-false}"
    ;;
  ubuntu)
    exec ros2 launch mapping_bringup ubuntu_mapping.launch.py \
      launch_livox:="${LAUNCH_LIVOX:-true}" \
      launch_fastlio:="${LAUNCH_FASTLIO:-true}" \
      fastlio_rviz:="${FASTLIO_RVIZ:-false}" \
      use_sim_time:="${USE_SIM_TIME:-false}"
    ;;
  windows)
    exec ros2 launch model_bridge_pkg model_bridge.launch.py \
      use_sim_time:="${USE_SIM_TIME:-false}"
    ;;
  all)
    exec ros2 launch mapping_bringup all_in_one.launch.py \
      launch_livox:="${LAUNCH_LIVOX:-false}" \
      launch_fastlio:="${LAUNCH_FASTLIO:-false}" \
      fastlio_rviz:="${FASTLIO_RVIZ:-false}" \
      use_sim_time:="${USE_SIM_TIME:-false}"
    ;;
  shell|bash)
    exec bash
    ;;
  *)
    echo "Unknown ROLE='${ROLE}'. Use fedora, ubuntu, windows, all, or shell." >&2
    exit 2
    ;;
esac

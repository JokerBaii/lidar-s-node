#!/usr/bin/env bash
set -euo pipefail

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"

ROLE="${1:-send}"
if [[ $# -gt 0 ]]; then
  shift
fi

POINT_CLOUD_TOPIC="${POINT_CLOUD_TOPIC:-/fusion/cloud/fused}"
ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-10}"
RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-0}"

usage() {
  cat <<EOF
Usage:
  $0 [send|view|hz|list|doctor|multicast-send|multicast-recv] [extra args]

Default:
  $0 send

Examples:
  # Sending computer: start the fusion point cloud publisher.
  $0

  # Receiving computer: open RViz if available, otherwise print topic rate.
  $0 view

  # Receiving computer: only check point cloud rate.
  $0 hz

Environment:
  POINT_CLOUD_TOPIC=${POINT_CLOUD_TOPIC}
  ROS_DOMAIN_ID=${ROS_DOMAIN_ID}
  RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION}
  ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY}
EOF
}

source_ros() {
  local setup_file=""

  if [[ -n "${ROS_DISTRO:-}" && -f "/opt/ros/${ROS_DISTRO}/setup.bash" ]]; then
    setup_file="/opt/ros/${ROS_DISTRO}/setup.bash"
  elif [[ -f "/opt/ros/humble/setup.bash" ]]; then
    setup_file="/opt/ros/humble/setup.bash"
  else
    setup_file="$(find /opt/ros -maxdepth 2 -name setup.bash 2>/dev/null | sort | tail -n 1 || true)"
  fi

  if [[ -z "${setup_file}" || ! -f "${setup_file}" ]]; then
    echo "ERROR: Cannot find ROS2 setup.bash under /opt/ros." >&2
    exit 1
  fi

  set +u
  # shellcheck source=/dev/null
  source "${setup_file}"
  set -u
}

require_workspace() {
  if [[ ! -f "${WS_DIR}/install/setup.bash" ]]; then
    echo "ERROR: ${WS_DIR}/install/setup.bash does not exist." >&2
    echo "Build the workspace first: colcon build --symlink-install" >&2
    exit 1
  fi

  set +u
  # shellcheck source=/dev/null
  source "${WS_DIR}/install/setup.bash"
  set -u
}

maybe_source_workspace() {
  if [[ -f "${WS_DIR}/install/setup.bash" ]]; then
    set +u
    # shellcheck source=/dev/null
    source "${WS_DIR}/install/setup.bash"
    set -u
  fi
}

print_config() {
  cat <<EOF
ROS network config:
  workspace: ${WS_DIR}
  topic: ${POINT_CLOUD_TOPIC}
  ROS_DOMAIN_ID: ${ROS_DOMAIN_ID}
  RMW_IMPLEMENTATION: ${RMW_IMPLEMENTATION}
  ROS_LOCALHOST_ONLY: ${ROS_LOCALHOST_ONLY}

EOF
}

export ROS_DOMAIN_ID
export RMW_IMPLEMENTATION
export ROS_LOCALHOST_ONLY

case "${ROLE}" in
  -h|--help|help)
    usage
    exit 0
    ;;
esac

source_ros

case "${ROLE}" in
  send)
    require_workspace
    print_config
    exec ros2 launch cloud_fusion_pkg cloud_fusion.launch.py "$@"
    ;;
  view)
    maybe_source_workspace
    print_config
    if command -v rviz2 >/dev/null 2>&1 && [[ -n "${DISPLAY:-}" ]]; then
      exec rviz2 "$@"
    fi
    echo "RViz is not available in this terminal; falling back to topic rate."
    exec ros2 topic hz "${POINT_CLOUD_TOPIC}" "$@"
    ;;
  hz)
    maybe_source_workspace
    print_config
    exec ros2 topic hz "${POINT_CLOUD_TOPIC}" "$@"
    ;;
  list)
    maybe_source_workspace
    print_config
    exec ros2 topic list "$@"
    ;;
  doctor)
    maybe_source_workspace
    print_config
    echo "Local interfaces:"
    ip -brief addr || true
    echo
    echo "ROS topics:"
    ros2 topic list || true
    cat <<EOF

If the other computer cannot see this topic:
  1. Use the same ROS_DOMAIN_ID on both computers.
  2. Keep ROS_LOCALHOST_ONLY=0 on both computers.
  3. Put both computers on the same network.
  4. Temporarily test firewall rules if multicast discovery is blocked.
EOF
    ;;
  multicast-send)
    maybe_source_workspace
    print_config
    exec ros2 multicast send "$@"
    ;;
  multicast-recv)
    maybe_source_workspace
    print_config
    exec ros2 multicast receive "$@"
    ;;
  *)
    echo "ERROR: unknown mode '${ROLE}'." >&2
    echo >&2
    usage >&2
    exit 2
    ;;
esac

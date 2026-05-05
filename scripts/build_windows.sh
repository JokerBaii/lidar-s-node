#!/usr/bin/env bash
set -euo pipefail

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

strip_workspace_prefixes() {
  local var_name="$1"
  local value="${!var_name:-}"
  local kept=()
  local part

  IFS=':' read -r -a parts <<< "$value"
  for part in "${parts[@]}"; do
    [[ -z "$part" ]] && continue
    [[ "$part" == "$WS_DIR"/install* ]] && continue
    kept+=("$part")
  done

  local joined=""
  for part in "${kept[@]}"; do
    if [[ -z "$joined" ]]; then
      joined="$part"
    else
      joined="$joined:$part"
    fi
  done

  export "$var_name=$joined"
}

strip_workspace_prefixes AMENT_PREFIX_PATH
strip_workspace_prefixes CMAKE_PREFIX_PATH
strip_workspace_prefixes COLCON_PREFIX_PATH

set +u
source /opt/ros/humble/setup.bash
set -u

cd "$WS_DIR"
colcon build \
  --base-paths src/ubuntu/robot_interfaces src/windows \
  --symlink-install \
  --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON

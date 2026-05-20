#!/usr/bin/env bash
set -euo pipefail

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"

SELF_PACKAGES=(
  robot_interfaces
  boundary_witness_mesh
  depth_camera_pkg
  sensor_bringup
  cloud_processing_pkg
  cloud_fusion_pkg
  system_manager_pkg
  mapping_bringup
  model_bridge_pkg
)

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
  --base-paths src/interfaces src/sensors src/mapping src/bridge src/third_party \
  --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON

colcon test-result --delete-yes >/dev/null 2>&1 || true

colcon test \
  --base-paths src/interfaces src/sensors src/mapping src/bridge src/third_party \
  --packages-select "${SELF_PACKAGES[@]}" \
  --event-handlers console_direct+

colcon test-result --verbose

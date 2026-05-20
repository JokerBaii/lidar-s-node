#!/usr/bin/env bash
set -euo pipefail

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
PROFILE="all"
if [[ $# -gt 0 && "$1" != -* ]]; then
  PROFILE="$1"
  shift
fi

usage() {
  cat <<EOF
Usage:
  $0 [all|interfaces|sensors|mapping|bridge|third_party]
EOF
}

if [[ "${1:-}" == "-h" || "${1:-}" == "--help" || "${1:-}" == "help" ]]; then
  usage
  exit 0
fi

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

case "$PROFILE" in
  all)
    base_paths=(src/interfaces src/sensors src/mapping src/bridge src/third_party)
    ;;
  interfaces)
    base_paths=(src/interfaces)
    ;;
  sensors)
    base_paths=(src/interfaces src/sensors)
    ;;
  mapping)
    base_paths=(src/interfaces src/mapping src/bridge src/third_party)
    ;;
  bridge)
    base_paths=(src/interfaces src/bridge)
    ;;
  third_party)
    base_paths=(src/third_party)
    ;;
  -h|--help|help)
    usage
    exit 0
    ;;
  *)
    echo "ERROR: unknown compile profile '${PROFILE}'." >&2
    usage >&2
    exit 2
    ;;
esac

colcon build \
  --base-paths "${base_paths[@]}" \
  "$@" \
  --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON

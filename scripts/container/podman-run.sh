#!/usr/bin/env bash
set -euo pipefail

ROLE="${1:-shell}"
IMAGE="${IMAGE:-multi-sensor-mapping:humble}"

common_args=(
  --rm
  -it
  --network=host
  --ipc=host
  --userns=keep-id
  --security-opt
  label=disable
  -e
  "ROLE=${ROLE}"
  -e
  "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-10}"
  -e
  "RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
  -e
  "ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-0}"
)

x11_args=()
if [[ "${ENABLE_X11:-auto}" != "false" && -n "${DISPLAY:-}" && -d /tmp/.X11-unix ]]; then
  if command -v xhost >/dev/null 2>&1; then
    xhost "+SI:localuser:$(id -un)" >/dev/null || echo "Warning: xhost authorization failed; GUI apps may not open." >&2
  else
    echo "Warning: xhost not found; GUI apps may not open." >&2
  fi

  x11_args=(
    -e
    "DISPLAY=${DISPLAY}"
    -e
    "XAUTHORITY="
    -e
    "QT_QPA_PLATFORM=xcb"
    -e
    "QT_X11_NO_MITSHM=1"
    -e
    "GDK_BACKEND=x11"
    -e
    "LIBGL_ALWAYS_SOFTWARE=${LIBGL_ALWAYS_SOFTWARE:-1}"
    -v
    /tmp/.X11-unix:/tmp/.X11-unix:ro
  )
fi

case "$ROLE" in
  sensors|mapping)
    exec podman run \
      "${common_args[@]}" \
      "${x11_args[@]}" \
      --privileged \
      -v /dev:/dev \
      -e "LAUNCH_LIVOX=${LAUNCH_LIVOX:-true}" \
      -e "LAUNCH_FASTLIVO=${LAUNCH_FASTLIVO:-true}" \
      -e "LAUNCH_MODEL_BRIDGE=${LAUNCH_MODEL_BRIDGE:-true}" \
      -e "FASTLIVO_PARAMS_FILE=${FASTLIVO_PARAMS_FILE:-}" \
      -e "FASTLIVO_CAMERA_PARAMS_FILE=${FASTLIVO_CAMERA_PARAMS_FILE:-}" \
      -e "FASTLIVO_USE_RVIZ=${FASTLIVO_USE_RVIZ:-false}" \
      "$IMAGE"
    ;;
  bridge|all|shell|bash)
    exec podman run \
      "${common_args[@]}" \
      "${x11_args[@]}" \
      -e "LAUNCH_LIVOX=${LAUNCH_LIVOX:-false}" \
      -e "LAUNCH_FASTLIVO=${LAUNCH_FASTLIVO:-false}" \
      -e "FASTLIVO_PARAMS_FILE=${FASTLIVO_PARAMS_FILE:-}" \
      -e "FASTLIVO_CAMERA_PARAMS_FILE=${FASTLIVO_CAMERA_PARAMS_FILE:-}" \
      -e "FASTLIVO_USE_RVIZ=${FASTLIVO_USE_RVIZ:-false}" \
      "$IMAGE"
    ;;
  *)
    echo "Usage: $0 [sensors|mapping|bridge|all|shell]" >&2
    exit 2
    ;;
esac

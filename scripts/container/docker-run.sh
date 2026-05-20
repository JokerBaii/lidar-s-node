#!/usr/bin/env bash
set -euo pipefail

ROLE="${1:-shell}"
IMAGE="${IMAGE:-multi-sensor-mapping:humble}"

case "$ROLE" in
  sensors|mapping)
    exec docker run --rm -it \
      --net=host \
      --ipc=host \
      --privileged \
      -v /dev:/dev \
      -e ROLE="$ROLE" \
      -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-10}" \
      -e RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}" \
      -e ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-0}" \
      -e LAUNCH_LIVOX="${LAUNCH_LIVOX:-true}" \
      -e LAUNCH_FASTLIVO="${LAUNCH_FASTLIVO:-true}" \
      -e LAUNCH_MODEL_BRIDGE="${LAUNCH_MODEL_BRIDGE:-true}" \
      -e FASTLIVO_PARAMS_FILE="${FASTLIVO_PARAMS_FILE:-}" \
      -e FASTLIVO_CAMERA_PARAMS_FILE="${FASTLIVO_CAMERA_PARAMS_FILE:-}" \
      -e FASTLIVO_USE_RVIZ="${FASTLIVO_USE_RVIZ:-false}" \
      "$IMAGE"
    ;;
  bridge|all|shell|bash)
    exec docker run --rm -it \
      --net=host \
      --ipc=host \
      -e ROLE="$ROLE" \
      -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-10}" \
      -e RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}" \
      -e ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-0}" \
      -e LAUNCH_LIVOX="${LAUNCH_LIVOX:-false}" \
      -e LAUNCH_FASTLIVO="${LAUNCH_FASTLIVO:-false}" \
      -e FASTLIVO_PARAMS_FILE="${FASTLIVO_PARAMS_FILE:-}" \
      -e FASTLIVO_CAMERA_PARAMS_FILE="${FASTLIVO_CAMERA_PARAMS_FILE:-}" \
      -e FASTLIVO_USE_RVIZ="${FASTLIVO_USE_RVIZ:-false}" \
      "$IMAGE"
    ;;
  *)
    echo "Usage: $0 [sensors|mapping|bridge|all|shell]" >&2
    exit 2
    ;;
esac

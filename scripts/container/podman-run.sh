#!/usr/bin/env bash
set -euo pipefail

ROLE="${1:-shell}"
IMAGE="${IMAGE:-multi-sensor-mapping:humble}"

common_args=(
  --rm
  -it
  --network=host
  --ipc=host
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

case "$ROLE" in
  fedora|ubuntu)
    exec podman run \
      "${common_args[@]}" \
      --privileged \
      -v /dev:/dev \
      -e "LAUNCH_LIVOX=${LAUNCH_LIVOX:-true}" \
      -e "LAUNCH_FASTLIO=${LAUNCH_FASTLIO:-true}" \
      -e "FASTLIO_RVIZ=${FASTLIO_RVIZ:-false}" \
      "$IMAGE"
    ;;
  windows|all|shell|bash)
    exec podman run \
      "${common_args[@]}" \
      -e "LAUNCH_LIVOX=${LAUNCH_LIVOX:-false}" \
      -e "LAUNCH_FASTLIO=${LAUNCH_FASTLIO:-false}" \
      -e "FASTLIO_RVIZ=${FASTLIO_RVIZ:-false}" \
      "$IMAGE"
    ;;
  *)
    echo "Usage: $0 [fedora|ubuntu|windows|all|shell]" >&2
    exit 2
    ;;
esac

#!/usr/bin/env bash
set -euo pipefail

echo "Network interfaces:"
ip -brief addr

echo
echo "Routes:"
ip route

cat <<'EOF'

Check these before distributed debugging:
  export ROS_DOMAIN_ID=10
  export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
  export ROS_LOCALHOST_ONLY=0

Then ping the peer machines from each host.
EOF

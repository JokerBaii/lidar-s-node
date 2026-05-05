#!/usr/bin/env bash
set -euo pipefail

if command -v timedatectl >/dev/null 2>&1; then
  timedatectl status
else
  date -Is
fi

cat <<'EOF'

For multi-sensor fusion, keep all machines time-synchronized.
Recommended host setup:
  sudo timedatectl set-ntp true

If using chrony:
  chronyc tracking
  chronyc sources -v
EOF

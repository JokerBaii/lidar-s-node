#!/usr/bin/env bash
set -euo pipefail

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$WS_DIR"

podman build -t multi-sensor-mapping:humble -f Containerfile .

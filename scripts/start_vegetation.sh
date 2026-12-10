#!/usr/bin/env bash
# Start the vegetation subsystem only (detector + interlocked spray control).
# Spraying remains disabled until operator authorization:
#   LoRa console `auth on`, or
#   ros2 param set /spray_controller operator_authorization true
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
source "$ROOT/scripts/_source_ros.sh"
source "$ROOT/hvs_ws/install/setup.bash"
mkdir -p "$ROOT/logs"
exec ros2 launch hvs_bringup vegetation.launch.py "$@" \
  2>&1 | tee "$ROOT/logs/vegetation_$(date +%Y%m%d_%H%M%S).log"

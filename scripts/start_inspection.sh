#!/usr/bin/env bash
# Start the inspection payload only (RGB camera, pan-tilt, thermal, recorder).
# Use alongside start_robot.sh when running subsystems in separate terminals.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
source "$ROOT/scripts/_source_ros.sh"
source "$ROOT/hvs_ws/install/setup.bash"
mkdir -p "$ROOT/logs"
exec ros2 launch hvs_bringup inspection.launch.py "$@" \
  2>&1 | tee "$ROOT/logs/inspection_$(date +%Y%m%d_%H%M%S).log"

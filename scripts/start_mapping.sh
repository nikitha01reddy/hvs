#!/usr/bin/env bash
# Start a SLAM mapping session: base stack + slam_toolbox (mapping mode).
# Drive the robot manually over LoRa (operator console: `manual`, then jog),
# cover the whole yard, then save: ./scripts/save_map.sh <name>
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
source "$ROOT/scripts/_source_ros.sh"
source "$ROOT/hvs_ws/install/setup.bash"
mkdir -p "$ROOT/logs"
exec ros2 launch hvs_bringup mapping.launch.py "$@" \
  2>&1 | tee "$ROOT/logs/mapping_$(date +%Y%m%d_%H%M%S).log"

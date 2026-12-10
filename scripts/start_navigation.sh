#!/usr/bin/env bash
# Start autonomous navigation against a saved map:
#   base stack + slam_toolbox localization + Nav2 + waypoint mission node.
# Usage: ./scripts/start_navigation.sh [map_basename]
#        (default map: maps/substation — create it first with
#         start_mapping.sh + save_map.sh)
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
MAP="${1:-$ROOT/maps/substation}"
if [ ! -f "$MAP.posegraph" ] && [ ! -f "$MAP.data" ]; then
  echo "WARNING: serialized map '$MAP' not found (expected $MAP.posegraph)."
  echo "Run ./scripts/start_mapping.sh then ./scripts/save_map.sh <name> first."
fi
source "$ROOT/scripts/_source_ros.sh"
source "$ROOT/hvs_ws/install/setup.bash"
mkdir -p "$ROOT/logs"
LOG="$ROOT/logs/navigation_$(date +%Y%m%d_%H%M%S).log"
echo "Logging to $LOG"
exec ros2 launch hvs_bringup full_mission.launch.py map:="$MAP" 2>&1 | tee "$LOG"

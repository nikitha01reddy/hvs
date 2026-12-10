#!/usr/bin/env bash
# Start the COMPLETE mission stack (base + localization + Nav2 + waypoints +
# inspection + vegetation) and optionally kick off a mission.
#
# Usage:
#   ./scripts/start_full_mission.sh [map_basename] [--autostart [--veg]]
#
# Without --autostart the stack waits for an operator START (LoRa console
# `start i` / `start i v`) or:
#   ros2 service call /hvs/start_mission hvs_interfaces/srv/StartMission \
#     "{waypoint_file: '', enable_inspection: true, enable_vegetation: false}"
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
MAP="${1:-$ROOT/maps/substation}"
shift || true
source "$ROOT/scripts/_source_ros.sh"
source "$ROOT/hvs_ws/install/setup.bash"
mkdir -p "$ROOT/logs"
LOG="$ROOT/logs/mission_$(date +%Y%m%d_%H%M%S).log"

if [[ "${1:-}" == "--autostart" ]]; then
  VEG=false
  [[ "${2:-}" == "--veg" ]] && VEG=true
  (
    sleep 25   # let the stack come up and localize
    echo "==> autostart: requesting mission (vegetation=$VEG)"
    ros2 service call /hvs/start_mission hvs_interfaces/srv/StartMission \
      "{waypoint_file: '', enable_inspection: true, enable_vegetation: $VEG}"
  ) &
fi

echo "Logging to $LOG"
exec ros2 launch hvs_bringup full_mission.launch.py map:="$MAP" 2>&1 | tee "$LOG"

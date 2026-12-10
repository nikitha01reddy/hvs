#!/usr/bin/env bash
# Start the HVS-Bot base stack: motors, sensors, fusion, safety, LoRa, mission.
# Manual driving is then available via the operator console (LoRa) once the
# operator sends `manual`. Logs to logs/.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
source "$ROOT/scripts/_source_ros.sh"
source "$ROOT/hvs_ws/install/setup.bash"
mkdir -p "$ROOT/logs"
LOG="$ROOT/logs/robot_$(date +%Y%m%d_%H%M%S).log"
echo "Logging to $LOG"
exec ros2 launch hvs_bringup robot_base.launch.py "$@" 2>&1 | tee "$LOG"

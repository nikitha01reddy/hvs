#!/usr/bin/env bash
# Graceful HVS-Bot shutdown:
#   1. software E-stop (motors + pump to safe state; firmware watchdog backs
#      this up within 500 ms once ROS exits)
#   2. stop any active waypoint mission
#   3. terminate all HVS ROS 2 launch processes
# The PHYSICAL E-stop and battery isolation switch remain the authoritative
# hardware power controls (docs/SAFETY.md).
set -uo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
source "$ROOT/scripts/_source_ros.sh"
source "$ROOT/hvs_ws/install/setup.bash" 2>/dev/null || true

echo "==> commanding safe state"
timeout 5 ros2 service call /hvs/waypoints/stop std_srvs/srv/Trigger "{}" 2>/dev/null || true
timeout 5 ros2 service call /hvs/software_estop std_srvs/srv/SetBool "{data: true}" 2>/dev/null || true
sleep 1

echo "==> stopping ROS 2 processes"
pkill -INT -f "ros2 launch hvs_bringup" 2>/dev/null || true
sleep 3
pkill -TERM -f "ros-args" 2>/dev/null || true
sleep 2
pkill -KILL -f "ros2 launch hvs_bringup" 2>/dev/null || true

echo "Robot software stopped. Firmware holds motors disabled (watchdog)."
echo "For full power-down: physical E-stop, then battery isolation switch."

#!/usr/bin/env bash
# Save the current SLAM map while a mapping session is running.
# Produces BOTH formats in maps/:
#   <name>.posegraph/.data  — slam_toolbox serialized map (for localization)
#   <name>.pgm/.yaml        — occupancy grid (for Nav2 global costmap tools)
# Usage: ./scripts/save_map.sh substation
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
NAME="${1:-substation}"
OUT="$ROOT/maps/$NAME"
source "$ROOT/scripts/_source_ros.sh"
source "$ROOT/hvs_ws/install/setup.bash"
mkdir -p "$ROOT/maps"

echo "==> serializing slam_toolbox pose graph to $OUT"
ros2 service call /slam_toolbox/serialize_map \
  slam_toolbox/srv/SerializePoseGraph "{filename: '$OUT'}"

echo "==> saving occupancy grid to $OUT.pgm/.yaml"
ros2 run nav2_map_server map_saver_cli -f "$OUT" --ros-args -p save_map_timeout:=10.0

echo "Saved. Use with: ./scripts/start_navigation.sh $OUT"

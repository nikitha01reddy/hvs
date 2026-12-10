#!/usr/bin/env bash
# Build the HVS-Bot ROS 2 workspace with colcon (and optionally the firmware).
#   ./scripts/build_workspace.sh            # ROS workspace
#   ./scripts/build_workspace.sh firmware   # also compile Arduino sketches
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"

source "$ROOT/scripts/_source_ros.sh"

echo "==> rosdep (dependency check)"
if ! rosdep update --include-eol-distros 2>/dev/null; then
  sudo rosdep init 2>/dev/null || true
  rosdep update || echo "WARNING: rosdep update failed (offline?)"
fi
rosdep install --from-paths "$ROOT/hvs_ws/src" --ignore-src -r -y || \
  echo "WARNING: some rosdep installs failed; see output above"

echo "==> colcon build (Pi 4: parallel workers limited to avoid OOM)"
cd "$ROOT/hvs_ws"
colcon build --symlink-install \
  --parallel-workers 2 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release

echo "==> build complete; source it:"
echo "    source $ROOT/hvs_ws/install/setup.bash"

if [ "${1:-}" = "firmware" ]; then
  echo "==> compiling Arduino firmware"
  arduino-cli compile --fqbn arduino:avr:mega "$ROOT/firmware/arduino_mega/hvs_firmware"
  arduino-cli compile --fqbn arduino:avr:nano "$ROOT/firmware/arduino_nano_rx/hvs_lora_rx"
  echo "Flash with:"
  echo "  arduino-cli upload --fqbn arduino:avr:mega -p /dev/hvs_arduino $ROOT/firmware/arduino_mega/hvs_firmware"
fi

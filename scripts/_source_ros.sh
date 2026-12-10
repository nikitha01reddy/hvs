#!/usr/bin/env bash
# Source the installed ROS 2 setup (supports ROS_DISTRO, jazzy, humble).
_hvs_source_ros() {
  local d
  for d in "${ROS_DISTRO:-}" jazzy humble; do
    if [ -n "$d" ] && [ -f "/opt/ros/$d/setup.bash" ]; then
      # shellcheck disable=SC1090
      source "/opt/ros/$d/setup.bash"
      return 0
    fi
  done
  echo "ERROR: No ROS 2 setup.bash found under /opt/ros/ (expected jazzy or humble)." >&2
  return 1
}
_hvs_source_ros

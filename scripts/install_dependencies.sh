#!/usr/bin/env bash
# =====================================================================
# HVS-Bot dependency installation — Raspberry Pi 4B (arm64)
# Supports Ubuntu 24.04 (ROS 2 Jazzy) and Ubuntu 22.04 (ROS 2 Humble).
# Run once, with internet, as a sudo-capable user:
#   ./scripts/install_dependencies.sh
# =====================================================================
set -euo pipefail

UBUNTU_RS="$(lsb_release -rs 2>/dev/null || echo unknown)"
case "$UBUNTU_RS" in
  24.04) TARGET_DISTRO="jazzy" ;;
  22.04) TARGET_DISTRO="humble" ;;
  *)
    echo "WARNING: Ubuntu $UBUNTU_RS detected; defaulting to ROS 2 jazzy."
    TARGET_DISTRO="jazzy"
    ;;
esac

echo "==> apt prerequisites"
sudo apt-get update
sudo apt-get install -y curl gnupg lsb-release software-properties-common \
  build-essential git i2c-tools v4l-utils python3-pip python3-venv \
  python3-opencv unzip

# ---------------- ROS 2 ----------------
if ! [ -f "/opt/ros/${TARGET_DISTRO}/setup.bash" ]; then
  echo "==> Installing ROS 2 ${TARGET_DISTRO}"
  sudo add-apt-repository -y universe
  sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
    -o /usr/share/keyrings/ros-archive-keyring.gpg
  echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" \
    | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
  sudo apt-get update
  sudo apt-get install -y "ros-${TARGET_DISTRO}-ros-base"   # no desktop/RViz on the robot
else
  echo "==> ROS 2 ${TARGET_DISTRO} already installed"
fi

echo "==> ROS 2 packages for HVS-Bot"
sudo apt-get install -y \
  "ros-${TARGET_DISTRO}-slam-toolbox" \
  "ros-${TARGET_DISTRO}-navigation2" \
  "ros-${TARGET_DISTRO}-nav2-bringup" \
  "ros-${TARGET_DISTRO}-robot-localization" \
  "ros-${TARGET_DISTRO}-rplidar-ros" \
  "ros-${TARGET_DISTRO}-robot-state-publisher" \
  "ros-${TARGET_DISTRO}-xacro" \
  "ros-${TARGET_DISTRO}-tf2-tools" \
  "ros-${TARGET_DISTRO}-cv-bridge" \
  ros-dev-tools python3-colcon-common-extensions python3-rosdep

echo "==> Python dependencies"
pip3 install --user -r "$(dirname "$0")/../requirements.txt" || \
  pip3 install --user --break-system-packages -r "$(dirname "$0")/../requirements.txt"

echo "==> Interfaces: enable I2C + serial access"
sudo usermod -aG dialout,i2c,video "$USER" || true
if [ -f /boot/firmware/config.txt ] && ! grep -q "^dtparam=i2c_arm=on" /boot/firmware/config.txt; then
  echo "dtparam=i2c_arm=on" | sudo tee -a /boot/firmware/config.txt
  echo "dtparam=i2c_arm_baudrate=400000" | sudo tee -a /boot/firmware/config.txt
  echo "   (I2C enabled in config.txt — reboot required)"
fi

echo "==> Arduino CLI (firmware flashing)"
if ! command -v arduino-cli >/dev/null; then
  curl -fsSL https://raw.githubusercontent.com/arduino/arduino-cli/master/install.sh \
    | BINDIR="$HOME/.local/bin" sh
  export PATH="$HOME/.local/bin:$PATH"
fi
arduino-cli core update-index && arduino-cli core install arduino:avr || \
  echo "WARNING: arduino-cli core install failed (no internet?); retry before flashing"

echo "==> udev rules for stable device names"
"$(dirname "$0")/install_udev_rules.sh" || true

if ! grep -q "ros/${TARGET_DISTRO}/setup.bash" "$HOME/.bashrc"; then
  echo "source /opt/ros/${TARGET_DISTRO}/setup.bash" >> "$HOME/.bashrc"
fi

echo
echo "Done. Log out/in (group changes) and reboot if I2C was just enabled."
echo "Next: ./scripts/build_workspace.sh"

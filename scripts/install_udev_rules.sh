#!/usr/bin/env bash
# Stable device aliases so launch files survive USB re-enumeration:
#   /dev/hvs_arduino  -> Arduino Mega 2560
#   /dev/hvs_lidar    -> RPLidar A1M8 (CP210x USB adapter)
#   /dev/hvs_lora     -> USB-TTL adapter wired to the E32 LoRa module
# If your USB-TTL adapters share the same chip (e.g. two CP210x), bind by
# serial number instead: udevadm info -a /dev/ttyUSB0 | grep serial
set -euo pipefail

RULES=/etc/udev/rules.d/99-hvs-bot.rules
sudo tee "$RULES" > /dev/null <<'EOF'
# Arduino Mega 2560 (official: 2341:0042/0010; CH340 clones: 1a86:7523)
SUBSYSTEM=="tty", ATTRS{idVendor}=="2341", MODE="0666", SYMLINK+="hvs_arduino"
SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="7523", MODE="0666", SYMLINK+="hvs_arduino"
# RPLidar A1M8 (Silicon Labs CP210x on the SLAMTEC adapter)
SUBSYSTEM=="tty", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", MODE="0666", SYMLINK+="hvs_lidar"
# LoRa USB-TTL (FTDI FT232 example; adjust to your adapter)
SUBSYSTEM=="tty", ATTRS{idVendor}=="0403", ATTRS{idProduct}=="6001", MODE="0666", SYMLINK+="hvs_lora"
EOF

sudo udevadm control --reload-rules
sudo udevadm trigger
echo "Installed $RULES — replug devices, then: ls -l /dev/hvs_*"

# HVS-Bot Installation

Target: Raspberry Pi 4 Model B 8 GB · Ubuntu 22.04 Server (arm64) · ROS 2 Humble.

## 1. Flash Ubuntu 22.04 to the 32 GB microSD
Use Raspberry Pi Imager → *Ubuntu Server 22.04 LTS (64-bit)*. Boot, log in,
set up Wi-Fi (the USB Wi-Fi adapter with external antenna from the BOM, or
onboard), then:
```bash
sudo apt update && sudo apt upgrade -y
sudo hostnamectl set-hostname hvsbot
```
Create the working user if needed; the configs assume the project lives at
`~/HVS-Bot` for user `hvs` (adjust `hvs_bringup/config/hvs_params.yaml`
paths if yours differ).

## 2. Get the software onto the Pi
Extract `HVS-Bot-Complete-Working-Software.zip` to the home directory:
```bash
unzip HVS-Bot-Complete-Working-Software.zip -d ~
cd ~/HVS-Bot
```

## 3. Install everything
```bash
./scripts/install_dependencies.sh
```
Installs ROS 2 Humble (ros-base), slam_toolbox, navigation2, nav2_bringup,
robot_localization, rplidar_ros, cv_bridge, colcon, Python deps
(`requirements.txt`), arduino-cli + AVR core, enables I2C (400 kHz) and adds
your user to `dialout`, `i2c`, `video`. **Reboot** after it finishes (I2C +
group changes).

On the Pi, prefer the apt OpenCV build:
```bash
sudo apt install -y python3-opencv
```

## 4. Build
```bash
./scripts/build_workspace.sh            # ROS 2 workspace (colcon)
./scripts/build_workspace.sh firmware   # + compile both Arduino sketches
```
The build is limited to 2 parallel workers to stay inside the Pi's RAM.
First build takes several minutes (hvs_interfaces generates IDL code).

Add to `~/.bashrc` (install script adds the first line):
```bash
source /opt/ros/humble/setup.bash
source ~/HVS-Bot/hvs_ws/install/setup.bash
```

## 5. Flash the microcontrollers
```bash
# robot low-level controller — EDIT firmware/arduino_mega/hvs_firmware/config.h
# to match your wiring FIRST (HARDWARE_SETUP.md §Pin map)
arduino-cli upload --fqbn arduino:avr:mega -p /dev/hvs_arduino \
  firmware/arduino_mega/hvs_firmware

# operator-station receiver (on the LAPTOP, or flash from the Pi then move it)
arduino-cli compile --fqbn arduino:avr:nano firmware/arduino_nano_rx/hvs_lora_rx
arduino-cli upload  --fqbn arduino:avr:nano -p /dev/ttyUSB0 \
  firmware/arduino_nano_rx/hvs_lora_rx
# old-bootloader Nanos: add `:cpu=atmega328old` to the FQBN
```

## 6. Device names
`scripts/install_udev_rules.sh` (run by step 3) creates stable aliases
`/dev/hvs_arduino`, `/dev/hvs_lidar`, `/dev/hvs_lora`. Verify after
replugging: `ls -l /dev/hvs_*`. If your USB-TTL adapters use different
chips, edit `/etc/udev/rules.d/99-hvs-bot.rules` (the script header explains
binding by serial number).

## 7. Verify
```bash
./scripts/check_hardware.sh
```
All checks must pass before driving. Then complete the calibration
procedures in `HARDWARE_SETUP.md` §Calibration and the bring-up tests in
`docs/VALIDATION.md` **in order** — do not skip the E-stop test.

## 8. Operator laptop
Any OS with Python 3.8+:
```bash
pip install pyserial
python3 scripts/operator_console.py --port /dev/ttyUSB0   # Nano receiver
```

## Offline note
Everything except step 3's downloads works offline. For air-gapped
substations, run steps 1–5 with internet first, then deploy.

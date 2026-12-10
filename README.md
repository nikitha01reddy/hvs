# HVS-Bot — High-Voltage Substation Autonomous Robot

Complete, hardware-targeted software for the HVS-Bot: an autonomous ground
vehicle for **inspection and vegetation management inside high-voltage
substations (33–765 kV)**. This codebase implements the work planned in the
original HVS-Bot design repository (Control_Systems, Navigation,
Inspection_System, Spray_System, Electrical/Safety_Systems, Integration
task areas) against the approved procurement BOM.

**This is robot software, not a simulation.** There is no Gazebo world, no
digital twin: every driver talks to the physical hardware (Arduino Mega
firmware, RPLidar A1M8, MPU6050, MLX90640, USB camera, PCA9685 pan-tilt,
LoRa 433 MHz, diaphragm pump).

> ⚠️ **Safety first.** Software alone does NOT make this robot electrically
> safe for deployment in an energized substation. Read `docs/SAFETY.md`
> before powering motors: the physical E-stop must interrupt motor power
> through hardware, independent of the Raspberry Pi, Arduino and all
> software; actual deployment requires engineering validation and
> electrical safety certification.

## Hardware targeted (approved BOM)
| Role | Component |
|---|---|
| Main computer | Raspberry Pi 4 Model B 8 GB, Ubuntu 22.04, ROS 2 Humble |
| Low-level MCU | Arduino Mega 2560 (motors, encoders, ultrasonics, pump, E-stop monitor) |
| Drive | 4× 50GX-5078 12 V 120 RPM planetary motors, 4× BTS7960, 150×40 mm wheels, 4× 256 CPR hall encoders |
| Navigation | SLAMTEC RPLidar A1M8, MPU6050, 3× waterproof ultrasonic |
| Inspection | MLX90640 thermal camera, USB HD wide-angle camera, PCA9685 + 2× MG996R/DS3218 pan-tilt |
| Vegetation | 12 V diaphragm pump, 3 L tank, hooded nozzle, 5 V dual-channel relay |
| Comms | 2× LoRa 433 MHz (UART), Arduino Nano operator receiver |
| Power | 12.8 V 24 Ah LiFePO4 (3C BMS), IP65 E-stop, 60 A relay, fusing |

## Repository layout
```
HVS-Bot/
├── README.md  INSTALLATION.md  HARDWARE_SETUP.md
├── SOFTWARE_ARCHITECTURE.md  TROUBLESHOOTING.md  requirements.txt
├── docs/                 PROTOCOL.md, SAFETY.md, VALIDATION.md
├── firmware/
│   ├── arduino_mega/     low-level controller (PID, encoders, pump, E-stop)
│   └── arduino_nano_rx/  operator-station LoRa receiver
├── hvs_ws/src/           14 ROS 2 packages (see SOFTWARE_ARCHITECTURE.md)
├── config/               site files (waypoints.yaml)
├── scripts/              install / build / check / start / shutdown
├── maps/  logs/  inspection_data/  reports/
```

## Quick start (on the robot's Raspberry Pi)
```bash
cd ~/HVS-Bot
./scripts/install_dependencies.sh      # once; then reboot
./scripts/build_workspace.sh firmware  # colcon build + compile firmware
arduino-cli upload --fqbn arduino:avr:mega -p /dev/hvs_arduino \
    firmware/arduino_mega/hvs_firmware # flash the Mega
./scripts/check_hardware.sh            # pre-flight: sensors, E-stop, battery
# CALIBRATE before first autonomous run: HARDWARE_SETUP.md §Calibration
./scripts/start_mapping.sh             # drive via LoRa console, map the yard
./scripts/save_map.sh substation
cp hvs_ws/src/hvs_navigation/config/waypoints.yaml config/waypoints.yaml
#   ...edit config/waypoints.yaml with your inspection points...
./scripts/start_full_mission.sh maps/substation
```
Operator laptop (Nano receiver plugged in):
```bash
pip install pyserial && python3 scripts/operator_console.py --port /dev/ttyUSB0
> start i          # inspection mission; `start i v` adds vegetation
```

## The 19-step integrated operation
Power-on → Pi+Arduino init → hardware health checks → sensor init →
controller link → E-stop verification → manual control → authorized
autonomous start → LiDAR localization → obstacle avoidance → waypoint
visits → RGB capture → thermal acquisition → hotspot flagging → vegetation
detection → authorized interlocked spraying → data/event logging →
return-to-home → mission report in `reports/`. Orchestrated by
`hvs_mission.mission_manager` (see SOFTWARE_ARCHITECTURE.md §Mission).

## Validation status — read this honestly
What was verified during development (no physical hardware available):
unit tests for protocol/kinematics/vision/reporting (35 passing), Python
syntax across all packages, firmware syntax/type-check against a host stub,
YAML/XML/URDF validity. **Not yet verified:** colcon build on the Pi,
AVR compilation, and everything that needs the physical robot. Follow
`docs/VALIDATION.md` — it is the hardware bring-up test plan (encoder
direction, PID tuning, E-stop, LiDAR orientation, odometry calibration,
spray interlocks) in the order it must be executed.

## Documentation map
- `INSTALLATION.md` — step-by-step setup on a fresh Pi
- `HARDWARE_SETUP.md` — wiring, pin map, udev, calibration procedures
- `SOFTWARE_ARCHITECTURE.md` — packages, nodes, topics, state machine
- `docs/PROTOCOL.md` — Pi↔Arduino and LoRa framed protocols
- `docs/SAFETY.md` — E-stop chain, interlocks, assumptions, limits
- `docs/VALIDATION.md` — hardware test procedures + what is already tested
- `TROUBLESHOOTING.md` — common failures and fixes

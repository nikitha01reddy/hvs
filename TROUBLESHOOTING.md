# HVS-Bot Troubleshooting

## Serial / firmware
| Symptom | Fix |
|---|---|
| `check_hardware.sh`: no telemetry | Firmware flashed? `arduino-cli board list`; correct port (`ls /dev/hvs_* /dev/ttyACM*`); 115200 both sides; another process holding the port (`sudo lsof /dev/ttyACM0`). |
| Many CRC errors on `hvs/base_status` | Bad USB cable, EMI (route away from motor leads, add ferrites), or two writers on the port. A few per hour is normal. |
| Mega resets whenever ROS starts | Normal (DTR reset on open); the bridge waits 2 s. Disable only with a 10 µF RESET-GND cap if you must. |
| `watchdog_tripped` always true | No CMD_VEL/PING reaching firmware → bridge not running or port wrong. Before ROS runs this is expected and safe. |
| Motors won't move, no fault | E-stop engaged or RESET_REQUIRED (telemetry bits); call `/hvs/reset_faults {operator_confirmed: true}` after releasing the E-stop; safety gate not OK (`ros2 topic echo /hvs/safety_status`). |
| One wheel runs backwards | `MOTOR_INVERT_MASK` bit (config.h) — VALIDATION.md M1. |
| Odometry drifts / wrong distance | `ticks_per_rev` or `track_width_m` uncalibrated (calibrate_odometry.py); encoder B wiring (direction) — check sign in E1. |
| Immediate stall faults | `STALL_PWM_MIN`/load mismatch, blocked wheel, or encoder dead (delta 0 in E1 while PWM applied). |

## Sensors
| Symptom | Fix |
|---|---|
| `i2cdetect` misses 0x68/0x40/0x33 | I2C enabled? (`dtparam=i2c_arm=on`, reboot); wiring/addresses; MLX90640 needs the 400 kHz baudrate line; long runs need the P82B96 extenders. |
| MLX90640 "frame error" spam | Occasional page errors are normal; constant → lower refresh to 2 Hz, shorten/shield the I2C run, check 3.3 V supply. |
| MLX90640 shows `-40.0 °C` min or black pixel | Factory dead pixels read `-273.15 °C`; `mlx90640_node` interpolates out-of-range pixels (`< -40` or `> 300 °C`) from neighbors so `t_min`/`t_mean` stay accurate. |
| Blinka asks to install `gpiod` on Ubuntu 24.04 | Install `gpiod>=2.2.2,<3` with `--user --break-system-packages` (included in `requirements.txt`). |
| IMU yaw spins while still | Run `imu_calibrate` (robot still!), point `calibration_file` at the output. |
| No `/scan` | LiDAR motor spinning? Power via adapter; `serial_port:=/dev/hvs_lidar`; permissions (dialout; replug after udev install). |
| `/scan` rate < 3 Hz → lidar_unhealthy | USB bandwidth (move off the hub), undervoltage (check `vcgencmd get_throttled`). |
| Camera opens but black/0 fps | MJPG unsupported at that size → lower width/height; powered hub for the camera; `v4l2-ctl --list-formats-ext`. |

## Navigation
| Symptom | Fix |
|---|---|
| map→odom TF missing | slam_toolbox not running / wrong mode; localization needs the **serialized** map basename (`.posegraph`), not the .yaml. |
| Robot localized wrong at startup | Start missions from the mapped "dock" pose (`map_start_at_dock: true`), or re-map. |
| Nav2 goal rejected / no path | Robot outside map, goal in inflated space (tolerance 0.3 m), or costmap frozen — `ros2 service call /global_costmap/clear_entirely_global_costmap ...`. |
| Oscillates near goal | Loosen `xy_goal_tolerance`/`yaw_goal_tolerance`; reduce `max_vel_theta`. |
| Stops for "nothing" | Ultrasonic ghost echoes marking the range layer — check mounting angle (≥20 cm off ground, not seeing the ground), or disable `use_ultrasonic` in obstacle_monitor + range_layer while debugging. |
| Waypoint mission stuck "waiting" | Launched waypoint_mission standalone with `wait_for_advance: true` but no mission_manager — set it false or run the full stack. |

## LoRa / operator link
| Symptom | Fix |
|---|---|
| Console shows nothing | Nano port (`--port`), Nano flashed, E32 M0/M1 both GND (transparent), TX/RX not swapped (E32 TXD→D10), both modules same channel/air rate. |
| Link flaps at range | Antennas vertical and matched (433 MHz), raise operator antenna, lower telemetry_rate_hz to 1. |
| Commands ignored, status OK | Watch `[ACK]` lines: result FAIL → the robot-side service refused (mode/safety) — check `/hvs/safety_status`. |
| SPI SX1278 modules instead of UART E32 | Transparent bridging doesn't apply — see HARDWARE_SETUP.md §LoRa. |

## Spray
| Symptom | Fix |
|---|---|
| Spray always denied | Read the denial message (`hvs/vegetation/event` / service response): authorization off, not VEGETATION mode, moving, out of zone, gate not OK — all are deliberate interlocks (docs/SAFETY.md). |
| Relay clicks inverted | `PUMP_ACTIVE_HIGH` in config.h (BOM module is active-LOW). |
| Detector misses weeds / false positives | Tune `exg_threshold`, HSV bounds, `min_area_px` using `hvs/vegetation/debug_image` (view over Wi-Fi with rqt_image_view on a workstation). |
| Ground positions wrong | Camera ground model uncalibrated — HARDWARE_SETUP.md §Calibration 7. |

## Performance (Pi 4)
Overload order of relief: camera 320×240 or 5 fps → `publish_raw: false` →
vegetation rate 1 Hz → thermal 2 Hz → local costmap 3×3 m → controller 5 Hz
→ SLAM `map_update_interval` 8 s. Check undervoltage (`vcgencmd
get_throttled`, must be 0x0) — use the dedicated Pi DC-DC, and the fan.

## Build
| Symptom | Fix |
|---|---|
| colcon OOM / Pi freezes | Script already uses 2 workers; add swap or build hvs_interfaces first: `colcon build --packages-select hvs_interfaces`. |
| `hvs_interfaces` not found by Python nodes | Re-source `install/setup.bash` in every terminal; build interfaces before the rest (colcon resolves this from package.xml automatically). |
| rosdep failures | Non-fatal if apt packages from install_dependencies.sh are present. |

## Logs & data
Runtime logs: `logs/` (per-session, from the start scripts) + `ros2 doctor`,
`~/.ros/log`. Inspection data: `inspection_data/session_*/records.jsonl` +
jpg/npy. Reports: `reports/mission_*.md|.json`. Retention: rotate `logs/`
and archive `inspection_data/` off-robot after each mission (32 GB card).

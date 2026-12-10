# HVS-Bot Software Architecture

Two computers, one contract:
- **Arduino Mega 2560 (firmware/)** — hard-real-time: 100 Hz per-wheel PID,
  encoder ISRs, ultrasonic timing, pump relay, E-stop monitoring, 500 ms
  command watchdog. Keeps the robot safe even if the Pi dies.
- **Raspberry Pi 4 (hvs_ws/)** — ROS 2 Humble: localization, navigation,
  perception, inspection, vegetation, operator link, mission orchestration.

They speak the framed, CRC-checked serial protocol in `docs/PROTOCOL.md`.

## Package map (and the original repo task areas each fulfils)
| Package | Fulfils repo task area | Contents |
|---|---|---|
| `hvs_interfaces` | Communication_Protocol | 8 msgs + 6 srvs |
| `hvs_motor_driver` | Motor_Control, Communication_Protocol | `protocol.py` (framing), `base_bridge` (serial ⇄ ROS) |
| `hvs_control` | Motor_Control, Software_Architecture | `kinematics.py`, `odometry_node`, `cmd_mux` (manual/auto switch + safety gate + limits) |
| `hvs_imu` | Sensor_Fusion | `mpu6050.py` driver, ROS node, `imu_calibrate` |
| `hvs_lidar` | SLAM, Path_Planning (obstacle rep.) | rplidar integration, `scan_health`, `obstacle_monitor` |
| `hvs_sensor_fusion` | Sensor_Fusion | robot_localization EKF (wheel odom + IMU → `odometry/filtered`, odom→base_link) |
| `hvs_slam` | SLAM | slam_toolbox mapping + localization configs, map save/load |
| `hvs_navigation` | Path_Planning | Nav2 (NavFn A*, DWB, recoveries), `waypoint_mission`, return-to-home |
| `hvs_inspection` | Visual_Inspection, Data_Logging | `camera_node`, `pan_tilt_node` (PCA9685), `inspection_recorder` |
| `hvs_thermal` | Thermal_Analysis | `mlx90640_node` + hotspot classification |
| `hvs_vegetation` | Spray_System Control_Logic | `detector.py` (ExG+HSV + ground projection), detector node, `spray_controller` |
| `hvs_safety` | Electrical/Safety_Systems (software side) | `safety_manager`: gate, watchdogs, faults, spray interlocks |
| `hvs_communication` | Communication_Protocol | `lora_protocol.py`, `lora_node` (operator link) |
| `hvs_mission` | State_Machines, Integration | `mission_manager` state machine, `report.py` |
| `hvs_bringup` | Integration/System_Architecture | URDF, central params, launch files |

## Data flow
```
                 ┌──────────── OPERATOR (laptop + Nano + LoRa) ───────────┐
                 │ scripts/operator_console.py  ⇄  hvs_communication/lora_node │
                 └───────────────┬──────────────────────────┬─────────────┘
          cmd_vel_manual, mode/mission/auth cmds       status 2 Hz + events
                                 ▼                          ▲
 RPLidar ─ /scan ─► slam_toolbox ─ map→odom TF             │
            │            ▼                                  │
            │        Nav2 (planner+DWB) ─ cmd_vel_nav ─► cmd_mux ─ cmd_vel_out ─► base_bridge ─► MEGA
            │                                      ▲          ▲                      ▲  │
            └─► obstacle_monitor ─ ObstacleReport ─┤          │ SafetyStatus         │  └ WheelTelemetry
 MPU6050 ─ imu/data ─► EKF ─ odometry/filtered ────┘   safety_manager ◄──────────────┘   /battery /ranges
 encoders ─ wheel_telemetry ─► odometry_node ─ odom/wheel ─► EKF        ▲
 camera ─ image ─► vegetation_detector ─ targets ─► spray_controller ──►│ request_spray (interlocked)
        └────────► inspection_recorder ◄─ thermal/stats ◄─ mlx90640_node│
 mission_manager ─ mission_status ─► cmd_mux / all;  waypoint_mission ⇄ Nav2 actions
```

## Key topics / services
| Name | Type | Producer → Consumer |
|---|---|---|
| `cmd_vel_manual`, `cmd_vel_nav`, `cmd_vel_out` | Twist | LoRa / Nav2 → cmd_mux → base_bridge |
| `hvs/wheel_telemetry` | WheelTelemetry | base_bridge → odometry, safety, LoRa |
| `odom/wheel`, `imu/data`, `odometry/filtered` | Odometry/Imu | → robot_localization EKF |
| `/scan` | LaserScan | rplidar → slam_toolbox, Nav2, monitors |
| `hvs/obstacle_report` | ObstacleReport | obstacle_monitor → safety |
| `hvs/safety_status` | SafetyStatus | safety_manager → cmd_mux, mission, LoRa |
| `hvs/mission_status` | MissionStatus | mission_manager → cmd_mux, spray, LoRa |
| `hvs/vegetation/targets` | VegetationTargetArray | detector → spray_controller |
| `/hvs/start_mission`, `/hvs/set_mode`, `/hvs/return_home` | srv | operator/LoRa → mission_manager |
| `/hvs/capture_inspection` | srv | mission/operator → inspection_recorder |
| `/hvs/request_spray` | srv | spray_controller → **safety_manager** (sole pump path) |
| `/hvs/software_estop`, `/hvs/reset_faults` | srv | anyone → safety_manager → firmware |

## Operating state machine (mission_manager)
```
BOOT → STANDBY ⇄ MANUAL
STANDBY/MANUAL ─start─► AUTONOMOUS ─reached─► INSPECTING ─(veg?)─► VEGETATION
      ▲                     ▲ └───────────── advance ◄──────────────┘
      │                     └ waypoints complete ► RETURN_HOME ► COMPLETE ─┐
      └────────────────────────────────────────────────────────────────────┘
any state ─ E-stop/latched fault ─► FAULT ─ operator reset + set_mode ─► STANDBY
```
Timeouts: boot (60 s), Nav2 goal (240 s), inspect settle (1.5 s), vegetation
dwell (10 s). Emergency transitions pre-empt everything; comm-loss policy
(`stop`/`return_home`/`continue`) is applied by safety + mission manager.

## Velocity command pipeline (why runaway is impossible from one failure)
Nav2/LoRa → `cmd_mux` (mode select + gate + clamps, 20 Hz, zero on stale) →
`base_bridge` (streams setpoints at 25 Hz; streams explicit zeros when idle)
→ firmware (slew limit + PID + 500 ms watchdog + E-stop monitor + hardware
power cut). Four independent layers must all fail for uncommanded motion.

## Pi 4 resource budget
ros-base only (no desktop), DWB at 10 Hz, costmaps 4×4 m @ 0.05 m, SLAM map
updates every 4 s, camera 640×480 @ 10 Hz JPEG, vegetation CV at 2 Hz,
thermal at 4 Hz, classical CV instead of a DNN. Measured headroom must be
confirmed on hardware (VALIDATION.md P1); knobs to lower load are listed in
TROUBLESHOOTING.md.

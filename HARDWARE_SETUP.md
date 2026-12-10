# HVS-Bot Hardware Setup & Wiring

All pin assignments live in **`firmware/arduino_mega/hvs_firmware/config.h`**
— edit that file to match reality, reflash, and keep this document in sync.
Motor index convention everywhere: **0=FL, 1=FR, 2=RL, 3=RR**.

## 1. Power architecture (BOM items 6, 20–28, 61)
```
12.8V LiFePO4 24Ah ─ battery isolation switch ─ 80A ANL fuse ─ 60A dist. block
   ├─ E-STOP CHAIN: IP65 E-stop ─ 60A automotive relay coil ─► MOTOR 12V BUS
   │      └── BTS7960 ×4 B+ ........ (power cut by hardware when E-stop opens)
   ├─ 12V→5V DC-DC #1 ─ Arduino Mega (VIN/5V), relay module, servos (PCA9685 V+)
   ├─ 12V→5V DC-DC #2 (dedicated) ─ Raspberry Pi 4 (USB-C)
   └─ pump branch: inline fuse ─ relay CH1 (5V dual relay) ─ 12V diaphragm pump
```
**The motor bus MUST pass through the E-stop-controlled relay/contactor** so
pressing the E-stop removes motor power with no software involved
(`docs/SAFETY.md`). A second, normally-closed auxiliary contact of the
E-stop feeds the Mega's monitor input (below). EMI: star ground bus bars,
ferrites on motor leads, TVS diodes across motor terminals, RC snubbers at
the BTS7960 outputs, shielded motor cable, common-mode choke on the main
feed, everything metallic bonded to the IP65 enclosure.

## 2. Arduino Mega 2560 pin map (defaults in config.h)
| Function | Pins |
|---|---|
| Encoder A (interrupt) FL/FR/RL/RR | 2, 3, 18, 19 |
| Encoder B (direction) | 22, 23, 24, 25 |
| SmartElex 30D PWM FL/FR/RL/RR | 5, 6, 7, 8 |
| SmartElex 30D DIR FL/FR/RL/RR | 26, 27, 28, 29 |
| Ultrasonic TRIG left/centre/right | 34, 36, 38 |
| Ultrasonic ECHO | 35, 37, 39 |
| Pump relay IN1 (active LOW module) | 40 |
| E-stop monitor (NC aux contact → GND) | 42 |
| Battery divider tap (100k/10k) | A0 |
| Status LED | 13 |
| Optional BTS7960 IS current sense | A1–A4 (disabled by default) |

Pi ↔ Mega link: **USB** (default, `/dev/hvs_arduino`). Alternative: Mega
`Serial2` (pins 16/17) through the 3.3 V↔5 V level converter (BOM 48) to Pi
GPIO14/15 — set `HOST_USE_SERIAL1 1` in config.h and `port: /dev/ttyAMA0`.

### E-stop monitor wiring — choose ONE and set `ESTOP_ACTIVE_LOW` to match
Pin 42 uses INPUT_PULLUP (reads HIGH when open).

**Recommended (fail-safe):** wire the E-stop's **normally-closed** auxiliary
contact between pin 42 and GND, and set `ESTOP_ACTIVE_LOW 0`. Released =
contact closed = pin LOW; pressed **or a broken monitor wire** = open = pin
HIGH = treated as PRESSED. A wiring fault therefore fails safe.

**Alternative (firmware default `ESTOP_ACTIVE_LOW 1`):** a normally-open
contact to GND; pressed = LOW. Simpler, but a broken wire reads "released" —
acceptable only because the hardware power cut is independent anyway.

Either way, verify with `docs/VALIDATION.md` test S1 before anything else.
The hardware contactor cut (section 1) is the primary protection in both
cases; this input only lets software latch and report the state.

## 3. Raspberry Pi connections
| Device | Interface |
|---|---|
| Arduino Mega | USB (`/dev/hvs_arduino`) |
| RPLidar A1M8 | USB via SLAMTEC adapter (`/dev/hvs_lidar`, 115200) |
| USB HD camera | USB (`/dev/video0`) — use the powered hub (BOM 62) |
| LoRa E32-433T | USB-TTL adapter (`/dev/hvs_lora`, 9600) or GPIO UART |
| MPU6050 | I2C-1: SDA=GPIO2, SCL=GPIO3, addr 0x68 (AD0→GND) |
| PCA9685 | I2C-1, addr 0x40; V+ from 5V DC-DC #1 (NOT the Pi) |
| MLX90640 | I2C-1, addr 0x33, behind HDPE dome; long runs via P82B96 extender |

I2C check: `i2cdetect -y 1` must show 33, 40, 68.

## 4. LoRa link (BOM 46, 12)
Assumed module: **UART transparent type (EBYTE E32-433T)**; M0=M1=GND.
Robot: E32 ↔ USB-TTL ↔ Pi. Operator: E32 ↔ Nano (D10/D11, firmware
`arduino_nano_rx`) ↔ laptop USB. Both modules must share
address/channel/air-rate (factory default works). **If your modules are SPI
SX1278 breakouts instead**, this transparent-bridge design does not apply:
you need RadioLib-based firmware on an MCU on the robot side as well —
documented limitation; the framed protocol (`docs/PROTOCOL.md`) is
transport-agnostic and carries over unchanged.

## 5. Calibration (in this order, after VALIDATION.md tests E1/M1)
1. **Battery scale** — compare `check_hardware.sh` voltage vs multimeter;
   adjust `BATT_SCALE` (config.h) or push `CFG_BATT_SCALE`.
2. **Encoders** — `python3 scripts/calibrate_odometry.py ticks --turns 5`
   → set `ticks_per_rev` in `hvs_bringup/config/hvs_params.yaml`
   (base_bridge AND odometry_node). Fix `ENC_INVERT_MASK` if negative.
3. **Track width** — `calibrate_odometry.py track ...` → `track_width_m`.
4. **IMU** — robot still and level:
   `ros2 run hvs_imu imu_calibrate --output ~/hvs_config/imu_calibration.yaml`.
5. **PID** — wheels off ground, `docs/VALIDATION.md` M2 (defaults
   Kp 0.6 / Ki 2.5 / Kd 0 are starting points, tune on hardware).
6. **LiDAR yaw** — VALIDATION.md L1 → `scan_forward_offset_rad`.
7. **Camera ground model** (vegetation) — measure lens height, pitch and
   forward offset; verify by placing a green card at a known (x, y) and
   checking `hvs/vegetation/targets`; intrinsics fx/fy/cx/cy from a
   checkerboard calibration or the lens datasheet.
8. **Thermal** — point at a known-temperature source through the HDPE dome;
   adjust `emissivity_gain`; set site hotspot thresholds with the
   maintenance team.
9. **Frames** — measure every sensor offset after final assembly and update
   `hvs_bringup/config/hvs_bot.urdf`.

## 6. Interfaces this software expects but the BOM leaves open
Documented explicitly (nothing silently assumed):
- **E-stop auxiliary contact**: the single IP65 E-stop (BOM 14) must have a
  second contact (or add one) for the monitor input — the main contact is
  consumed by the power chain.
- **Relay module channel 2** is spare (reserved: future solenoid valve).
- **BTS7960 IS pins** unwired by default; wire to A1–A4 + set
  `CURRENT_LIMIT_A` to enable overcurrent faulting.
- **LoRa module type** — see §4.

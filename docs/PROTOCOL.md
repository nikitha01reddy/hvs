# HVS-Bot Communication Protocols

One framing, two links. Implemented in:
- firmware/arduino_mega/hvs_firmware/protocol.h (C, MCU)
- hvs_ws/src/hvs_motor_driver/hvs_motor_driver/protocol.py (Python)
- hvs_ws/src/hvs_communication/hvs_communication/lora_protocol.py (LoRa set)
Contract tests: test_protocol.py, test_lora_protocol.py (35-test suite).

## Frame format (both links)
```
0xAA 0x55 | LEN | MSG_ID | SEQ | PAYLOAD[LEN] | CRC16_L | CRC16_H
```
- LEN: payload bytes (0–64)
- SEQ: wrapping sender sequence (loss/duplication diagnostics)
- CRC16-CCITT, poly 0x1021, init 0xFFFF, over LEN..PAYLOAD, little-endian on
  the wire. Check vector: crc("123456789") = 0x29B1.
- All multi-byte payload fields little-endian.
- Receivers resynchronise on 0xAA 0x55 and count CRC errors; corrupted
  frames are dropped, never partially applied.

## Link 1 — Raspberry Pi ⇄ Arduino Mega (USB/UART, 115200)
### Pi → Mega
| ID | Name | Payload | Rate / ACK |
|---|---|---|---|
| 0x01 | CMD_VEL | i16 left_tps, i16 right_tps | 25 Hz stream, no ACK |
| 0x02 | CMD_PUMP | u8 enable, u16 max_ms (0=default, ceiling 15 s) | ACKed; interlocked |
| 0x03 | CMD_ESTOP | u8 assert | ACKed; clear-request only |
| 0x04 | CMD_RESET | – | ACKed; refused while physical E-stop engaged |
| 0x05 | CMD_CONFIG | u8 id, f32 value (KP/KI/KD/accel/batt/current) | ACKed |
| 0x06 | CMD_PING | – | watchdog feed when idle |

Watchdog: no CMD_VEL/PING for **500 ms** → motors stop, pump off,
`watchdog_tripped` set (auto-recovers on next command unless a latched
fault/E-stop requires CMD_RESET).

### Mega → Pi
| ID | Name | Payload |
|---|---|---|
| 0x81 | TELEMETRY | 42 B @ 50 Hz: i32 enc[4], i16 speed_tps[4], i16 pwm[4], u16 battery_cV, u16 ultrasonic_mm[3], u8 status, u8 faults |
| 0x82 | ACK | u8 msg_id, u8 seq, u8 result (0 OK, 1 rejected, 2 bad param) |
| 0x83 | HELLO | u8 ver_major, u8 ver_minor (on boot) |

status bits: 0 ESTOP_PHYSICAL · 1 ESTOP_SOFTWARE · 2 MOTORS_ENABLED ·
3 PUMP_ON · 4 WATCHDOG · 5 RESET_REQUIRED
fault bits: 0–3 stall FL/FR/RL/RR · 4 LOW_BATT · 5 ULTRASONIC · 6 OVERCURRENT

## Link 2 — Robot ⇄ Operator (LoRa 433 MHz, transparent UART, 9600)
Same framing over the air; CRC drops radio-corrupted frames.
### Operator → robot (all except TWIST/PING are ACKed with 0x92)
| ID | Name | Payload |
|---|---|---|
| 0x10 | TWIST | i16 v_mm_s, i16 w_mrad_s (manual drive; ~8 Hz bursts) |
| 0x11 | MODE | u8 state (STANDBY=1, MANUAL=2, RETURN_HOME=6) |
| 0x12 | ESTOP | – (software E-stop; hardware button is primary) |
| 0x13 | RESET | – (operator-confirmed fault reset) |
| 0x14 | START_MISSION | u8 flags: bit0 inspection, bit1 vegetation |
| 0x15 | RETURN_HOME | – |
| 0x16 | VEG_AUTH | u8 enable (spray authorization) |
| 0x17 | CAPTURE | – (manual inspection record) |
| 0x18 | PING | – (console keepalive, 1 Hz) |
| 0x19 | PAN_TILT | i16 pan_deg×10, i16 tilt_deg×10 |

### Robot → operator
| ID | Name | Payload |
|---|---|---|
| 0x90 | STATUS (2 Hz) | 19 B: u16 battery_cV, u8 gate, u8 mode, u8 flags, u8 wp_cur, u8 wp_total, i16 x_cm, i16 y_cm, i16 yaw_mrad, u16 front_mm, i16 thermal_max_dC, u8 faults |
| 0x91 | EVENT | UTF-8 text ≤ 48 B (waypoint/spray/mission/safety events) |
| 0x92 | ACK | u8 cmd_id, u8 result |

flags: 0 ESTOP_PHY · 1 ESTOP_SW · 2 PUMP · 3 BASE_OK · 4 LIDAR_OK ·
5 VEG_AUTH · 6 RESET_REQUIRED

**Communication-loss behaviour:** the robot marks the link down after 5 s
without a valid operator frame. MANUAL mode → immediate motion STOP gate.
Autonomous modes → configurable `comm_loss_policy` (default `return_home`;
`stop` and `continue` available). The console pings at 1 Hz, so closing it
or leaving radio range triggers this within seconds. Budget: STATUS frame =
26 B on air ≈ 87 ms at 2.4 kbps → 2 Hz telemetry + events fit.

## Timing summary
| Path | Rate | Timeout |
|---|---|---|
| Firmware control loop | 100 Hz | – |
| Telemetry Mega→Pi | 50 Hz | base stale at 0.5 s (safety STOP) |
| Setpoints Pi→Mega | 25 Hz | firmware watchdog 500 ms |
| cmd_mux output | 20 Hz | source stale 0.6 s → zero |
| Safety gate | 10 Hz | consumers fail-safe at 1 s |
| LoRa status | 2 Hz | operator link 5 s |

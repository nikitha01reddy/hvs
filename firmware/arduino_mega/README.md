# HVS-Bot Arduino Mega 2560 Firmware

Low-level controller: motor PID control, encoders, ultrasonics, pump relay,
E-stop monitoring, battery sensing, and the framed serial protocol to the
Raspberry Pi (`docs/PROTOCOL.md`).

## Files
- `hvs_firmware/hvs_firmware.ino` — main firmware
- `hvs_firmware/config.h` — **pin map and tuning: edit to match your wiring**
- `hvs_firmware/protocol.h` — host-link framing (mirrors `hvs_motor_driver/protocol.py`)
- `hvs_firmware/pid.h` — velocity PID

## Build & flash

No external libraries are required (Arduino core only).

### Arduino CLI (recommended, works headless on the Pi)
```bash
arduino-cli core update-index
arduino-cli core install arduino:avr
arduino-cli compile --fqbn arduino:avr:mega firmware/arduino_mega/hvs_firmware
arduino-cli upload  --fqbn arduino:avr:mega -p /dev/ttyACM0 firmware/arduino_mega/hvs_firmware
```

### Arduino IDE
Open `hvs_firmware/hvs_firmware.ino`, select *Arduino Mega 2560*, choose the
port, Upload.

## Before first drive
1. Wheels off the ground.
2. Run the encoder/motor direction test (`docs/VALIDATION.md`, tests E1/M1)
   and adjust `ENC_INVERT_MASK` / `MOTOR_INVERT_MASK` in `config.h`.
3. Calibrate `BATT_SCALE` against a multimeter (`scripts/check_hardware.sh`
   prints the reported voltage).
4. Verify the E-stop monitor input: pressing the E-stop must set
   `estop_physical` in telemetry AND cut motor power via the hardware chain
   with the firmware out of the loop (`docs/SAFETY.md`).

## Safe-state behaviour
- Boots with motors disabled until the host sends commands.
- Stops all motors and the pump within `COMMAND_TIMEOUT_MS` (500 ms) of host
  silence (watchdog).
- Latches `reset_required` on E-stop, stall or overcurrent; only
  `MSG_CMD_RESET` with the physical E-stop released clears it.
- Pump: refused unless motors are allowed, battery OK and all wheels
  stationary; hard off after `max_duration_ms` (ceiling 15 s) regardless of
  the host.

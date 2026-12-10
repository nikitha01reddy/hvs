#!/usr/bin/env bash
# HVS-Bot hardware health check — run before every session.
# Verifies serial devices, I2C sensors, camera, firmware telemetry and
# E-stop/battery state. Safe: sends no motion commands.
set -uo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
PASS=0; FAIL=0
ok()   { echo "  [ OK ] $1"; PASS=$((PASS+1)); }
bad()  { echo "  [FAIL] $1"; FAIL=$((FAIL+1)); }

echo "== Serial devices =="
for dev in /dev/hvs_arduino /dev/hvs_lidar /dev/hvs_lora; do
  if [ -e "$dev" ]; then ok "$dev present"; else bad "$dev missing (udev rules / cabling)"; fi
done
[ -e /dev/ttyACM0 ] && ok "/dev/ttyACM0 present (Arduino fallback)"

echo "== I2C bus (MPU6050 0x68, PCA9685 0x40, MLX90640 0x33) =="
if command -v i2cdetect >/dev/null; then
  SCAN=$(i2cdetect -y 1 2>/dev/null || true)
  for pair in "68 MPU6050" "40 PCA9685" "33 MLX90640"; do
    addr=${pair%% *}; name=${pair#* }
    if echo "$SCAN" | grep -q " $addr\| $addr "; then ok "$name at 0x$addr"; else bad "$name not seen at 0x$addr"; fi
  done
else
  bad "i2cdetect missing (apt install i2c-tools)"
fi

echo "== Camera =="
if [ -e /dev/video0 ]; then ok "/dev/video0 present"; else bad "/dev/video0 missing"; fi

echo "== Firmware telemetry (10 s listen, no motion commanded) =="
python3 - "$ROOT" <<'PY'
import sys, time
sys.path.insert(0, sys.argv[1] + "/hvs_ws/src/hvs_motor_driver")
from hvs_motor_driver import protocol as proto
try:
    import serial
except ImportError:
    print("  [FAIL] pyserial not installed"); sys.exit(1)
port = None
for p in ("/dev/hvs_arduino", "/dev/ttyACM0"):
    try:
        port = serial.Serial(p, 115200, timeout=0.2); break
    except Exception:
        continue
if port is None:
    print("  [FAIL] cannot open Arduino serial port"); sys.exit(1)
time.sleep(2.0)  # Mega resets on open
parser = proto.Parser()
t0 = time.time(); telem = None
while time.time() - t0 < 10.0:
    for f in parser.feed(port.read(256)):
        if f.msg_id == proto.MSG_TELEMETRY:
            telem = proto.unpack_telemetry(f.payload)
port.close()
if telem is None:
    print("  [FAIL] no telemetry from firmware (flashed? baud? wiring?)"); sys.exit(1)
print(f"  [ OK ] telemetry alive ({parser.frames_ok} frames, {parser.crc_errors} CRC errors)")
print(f"  [INFO] battery {telem.battery_v:.2f} V  "
      f"(verify against a multimeter; calibrate BATT_SCALE if off)")
print(f"  [INFO] E-stop physical={'PRESSED' if telem.estop_physical else 'released'} "
      f"software={'ON' if telem.estop_software else 'off'} "
      f"watchdog={'tripped (expected before ROS runs)' if telem.watchdog_tripped else 'fed'}")
print(f"  [INFO] ultrasonics (m): {['%.2f' % u for u in telem.ultrasonic_m]}  (0.00 = no echo)")
print(f"  [INFO] faults: {telem.fault_names() or 'none'}")
if telem.battery_v < 11.5 and telem.battery_v > 1.0:
    print("  [FAIL] battery critically low"); sys.exit(1)
PY
[ $? -eq 0 ] && ok "firmware link verified" || bad "firmware link check failed"

echo "== LiDAR spin-up test (requires ROS 2 sourced) =="
echo "  run manually: ros2 launch hvs_bringup robot_base.launch.py, then"
echo "                ros2 topic hz /scan   (expect ~5-8 Hz)"

echo
echo "RESULT: $PASS passed, $FAIL failed"
[ $FAIL -eq 0 ]

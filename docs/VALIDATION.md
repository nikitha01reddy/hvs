# HVS-Bot Validation

## Part A — validated during software development (no hardware present)
Honest record of what was actually executed in the development environment:

| Check | Tool | Result |
|---|---|---|
| Protocol framing/CRC/parser resync, telemetry pack/unpack | pytest (10 tests) | PASS |
| Differential-drive kinematics + odometry consistency | pytest (8 tests) | PASS |
| LoRa message set, air-corruption rejection, bandwidth fit | pytest (5 tests) | PASS |
| Vegetation detection on synthetic scenes + ground projection geometry + spray zone | pytest (8 tests) | PASS |
| Mission report generation (records → md/json, anomaly surfacing) | pytest (4 tests) | PASS |
| **Total: 35/35 unit tests** | `pytest hvs_ws/src/*/test` | PASS |
| All Python sources byte-compile (nodes, launch files, scripts) | `python3 -m compileall` | PASS |
| Mega + Nano firmware syntax/type check | g++ ‑fsyntax-only vs Arduino API stub | PASS |
| All YAML (EKF, SLAM, Nav2, params, waypoints) parse | PyYAML | PASS |
| package.xml / URDF well-formed | ElementTree | PASS |
| Shell scripts parse | `bash -n` | PASS |

**Not executed here (requires the Pi / hardware):** `colcon build`
(ROS 2 Humble not present in the dev environment), `arduino-cli` AVR
compilation, any driver against a physical device, Nav2/SLAM runtime, RF
tests. No simulated data was placed in any production driver: nodes report
unhealthy states instead of fabricating readings. Run Part B on the robot.

Re-run Part A anywhere:
```bash
cd hvs_ws/src
PYTHONPATH="hvs_motor_driver:hvs_control:hvs_communication:hvs_vegetation:hvs_mission" \
  python3 -m pytest hvs_motor_driver/test hvs_control/test \
  hvs_communication/test hvs_vegetation/test hvs_mission/test -v
```

## Part B — hardware bring-up tests (execute IN ORDER on the robot)
Record results in a copy of this file. Robot on stands (wheels free) unless
stated. ⛔ = do not proceed past a failure.

### S1 ⛔ E-stop chain (before any motor test)
1. Motor bus energized, firmware flashed, nothing else running.
2. Press E-stop → verify with a meter that BTS7960 B+ is DEAD (hardware cut).
3. `./scripts/check_hardware.sh` → telemetry shows `estop physical=PRESSED`.
4. Release → power returns only after twist-release; telemetry shows
   RESET_REQUIRED until `/hvs/reset_faults {operator_confirmed: true}`.
5. Pull the monitor wire → state must read PRESSED (fail-safe wiring,
   HARDWARE_SETUP.md) or document the chosen polarity.

### E1 Encoder direction & counts (wheels free)
`python3 scripts/calibrate_odometry.py ticks --turns 5` per wheel, rotating
in the robot-forward direction. Expect positive deltas ≈ equal on all four;
fix `ENC_INVERT_MASK`, record `ticks_per_rev` into hvs_params.yaml.

### M1 Motor direction (wheels free) ⛔ before ground driving
With `start_robot.sh` running and MANUAL mode: console `w` → all four wheels
must spin robot-forward. Fix `MOTOR_INVERT_MASK` per wheel otherwise. Then
`a`/`d`: left/right sides counter-rotate correctly.

### M2 PID step response (wheels free)
`ros2 topic echo /hvs/wheel_telemetry` while jogging: wheel_speed_tps should
reach the setpoint within ~0.5 s, overshoot <20%, no sustained oscillation,
zero command → full stop with pwm → 0. Tune pid_kp/ki via params (pushed on
bridge restart) and record final gains.

### M3 Watchdog & zero-velocity stop
While a wheel spins, `kill -9` the base_bridge process → wheels must stop
within 0.5 s (firmware watchdog). Restart bridge → recovers without reset.

### L1 LiDAR orientation
`ros2 topic hz /scan` ≈ 5–8 Hz; hold a board 1 m in front of the robot and
confirm `hvs/obstacle_report.min_range_front ≈ 1.0`; adjust
`scan_forward_offset_rad` / URDF laser yaw until front is front.

### O1 Odometry (on ground, open area)
Drive 3.0 m straight by tape measure: `odometry/filtered` x within ±5 cm
(else redo E1/track calibration). Rotate 360°: yaw error <10°
(`calibrate_odometry.py track`, IMU calibration).

### N1 SLAM + navigation
Map a test yard (start_mapping.sh), save, relaunch in localization: pose
stable while driving. Nav2 single goal: reaches within tolerance, plans
around a placed obstacle, recovery (spin/backup) triggers when boxed in.
Dynamic test: walk across its path → robot slows (SLOW zone) then stops
(STOP zone) then re-plans.

### C1 Communication loss
Mid-mission, power off the operator Nano: within ~5 s LoRa link reported
down; policy `return_home` → robot heads home; policy `stop` → halts.
Restore link → events resume. In MANUAL, link loss must stop motion.

### V1 Spray interlocks ⛔ with WATER only
Attempt sprays that MUST be refused: unauthorized; while moving; wrong mode;
target outside zone; during E-stop. Then a valid sequence: VEGETATION mode,
auth on, green target in zone, stationary → single spray ≤ duration, auto
cutoff, cooldown enforced, budget decrements. Verify pump also dies with
the E-stop (hardware path).

### T1 Thermal & inspection
Known heat source (e.g. 60–80 °C) at 1 m through the dome: `thermal/stats`
max within sensor tolerance; anomaly flag at configured threshold;
`/hvs/capture_inspection` writes jpg+npy+jsonl with the correct map pose;
end-of-mission report lists the record and the anomaly caveat.

### P1 Pi 4 load (full mission stack)
`top` during a mission: sustained CPU <80% total, no swap, RAM <6 GB,
`/scan` and `cmd_vel_out` rates hold. Mitigations in TROUBLESHOOTING.md.

### F1 Full 19-step mission rehearsal
One complete run of README §integrated operation in the test yard, with a
deliberate E-stop mid-run and a recovery, ending in a generated report.

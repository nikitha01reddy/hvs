# HVS-Bot Safety Architecture

## Scope and honest limits — read first
This document covers the robot's **functional** safety design (stopping,
interlocks, fault handling). **Software does not and cannot make this robot
electrically safe for an energized 33–765 kV substation.** Deployment in a
live yard additionally requires, at minimum: EMC/EMI qualification of the
complete build, insulation-coordination and clearance review, step/touch
potential assessment of the chassis and tether-free operation, site
operating procedures, and sign-off by the asset owner's electrical safety
authority. Until then, test only in de-energized or substation-like
environments (the funded TRL-4 scope).

## Layer 0 — hardware E-stop chain (independent of ALL software)
```
Battery ─ isolation switch ─ 80A fuse ─┬─ control electronics (always on)
                                       └─ E-STOP (IP65, NC) ─ 60A relay ─ MOTOR BUS
```
Pressing the E-stop opens the 60 A automotive relay and removes BTS7960
motor power **without the Raspberry Pi, the Arduino, ROS or any process in
the loop**. The Mega only *monitors* an auxiliary contact (HARDWARE_SETUP.md
§E-stop) to latch and report. Requirements: mushroom-head twist-release
switch, mounted accessible from behind the robot, mechanically latching;
wiring per HARDWARE_SETUP.md; verify with VALIDATION.md S1 at every
maintenance cycle. The pump branch may share the switched bus so E-stop also
removes pump power physically.

## Layer 1 — firmware (Arduino Mega, runs even if the Pi is dead)
- 500 ms command watchdog → motors stop, pump off.
- E-stop monitor → outputs zeroed + EN low + `reset_required` latched.
- Stall detection (PWM high, wheel still, 1 s) and optional overcurrent →
  latched fault, all motors stopped.
- Pump: refused unless motors allowed + battery OK + all wheels stationary;
  hard auto-off after commanded duration (ceiling 15 s) regardless of host.
- Latched conditions clear ONLY via CMD_RESET, and CMD_RESET is refused
  while the physical E-stop is engaged → **manual reset requirement**.
- Boot state is safe: motors disabled until the host speaks.

## Layer 2 — ROS safety manager (hvs_safety)
Gate levels consumed by cmd_mux (which also fails to STOP if the safety
stream itself goes stale for 1 s):
| Gate | Triggers | Effect |
|---|---|---|
| ESTOP | physical/software E-stop, latched stall/overcurrent | zero velocity; manual reset required |
| STOP | base telemetry stale, battery critical (<11.5 V), obstacle in stop zone, LiDAR unhealthy in autonomous modes, operator-link loss in MANUAL (or policy=stop) | zero velocity |
| SLOW | obstacle in slow zone, battery low | velocity ×0.3 |
| OK | – | normal |
Plus: sensor freshness watchdogs on every input, fault aggregation and
reporting (`hvs/safety_status.active_faults`, LoRa status + events),
communication-loss policy (stop / return_home / continue), and software
E-stop service that also commands the firmware latch.

## Layer 3 — mission manager
Any ESTOP gate → FAULT state: mission cancelled, Nav2 goals cancelled.
Recovery requires operator-confirmed `/hvs/reset_faults` **and** an explicit
mode command — the robot never resumes a mission by itself after a fault.

## Spray (vegetation) interlocks — ALL must hold, at three layers
A spray fires only when every one of these passes:
1. operator authorization set (LoRa VEG_AUTH / parameter) — default OFF
2. mission state == VEGETATION
3. target seen in-zone for ≥3 consecutive detection cycles (no single-frame,
   unverified-classification activation)
4. per-mission spray budget and cooldown not exhausted (spray_controller)
5. safety gate == OK; robot stationary (EKF twist AND wheel telemetry)
6. target inside the configured nozzle spray zone (safety_manager re-check)
7. firmware: motors allowed, battery OK, wheels stationary (re-check)
8. firmware hard duration cutoff (≤5 s commanded, 15 s absolute ceiling)
Pump shuts off on: duration expiry, any E-stop, watchdog trip, interlock
re-check failure, mission/mode change, communication-dependent stop.
Chemical handling, tank filling, spill containment and herbicide selection
are operational procedures outside this software — follow the Spray_System/
Safety_Design checklist and local regulations.

## Safe startup / shutdown
Startup: firmware boots motors-disabled → `check_hardware.sh` (devices, I2C,
telemetry, battery, E-stop state) → `start_robot.sh` → gate stays STOP until
safety inputs are healthy → operator enables MANUAL or starts a mission.
Shutdown: `shutdown_robot.sh` = software E-stop → mission stop → process
stop; firmware watchdog guarantees motor stop ≤500 ms after ROS exits; then
physical E-stop + battery isolation switch for power-down.

## Battery protection
BMS (3C, pack-internal) is the hard protection. Software: low 12.0 V →
SLOW + fault report + pump inhibit (firmware); critical 11.5 V → STOP gate.
LiFePO4 must not be discharged below ~11.0 V.

## Thermal-anomaly claims
`anomaly` / `hotspot_count` are threshold **classifications** over measured
MLX90640 temperatures (±1–2 °C typical, emissivity-dependent, behind an
HDPE dome). Reports label them as such; a qualified engineer must verify
before maintenance decisions.

## Assumptions register
1. E-stop chain built and tested exactly as Layer 0 (S1 test).
2. 60 A relay, fusing and wiring sized per BOM; BMS functional.
3. Robot operated within line of sight for TRL-4 trials; LoRa console open.
4. Flat-ground assumption for vegetation targeting (gravel yard).
5. One robot per radio channel (no LoRa addressing implemented).
6. The Pi is not hard-real-time: everything that must be fast or fail-safe
   lives in firmware or hardware, by design.

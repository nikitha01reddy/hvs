# Changelog

## 2026-12-10 — Thermal & RGB Camera Pi Fixes (ROS 2 Jazzy / Ubuntu 24.04)
- **MLX90640 dead-pixel interpolation (`mlx90640_node.py`)**: Replaced `np.clip(..., -40, 300)` with `repair_dead_pixels()`, which averages valid neighbor pixels when a sensor pixel reports out-of-range values (e.g. `-273.15 °C` observed at pixel index `555` on hardware). Prevents fake `-40.0 °C` `t_min`, skewed `t_mean`, and false relative anomaly triggers.
- **I2C init cleanup (`mlx90640_node.py`)**: Removed unused `frequency=800_000` from `busio.I2C(...)` because Linux ignores Python bus frequency and prints a `RuntimeWarning` (clock rate is set in `/boot/firmware/config.txt`).
- **Clean `Ctrl+C` shutdown on ROS 2 Jazzy (`camera_node.py`, `inspection_recorder.py`, `mlx90640_node.py`)**: Guarded `rclpy.shutdown()` with `if rclpy.ok():` because Jazzy's default SIGINT handler shuts down the context automatically.
- **Ubuntu 24.04 Blinka dependency (`requirements.txt`)**: Added `gpiod>=2.2.2,<3` for `aarch64`.

## Initial Hardware BOM & Pi Portability Updates
- **Motor drivers**: Updated Arduino Mega firmware and `HARDWARE_SETUP.md` from BTS7960 to dual **SmartElex 30D** (`MOTOR_PWM` + `MOTOR_DIR`, PWM Independent mode) and added `US_ENABLED_MASK 0b010` for single centre ultrasonic operation.
- **Motors & wheels**: Updated `wheel_radius_m: 0.050` (100 mm EasyMech wheels), `ticks_per_rev: 356.3` (`PG36M555-50.9K` 96 RPM, 50.9:1, `ME-37` 7 PPR), `max_wheel_speed_mps: 0.50`, `max_linear_mps: 0.45`, and `MAX_SPEED_TPS 600`.
- **Pi paths & ROS 2 distro portability**: Updated `/home/hvs` paths to `/home/pi` and added `scripts/_source_ros.sh` + `install_dependencies.sh` support for both ROS 2 Jazzy (24.04) and Humble (22.04).

"""Differential-drive kinematics for the HVS-Bot 4-wheel skid platform.

Pure Python (no ROS imports) so it is unit-testable with plain pytest
(hvs_ws/src/hvs_control/test/test_kinematics.py).

The four PG36M555-50.9K motors are driven as two sides (left = FL+RL,
right = FR+RR). Encoder geometry is fully configurable because the exact
counts-per-output-revolution depend on where the ME-37 7 PPR hall encoder
sits relative to the 50.9:1 planetary gearbox and on edge-counting mode —
calibrate with scripts/calibrate_odometry.py (docs/HARDWARE_SETUP.md).
"""
from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass
class DriveGeometry:
    wheel_radius_m: float = 0.050        # 100 mm EasyMech HD wheel
    track_width_m: float = 0.42          # distance between left/right wheel centres
    ticks_per_rev: float = 356.3         # 7 PPR * 50.9:1 per WHEEL revolution
                                         # (firmware counts rising edges of A)
    max_wheel_speed_mps: float = 0.50    # 96 RPM at 50 mm radius

    @property
    def ticks_per_meter(self) -> float:
        return self.ticks_per_rev / (2.0 * math.pi * self.wheel_radius_m)

    @property
    def meters_per_tick(self) -> float:
        return 1.0 / self.ticks_per_meter


def twist_to_wheel_tps(geom: DriveGeometry, v_mps: float, w_radps: float):
    """(linear, angular) -> (left_tps, right_tps), scaled into limits.

    If either wheel would exceed max_wheel_speed_mps, both are scaled
    down together so the commanded curvature is preserved.
    """
    half = geom.track_width_m / 2.0
    v_l = v_mps - w_radps * half
    v_r = v_mps + w_radps * half
    peak = max(abs(v_l), abs(v_r))
    if peak > geom.max_wheel_speed_mps > 0.0:
        scale = geom.max_wheel_speed_mps / peak
        v_l *= scale
        v_r *= scale
    return v_l * geom.ticks_per_meter, v_r * geom.ticks_per_meter


def wheel_deltas_to_odom(geom: DriveGeometry, d_left_ticks: float, d_right_ticks: float):
    """Tick deltas (side averages) -> (d_distance_m, d_theta_rad)."""
    d_l = d_left_ticks * geom.meters_per_tick
    d_r = d_right_ticks * geom.meters_per_tick
    return (d_l + d_r) / 2.0, (d_r - d_l) / geom.track_width_m


def integrate_pose(x: float, y: float, theta: float,
                   d_dist: float, d_theta: float):
    """Second-order (midpoint) pose integration."""
    mid = theta + d_theta / 2.0
    return (x + d_dist * math.cos(mid),
            y + d_dist * math.sin(mid),
            _wrap(theta + d_theta))


def _wrap(a: float) -> float:
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a

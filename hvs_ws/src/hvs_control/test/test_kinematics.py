"""Unit tests for differential-drive kinematics (no ROS)."""
import math

import pytest

from hvs_control.kinematics import (DriveGeometry, integrate_pose,
                                    twist_to_wheel_tps, wheel_deltas_to_odom)

GEOM = DriveGeometry(wheel_radius_m=0.075, track_width_m=0.42, ticks_per_rev=256.0)


def test_ticks_per_meter():
    assert GEOM.ticks_per_meter == pytest.approx(256.0 / (2 * math.pi * 0.075))


def test_straight_line_command():
    left, right = twist_to_wheel_tps(GEOM, 0.5, 0.0)
    assert left == pytest.approx(right)
    assert left == pytest.approx(0.5 * GEOM.ticks_per_meter)


def test_in_place_rotation_command():
    left, right = twist_to_wheel_tps(GEOM, 0.0, 1.0)
    assert left == pytest.approx(-right)
    assert right == pytest.approx(0.21 * GEOM.ticks_per_meter)


def test_speed_limit_preserves_curvature():
    v, w = 2.0, 1.0   # way over the 0.94 m/s wheel limit
    left, right = twist_to_wheel_tps(GEOM, v, w)
    mpt = GEOM.meters_per_tick
    vl, vr = left * mpt, right * mpt
    assert max(abs(vl), abs(vr)) == pytest.approx(GEOM.max_wheel_speed_mps, rel=1e-6)
    # curvature (ratio) preserved
    assert vl / vr == pytest.approx((v - w * 0.21) / (v + w * 0.21), rel=1e-6)


def test_forward_odometry():
    d_ticks = GEOM.ticks_per_meter * 1.0   # both sides 1 m
    d_dist, d_theta = wheel_deltas_to_odom(GEOM, d_ticks, d_ticks)
    assert d_dist == pytest.approx(1.0)
    assert d_theta == pytest.approx(0.0)


def test_rotation_odometry_full_circle():
    # opposite wheel motion of (track/2)*2*pi metres each -> 2*pi rotation
    arc = math.pi * GEOM.track_width_m
    ticks = arc * GEOM.ticks_per_meter
    d_dist, d_theta = wheel_deltas_to_odom(GEOM, -ticks, ticks)
    assert d_dist == pytest.approx(0.0, abs=1e-9)
    assert d_theta == pytest.approx(2 * math.pi)


def test_pose_integration_quarter_arc():
    # drive a 90° left arc of radius 1 m in 100 steps
    x = y = th = 0.0
    steps = 100
    for _ in range(steps):
        x, y, th = integrate_pose(x, y, th,
                                  (math.pi / 2) / steps,      # arc length 1*pi/2
                                  (math.pi / 2) / steps)
    assert th == pytest.approx(math.pi / 2, rel=1e-3)
    assert x == pytest.approx(1.0, rel=1e-3)
    assert y == pytest.approx(1.0, rel=1e-3)


def test_command_odometry_consistency():
    """Commanding (v, w) then integrating the resulting wheel motion for dt
    must reproduce (v*dt, w*dt)."""
    v, w, dt = 0.3, 0.5, 0.02
    left_tps, right_tps = twist_to_wheel_tps(GEOM, v, w)
    d_dist, d_theta = wheel_deltas_to_odom(GEOM, left_tps * dt, right_tps * dt)
    assert d_dist == pytest.approx(v * dt)
    assert d_theta == pytest.approx(w * dt)

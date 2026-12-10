"""Unit tests for the LoRa operator-link message set (no ROS, no radio)."""
import pytest

from hvs_communication import lora_protocol as lp
from hvs_motor_driver import protocol as proto


def test_status_roundtrip():
    s = lp.StatusTelemetry(
        battery_cv=1284, gate_level=1, mode=3,
        flags=lp.FLAG_BASE_OK | lp.FLAG_LIDAR_OK | lp.FLAG_VEG_AUTH,
        wp_current=2, wp_total=5,
        pose_x_cm=-1234, pose_y_cm=567, yaw_mrad=-3141,
        front_mm=842, thermal_max_dc=654, fault_flags=0x10)
    u = lp.StatusTelemetry.unpack(s.pack())
    assert u == s
    assert len(s.pack()) == lp.STATUS_SIZE


def test_status_over_radio_frame():
    s = lp.StatusTelemetry(1200, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0)
    frame = proto.build_frame(lp.L_TLM_STATUS, 5, s.pack())
    # radio frame fits a 2 Hz budget comfortably at 2.4 kbps air rate
    assert len(frame) <= 40
    out = list(proto.Parser().feed(frame))
    assert out[0].msg_id == lp.L_TLM_STATUS
    assert lp.StatusTelemetry.unpack(out[0].payload).battery_cv == 1200


def test_twist_roundtrip_and_clamp():
    v, w = lp.unpack_twist(lp.pack_twist(0.25, -0.6))
    assert v == pytest.approx(0.25, abs=0.001)
    assert w == pytest.approx(-0.6, abs=0.001)
    v, _ = lp.unpack_twist(lp.pack_twist(99.0, 0.0))   # clamps to int16 mm/s
    assert v == pytest.approx(32.767)


def test_pan_tilt_roundtrip():
    p, t = lp.unpack_pan_tilt(lp.pack_pan_tilt(-45.5, 30.1))
    assert p == pytest.approx(-45.5, abs=0.05)
    assert t == pytest.approx(30.1, abs=0.05)


def test_corrupted_radio_frame_dropped():
    s = lp.StatusTelemetry(1200, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0)
    frame = bytearray(proto.build_frame(lp.L_TLM_STATUS, 5, s.pack()))
    frame[10] ^= 0x55                      # single-byte corruption on air
    parser = proto.Parser()
    assert list(parser.feed(bytes(frame))) == []
    assert parser.crc_errors >= 1

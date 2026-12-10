"""Unit tests for the Pi<->Arduino framed protocol (no ROS, no hardware).

Run: pytest hvs_ws/src/hvs_motor_driver/test/test_protocol.py
These mirror firmware/arduino_mega/hvs_firmware/protocol.h — if either side
changes, this suite is the contract check.
"""
import struct

import pytest

from hvs_motor_driver import protocol as p


def test_crc16_known_vector():
    # CRC16-CCITT (poly 0x1021, init 0xFFFF) of "123456789" is 0x29B1
    assert p.crc16_ccitt(b"123456789") == 0x29B1


def test_frame_roundtrip_empty_payload():
    frame = p.build_frame(p.MSG_CMD_PING, 7)
    parser = p.Parser()
    out = list(parser.feed(frame))
    assert len(out) == 1
    assert out[0].msg_id == p.MSG_CMD_PING
    assert out[0].seq == 7
    assert out[0].payload == b""


def test_frame_roundtrip_cmd_vel():
    payload = p.pack_cmd_vel(-512, 1300)
    frame = p.build_frame(p.MSG_CMD_VEL, 1, payload)
    out = list(p.Parser().feed(frame))
    assert struct.unpack("<hh", out[0].payload) == (-512, 1300)


def test_cmd_vel_clamps_to_int16():
    left, right = struct.unpack("<hh", p.pack_cmd_vel(1e9, -1e9))
    assert (left, right) == (32767, -32768)


def test_parser_handles_split_delivery():
    frame = p.build_frame(p.MSG_CMD_PUMP, 3, p.pack_pump(True, 1500))
    parser = p.Parser()
    out = []
    for i in range(len(frame)):                 # one byte at a time
        out += list(parser.feed(frame[i:i + 1]))
    assert len(out) == 1
    assert out[0].payload == p.pack_pump(True, 1500)


def test_parser_resyncs_after_garbage_and_bad_crc():
    good = p.build_frame(p.MSG_CMD_PING, 1)
    corrupted = bytearray(p.build_frame(p.MSG_CMD_PING, 2))
    corrupted[-1] ^= 0xFF                       # break the CRC
    stream = b"\x00\xAAnoise" + bytes(corrupted) + b"\xAA\x55" [:1] + good + good
    parser = p.Parser()
    out = list(parser.feed(stream))
    assert [f.seq for f in out] == [1, 1]
    assert parser.crc_errors >= 1


def test_telemetry_pack_unpack_roundtrip():
    t = p.Telemetry(
        encoder_ticks=(-100000, 100000, 42, -42),
        wheel_speed_tps=(-1400, 1400, 0, 7),
        pwm=(-255, 255, 0, 128),
        battery_v=12.84,
        ultrasonic_m=(0.254, 1.5, 0.0),
        status=p.ST_MOTORS_ENABLED | p.ST_PUMP_ON,
        faults=p.FLT_LOW_BATT | p.FLT_STALL_FR,
    )
    payload = p.pack_telemetry(t)
    assert len(payload) == p.TELEMETRY_SIZE == 42
    u = p.unpack_telemetry(payload)
    assert u.encoder_ticks == t.encoder_ticks
    assert u.wheel_speed_tps == t.wheel_speed_tps
    assert u.pwm == t.pwm
    assert u.battery_v == pytest.approx(12.84, abs=0.005)
    assert u.ultrasonic_m[0] == pytest.approx(0.254, abs=0.0005)
    assert u.ultrasonic_m[2] == 0.0             # 0 mm -> invalid -> 0.0
    assert u.motors_enabled and u.pump_on
    assert not u.estop_physical and not u.watchdog_tripped
    assert set(u.fault_names()) == {"battery_low", "motor_stall_front_right"}


def test_telemetry_via_frame():
    t = p.Telemetry((0, 0, 0, 0), (0, 0, 0, 0), (0, 0, 0, 0),
                    12.0, (1.0, 1.0, 1.0), p.ST_ESTOP_PHYSICAL | p.ST_RESET_REQUIRED, 0)
    frame = p.build_frame(p.MSG_TELEMETRY, 9, p.pack_telemetry(t))
    out = list(p.Parser().feed(frame))
    u = p.unpack_telemetry(out[0].payload)
    assert u.estop_physical and u.reset_required


def test_bad_telemetry_length_rejected():
    with pytest.raises(ValueError):
        p.unpack_telemetry(b"\x00" * 10)


def test_config_pack():
    pid, val = struct.unpack("<Bf", p.pack_config(p.CFG_KI, 2.5))
    assert pid == p.CFG_KI
    assert val == pytest.approx(2.5)


def test_payload_too_long_raises():
    with pytest.raises(ValueError):
        p.build_frame(0x01, 0, b"x" * (p.MAX_PAYLOAD + 1))

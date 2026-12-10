"""HVS-Bot host-link protocol (Raspberry Pi <-> Arduino Mega).

Pure-Python mirror of firmware/arduino_mega/hvs_firmware/protocol.h.
Also reused as the framing layer of the LoRa operator link
(hvs_communication). No ROS imports here so it can be unit-tested with
plain pytest (hvs_ws/src/hvs_motor_driver/test/test_protocol.py).

Frame: 0xAA 0x55 | LEN | MSG_ID | SEQ | PAYLOAD[LEN] | CRC16_L CRC16_H
CRC16-CCITT (poly 0x1021, init 0xFFFF) over LEN..PAYLOAD.
All multi-byte payload fields are little-endian.
"""
from __future__ import annotations

import struct
from dataclasses import dataclass
from typing import Iterator, Optional

SOF1 = 0xAA
SOF2 = 0x55
MAX_PAYLOAD = 64

# Host -> MCU
MSG_CMD_VEL = 0x01      # int16 left_tps, int16 right_tps
MSG_CMD_PUMP = 0x02     # u8 enable, u16 max_duration_ms
MSG_CMD_ESTOP = 0x03    # u8 assert/clear-request
MSG_CMD_RESET = 0x04
MSG_CMD_CONFIG = 0x05   # u8 param_id, float32 value
MSG_CMD_PING = 0x06

# MCU -> Host
MSG_TELEMETRY = 0x81
MSG_ACK = 0x82
MSG_HELLO = 0x83

ACK_OK, ACK_REJECTED, ACK_BAD_PARAM = 0, 1, 2

CFG_KP, CFG_KI, CFG_KD = 0, 1, 2
CFG_ACCEL_LIMIT, CFG_BATT_SCALE, CFG_BATT_LOW_V, CFG_CURRENT_LIM_A = 3, 4, 5, 6

# Telemetry status bits
ST_ESTOP_PHYSICAL = 1 << 0
ST_ESTOP_SOFTWARE = 1 << 1
ST_MOTORS_ENABLED = 1 << 2
ST_PUMP_ON = 1 << 3
ST_WATCHDOG = 1 << 4
ST_RESET_REQUIRED = 1 << 5

# Telemetry fault bits
FLT_STALL_FL = 1 << 0
FLT_STALL_FR = 1 << 1
FLT_STALL_RL = 1 << 2
FLT_STALL_RR = 1 << 3
FLT_LOW_BATT = 1 << 4
FLT_ULTRASONIC = 1 << 5
FLT_OVERCURR = 1 << 6

FAULT_NAMES = {
    FLT_STALL_FL: "motor_stall_front_left",
    FLT_STALL_FR: "motor_stall_front_right",
    FLT_STALL_RL: "motor_stall_rear_left",
    FLT_STALL_RR: "motor_stall_rear_right",
    FLT_LOW_BATT: "battery_low",
    FLT_ULTRASONIC: "ultrasonic_sensor_fault",
    FLT_OVERCURR: "motor_overcurrent",
}

_TELEMETRY_STRUCT = struct.Struct("<4i4h4hH3HBB")  # 42 bytes
TELEMETRY_SIZE = _TELEMETRY_STRUCT.size
assert TELEMETRY_SIZE == 42


def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def build_frame(msg_id: int, seq: int, payload: bytes = b"") -> bytes:
    if len(payload) > MAX_PAYLOAD:
        raise ValueError(f"payload too long: {len(payload)} > {MAX_PAYLOAD}")
    body = bytes([len(payload), msg_id & 0xFF, seq & 0xFF]) + payload
    crc = crc16_ccitt(body)
    return bytes([SOF1, SOF2]) + body + struct.pack("<H", crc)


@dataclass
class Frame:
    msg_id: int
    seq: int
    payload: bytes


class Parser:
    """Byte-stream parser, resynchronising on the 0xAA 0x55 preamble."""

    def __init__(self) -> None:
        self._buf = bytearray()
        self.crc_errors = 0
        self.frames_ok = 0

    def feed(self, data: bytes) -> Iterator[Frame]:
        self._buf.extend(data)
        while True:
            frame = self._try_extract()
            if frame is None:
                return
            yield frame

    def _try_extract(self) -> Optional[Frame]:
        buf = self._buf
        # find preamble
        while len(buf) >= 2 and not (buf[0] == SOF1 and buf[1] == SOF2):
            buf.pop(0)
        if len(buf) < 7:  # SOF(2)+LEN+ID+SEQ+CRC(2) minimum
            return None
        length = buf[2]
        if length > MAX_PAYLOAD:
            buf.pop(0)  # bad length: discard one byte, resync
            return None if len(buf) < 7 else self._try_extract()
        total = 2 + 3 + length + 2
        if len(buf) < total:
            return None
        body = bytes(buf[2:2 + 3 + length])
        rx_crc = struct.unpack_from("<H", buf, 2 + 3 + length)[0]
        if crc16_ccitt(body) == rx_crc:
            frame = Frame(msg_id=body[1], seq=body[2], payload=body[3:])
            del buf[:total]
            self.frames_ok += 1
            return frame
        # bad CRC: discard the first SOF byte and resync
        self.crc_errors += 1
        buf.pop(0)
        return self._try_extract()


# ----------------------------- payload helpers ---------------------------

def pack_cmd_vel(left_tps: int, right_tps: int) -> bytes:
    clamp = lambda v: max(-32768, min(32767, int(round(v))))
    return struct.pack("<hh", clamp(left_tps), clamp(right_tps))


def pack_pump(enable: bool, max_duration_ms: int = 0) -> bytes:
    return struct.pack("<BH", 1 if enable else 0, max(0, min(65535, int(max_duration_ms))))


def pack_estop(assert_estop: bool) -> bytes:
    return struct.pack("<B", 1 if assert_estop else 0)


def pack_config(param_id: int, value: float) -> bytes:
    return struct.pack("<Bf", param_id & 0xFF, float(value))


@dataclass
class Telemetry:
    encoder_ticks: tuple          # 4x int32, FL FR RL RR
    wheel_speed_tps: tuple        # 4x int16
    pwm: tuple                    # 4x int16
    battery_v: float
    ultrasonic_m: tuple           # 3x float, 0.0 = invalid
    status: int
    faults: int

    @property
    def estop_physical(self) -> bool: return bool(self.status & ST_ESTOP_PHYSICAL)
    @property
    def estop_software(self) -> bool: return bool(self.status & ST_ESTOP_SOFTWARE)
    @property
    def motors_enabled(self) -> bool: return bool(self.status & ST_MOTORS_ENABLED)
    @property
    def pump_on(self) -> bool: return bool(self.status & ST_PUMP_ON)
    @property
    def watchdog_tripped(self) -> bool: return bool(self.status & ST_WATCHDOG)
    @property
    def reset_required(self) -> bool: return bool(self.status & ST_RESET_REQUIRED)

    def fault_names(self) -> list:
        return [name for bit, name in FAULT_NAMES.items() if self.faults & bit]


def unpack_telemetry(payload: bytes) -> Telemetry:
    if len(payload) != TELEMETRY_SIZE:
        raise ValueError(f"telemetry payload must be {TELEMETRY_SIZE} bytes, got {len(payload)}")
    v = _TELEMETRY_STRUCT.unpack(payload)
    return Telemetry(
        encoder_ticks=v[0:4],
        wheel_speed_tps=v[4:8],
        pwm=v[8:12],
        battery_v=v[12] / 100.0,
        ultrasonic_m=tuple((mm / 1000.0) if mm > 0 else 0.0 for mm in v[13:16]),
        status=v[16],
        faults=v[17],
    )


def pack_telemetry(t: Telemetry) -> bytes:
    """Inverse of unpack_telemetry (used by tests and the protocol simulator)."""
    return _TELEMETRY_STRUCT.pack(
        *t.encoder_ticks, *t.wheel_speed_tps, *t.pwm,
        int(round(t.battery_v * 100.0)),
        *(int(round(m * 1000.0)) for m in t.ultrasonic_m),
        t.status, t.faults,
    )

"""HVS-Bot LoRa operator-link message set (433 MHz, UART transparent mode).

Reuses the CRC16-framed transport from hvs_motor_driver.protocol — the same
framing runs over the radio, so corrupted air frames are dropped by CRC.
Documented in docs/PROTOCOL.md §LoRa link. Pure Python, pytest-covered
(hvs_ws/src/hvs_communication/test/test_lora_protocol.py).

Bandwidth note: an E32-433T at 2.4 kbps air rate moves ~300 B/s; the status
telemetry frame is 29 B + 7 framing = 36 B, so 2 Hz telemetry plus events
fits comfortably.
"""
from __future__ import annotations

import struct
from dataclasses import dataclass

# Operator -> robot
L_CMD_TWIST = 0x10         # int16 v_mm_s, int16 w_mrad_s
L_CMD_MODE = 0x11          # u8 MissionStatus.STATE_*
L_CMD_ESTOP = 0x12         # (empty) assert software E-stop
L_CMD_RESET = 0x13         # (empty) operator-confirmed fault reset
L_CMD_START_MISSION = 0x14 # u8 flags: bit0 inspection, bit1 vegetation
L_CMD_RETURN_HOME = 0x15   # (empty)
L_CMD_VEG_AUTH = 0x16      # u8 enable (spray authorization)
L_CMD_CAPTURE = 0x17       # (empty) manual inspection capture
L_CMD_PING = 0x18          # (empty) keepalive
L_CMD_PAN_TILT = 0x19      # int16 pan_deg_x10, int16 tilt_deg_x10

MISSION_FLAG_INSPECTION = 0x01
MISSION_FLAG_VEGETATION = 0x02

# Robot -> operator
L_TLM_STATUS = 0x90
L_TLM_EVENT = 0x91         # utf-8 text (<= 48 bytes)
L_ACK = 0x92               # u8 cmd_id, u8 result (0 ok)

_STATUS_STRUCT = struct.Struct("<HBBBBBhhhHhB")  # 17 bytes... see fields
STATUS_SIZE = _STATUS_STRUCT.size


@dataclass
class StatusTelemetry:
    battery_cv: int        # centivolts
    gate_level: int        # SafetyStatus.GATE_*
    mode: int              # MissionStatus.STATE_*
    flags: int             # bit0 estop_phy, 1 estop_sw, 2 pump, 3 comm... see below
    wp_current: int
    wp_total: int
    pose_x_cm: int         # map-frame pose, cm (int16)
    pose_y_cm: int
    yaw_mrad: int
    front_mm: int          # nearest front obstacle, mm (0 = none)
    thermal_max_dc: int    # deci-degC of last thermal max
    fault_flags: int

    def pack(self) -> bytes:
        return _STATUS_STRUCT.pack(
            self.battery_cv & 0xFFFF, self.gate_level & 0xFF, self.mode & 0xFF,
            self.flags & 0xFF, self.wp_current & 0xFF, self.wp_total & 0xFF,
            _i16(self.pose_x_cm), _i16(self.pose_y_cm), _i16(self.yaw_mrad),
            self.front_mm & 0xFFFF, _i16(self.thermal_max_dc),
            self.fault_flags & 0xFF)

    @classmethod
    def unpack(cls, payload: bytes) -> "StatusTelemetry":
        if len(payload) != STATUS_SIZE:
            raise ValueError(f"status payload must be {STATUS_SIZE} bytes")
        return cls(*_STATUS_STRUCT.unpack(payload))


# status flag bits
FLAG_ESTOP_PHY = 1 << 0
FLAG_ESTOP_SW = 1 << 1
FLAG_PUMP_ON = 1 << 2
FLAG_BASE_OK = 1 << 3
FLAG_LIDAR_OK = 1 << 4
FLAG_VEG_AUTH = 1 << 5
FLAG_RESET_REQ = 1 << 6


def _i16(v: int) -> int:
    return max(-32768, min(32767, int(v)))


def pack_twist(v_mps: float, w_radps: float) -> bytes:
    return struct.pack("<hh", _i16(round(v_mps * 1000)), _i16(round(w_radps * 1000)))


def unpack_twist(payload: bytes):
    v_mm, w_mrad = struct.unpack("<hh", payload)
    return v_mm / 1000.0, w_mrad / 1000.0


def pack_pan_tilt(pan_deg: float, tilt_deg: float) -> bytes:
    return struct.pack("<hh", _i16(round(pan_deg * 10)), _i16(round(tilt_deg * 10)))


def unpack_pan_tilt(payload: bytes):
    p, t = struct.unpack("<hh", payload)
    return p / 10.0, t / 10.0

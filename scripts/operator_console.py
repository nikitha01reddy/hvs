#!/usr/bin/env python3
"""HVS-Bot operator console (laptop side of the LoRa link).

Connects to the Arduino Nano receiver (firmware/arduino_nano_rx) over USB
and speaks the framed LoRa protocol (docs/PROTOCOL.md §LoRa). Prints live
telemetry and takes line commands. Keepalive pings run automatically —
closing this console (or losing radio range) triggers the robot's
communication-loss response.

Usage:
    python3 scripts/operator_console.py --port /dev/ttyUSB0

Commands:
    manual | standby        switch operating mode
    start [i] [v]           start mission (i=inspection, v=vegetation)
    home                    return to home position
    estop                   SOFTWARE E-STOP (hardware button is primary!)
    reset                   operator-confirmed fault reset
    auth on|off             authorize / revoke vegetation spraying
    capture                 manual inspection capture
    pan <deg> <deg>         pan/tilt the camera head
    w/s/a/d                 jog fwd/back/left/right   x = stop
    q                       quit

Dependency: pip install pyserial  (requirements.txt)
"""
import argparse
import struct
import sys
import threading
import time
from pathlib import Path

# reuse the robot's own protocol modules without installing the workspace
_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(_ROOT / "hvs_ws" / "src" / "hvs_motor_driver"))
sys.path.insert(0, str(_ROOT / "hvs_ws" / "src" / "hvs_communication"))
from hvs_motor_driver import protocol as proto            # noqa: E402
from hvs_communication import lora_protocol as lp         # noqa: E402

try:
    import serial
except ImportError:
    sys.exit("pyserial required: pip install pyserial")

GATES = {0: "OK", 1: "SLOW", 2: "STOP", 3: "ESTOP"}
MODES = {0: "BOOT", 1: "STANDBY", 2: "MANUAL", 3: "AUTO", 4: "INSPECT",
         5: "VEGETATION", 6: "RETURN", 7: "COMPLETE", 8: "FAULT"}
JOG_V, JOG_W = 0.25, 0.6


class Console:
    def __init__(self, port: str, baud: int) -> None:
        self.ser = serial.Serial(port, baud, timeout=0.1)
        self.parser = proto.Parser()
        self.seq = 0
        self.last_status: lp.StatusTelemetry | None = None
        self.last_rx = 0.0
        self.running = True

    def send(self, msg_id: int, payload: bytes = b"") -> None:
        self.seq = (self.seq + 1) & 0xFF
        self.ser.write(proto.build_frame(msg_id, self.seq, payload))

    # ------------------------------ rx ------------------------------
    def rx_loop(self) -> None:
        while self.running:
            data = self.ser.read(128)
            if not data:
                continue
            for frame in self.parser.feed(data):
                self.last_rx = time.time()
                if frame.msg_id == lp.L_TLM_STATUS:
                    try:
                        self.last_status = lp.StatusTelemetry.unpack(frame.payload)
                        self.print_status()
                    except ValueError:
                        pass
                elif frame.msg_id == lp.L_TLM_EVENT:
                    print(f"\n[EVENT] {frame.payload.decode('utf-8', 'replace')}")
                elif frame.msg_id == lp.L_ACK:
                    cmd, result = frame.payload[0], frame.payload[1]
                    print(f"\n[ACK] cmd 0x{cmd:02X} -> {'OK' if result == 0 else 'FAIL'}")

    def print_status(self) -> None:
        s = self.last_status
        if s is None:
            return
        f = s.flags
        flags = "".join([
            "E" if f & lp.FLAG_ESTOP_PHY else "-",
            "e" if f & lp.FLAG_ESTOP_SW else "-",
            "P" if f & lp.FLAG_PUMP_ON else "-",
            "B" if f & lp.FLAG_BASE_OK else "!",
            "L" if f & lp.FLAG_LIDAR_OK else "!",
            "A" if f & lp.FLAG_VEG_AUTH else "-",
            "R" if f & lp.FLAG_RESET_REQ else "-",
        ])
        line = (f"\r{MODES.get(s.mode, '?'):10s} gate={GATES.get(s.gate_level, '?'):5s} "
                f"bat={s.battery_cv / 100:.2f}V wp={s.wp_current}/{s.wp_total} "
                f"pos=({s.pose_x_cm / 100:+.2f},{s.pose_y_cm / 100:+.2f})m "
                f"yaw={s.yaw_mrad / 1000:+.2f} front={s.front_mm / 1000:.2f}m "
                f"Tmax={s.thermal_max_dc / 10:.1f}C flt=0x{s.fault_flags:02X} [{flags}] ")
        print(line, end="", flush=True)

    # ---------------------------- keepalive ----------------------------
    def ping_loop(self) -> None:
        while self.running:
            self.send(lp.L_CMD_PING)
            time.sleep(1.0)

    # ----------------------------- commands -----------------------------
    def handle(self, cmd: str) -> None:
        parts = cmd.strip().split()
        if not parts:
            return
        c = parts[0].lower()
        if c == "q":
            self.running = False
        elif c == "manual":
            self.send(lp.L_CMD_MODE, bytes([2]))
        elif c == "standby":
            self.send(lp.L_CMD_MODE, bytes([1]))
        elif c == "start":
            flags = 0
            if "i" in parts[1:]:
                flags |= lp.MISSION_FLAG_INSPECTION
            if "v" in parts[1:]:
                flags |= lp.MISSION_FLAG_VEGETATION
            if flags == 0:
                flags = lp.MISSION_FLAG_INSPECTION
            self.send(lp.L_CMD_START_MISSION, bytes([flags]))
        elif c == "home":
            self.send(lp.L_CMD_RETURN_HOME)
        elif c == "estop":
            self.send(lp.L_CMD_ESTOP)
            print("SOFTWARE E-STOP SENT — use the physical button for emergencies")
        elif c == "reset":
            self.send(lp.L_CMD_RESET)
        elif c == "auth" and len(parts) == 2:
            self.send(lp.L_CMD_VEG_AUTH, bytes([1 if parts[1] == "on" else 0]))
        elif c == "capture":
            self.send(lp.L_CMD_CAPTURE)
        elif c == "pan" and len(parts) == 3:
            self.send(lp.L_CMD_PAN_TILT,
                      lp.pack_pan_tilt(float(parts[1]), float(parts[2])))
        elif c in ("w", "s", "a", "d", "x"):
            v = {"w": JOG_V, "s": -JOG_V}.get(c, 0.0)
            w = {"a": JOG_W, "d": -JOG_W}.get(c, 0.0)
            # a jog burst ~1 s; cmd_mux's source timeout stops it after
            for _ in range(8):
                self.send(lp.L_CMD_TWIST, lp.pack_twist(v, w))
                time.sleep(0.12)
        else:
            print("commands: manual standby start[i v] home estop reset "
                  "auth on|off capture pan <p> <t> w/s/a/d x q")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--port", default="/dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=115200,
                    help="Nano USB baud (115200; the Nano<->E32 leg runs 9600)")
    args = ap.parse_args()
    con = Console(args.port, args.baud)
    threading.Thread(target=con.rx_loop, daemon=True).start()
    threading.Thread(target=con.ping_loop, daemon=True).start()
    print(__doc__)
    try:
        while con.running:
            con.handle(input("\n> "))
    except (KeyboardInterrupt, EOFError):
        pass
    con.running = False
    return 0


if __name__ == "__main__":
    sys.exit(main())

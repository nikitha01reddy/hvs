#!/usr/bin/env python3
"""Odometry calibration helper (docs/HARDWARE_SETUP.md §Odometry).

The 256 CPR hall encoders' effective ticks-per-WHEEL-revolution depends on
where the disc sits relative to the 50GX-5078 planetary gearbox, so it must
be measured, not assumed. Two tests, run with ROS NOT running (this script
talks straight to the firmware):

  ticks   — wheels OFF the ground: mark a wheel, rotate it exactly N full
            turns BY HAND, read the tick delta -> ticks_per_rev
  track   — robot ON the ground: it slowly rotates ~360° in place; you
            measure the actual rotation -> effective track width

Write the results into hvs_bringup/config/hvs_params.yaml (base_bridge and
odometry_node must match) and firmware MAX_SPEED_TPS if needed.

Usage:
  python3 scripts/calibrate_odometry.py ticks --turns 5
  python3 scripts/calibrate_odometry.py track --wheel-radius 0.075 --ticks-per-rev <measured>
"""
import argparse
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent /
                       "hvs_ws" / "src" / "hvs_motor_driver"))
from hvs_motor_driver import protocol as proto  # noqa: E402

try:
    import serial
except ImportError:
    sys.exit("pyserial required: pip install pyserial")


class Link:
    def __init__(self, port: str):
        self.ser = serial.Serial(port, 115200, timeout=0.1)
        time.sleep(2.0)  # Mega resets on open
        self.parser = proto.Parser()
        self.seq = 0
        self.telem = None

    def pump_frames(self, duration: float) -> None:
        t0 = time.time()
        while time.time() - t0 < duration:
            for f in self.parser.feed(self.ser.read(256)):
                if f.msg_id == proto.MSG_TELEMETRY:
                    self.telem = proto.unpack_telemetry(f.payload)

    def send(self, msg_id: int, payload: bytes = b"") -> None:
        self.seq = (self.seq + 1) & 0xFF
        self.ser.write(proto.build_frame(msg_id, self.seq, payload))

    def wait_telemetry(self):
        self.pump_frames(1.0)
        if self.telem is None:
            sys.exit("No telemetry from firmware — is it flashed and wired?")
        return self.telem


def cmd_ticks(link: Link, turns: int) -> None:
    t = link.wait_telemetry()
    start = list(t.encoder_ticks)
    print(f"Start ticks: {start}")
    input(f"Rotate ONE wheel exactly {turns} full turns by hand, then press Enter...")
    link.pump_frames(1.0)
    end = list(link.telem.encoder_ticks)
    deltas = [e - s for s, e in zip(start, end)]
    print(f"End ticks:   {end}")
    print(f"Deltas:      {deltas}")
    moved = max(range(4), key=lambda i: abs(deltas[i]))
    tpr = abs(deltas[moved]) / turns
    names = ["FL", "FR", "RL", "RR"]
    print(f"\nWheel {names[moved]} moved: ticks_per_rev = {tpr:.1f}")
    print("Set `ticks_per_rev` in hvs_bringup/config/hvs_params.yaml "
          "(base_bridge AND odometry_node).")
    if deltas[moved] < 0:
        print(f"NOTE: forward hand-rotation gave NEGATIVE ticks on {names[moved]}: "
              "flip its bit in ENC_INVERT_MASK (firmware config.h).")


def cmd_track(link: Link, wheel_radius: float, ticks_per_rev: float) -> None:
    print("ROBOT WILL ROTATE IN PLACE SLOWLY. Clear 1 m around it.")
    input("Mark the robot's heading, press Enter to start...")
    link.wait_telemetry()
    start = list(link.telem.encoder_ticks)
    tps = max(150, min(400, int(0.25 * ticks_per_rev)))  # ~gentle quarter rev/s
    t0 = time.time()
    try:
        while time.time() - t0 < 12.0:
            link.send(proto.MSG_CMD_VEL, proto.pack_cmd_vel(-tps, tps))
            link.pump_frames(0.1)
    finally:
        for _ in range(5):
            link.send(proto.MSG_CMD_VEL, proto.pack_cmd_vel(0, 0))
            link.pump_frames(0.1)
    end = list(link.telem.encoder_ticks)
    d = [e - s for s, e in zip(start, end)]
    left = (d[0] + d[2]) / 2.0
    right = (d[1] + d[3]) / 2.0
    mpt = 2 * math.pi * wheel_radius / ticks_per_rev
    arc = (abs(left) + abs(right)) / 2.0 * mpt
    deg = float(input("How many DEGREES did the robot actually rotate "
                      "(e.g. 360, 345)? "))
    theta = math.radians(deg)
    track = 2.0 * arc / theta
    print(f"\nMeasured effective track width: {track:.3f} m")
    print("Set `track_width_m` in hvs_bringup/config/hvs_params.yaml. "
          "Skid-steer platforms read wider than the physical spacing — "
          "that is expected.")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("test", choices=["ticks", "track"])
    ap.add_argument("--port", default="/dev/hvs_arduino")
    ap.add_argument("--turns", type=int, default=5)
    ap.add_argument("--wheel-radius", type=float, default=0.050)
    ap.add_argument("--ticks-per-rev", type=float, default=356.3)
    args = ap.parse_args()
    try:
        link = Link(args.port)
    except Exception:
        link = Link("/dev/ttyACM0")
    if args.test == "ticks":
        cmd_ticks(link, args.turns)
    else:
        cmd_track(link, args.wheel_radius, args.ticks_per_rev)
    return 0


if __name__ == "__main__":
    sys.exit(main())

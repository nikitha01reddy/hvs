"""hvs_imu.imu_calibrate — stationary IMU calibration procedure.

Place the robot on level ground, keep it completely still, then run:

    ros2 run hvs_imu imu_calibrate --samples 2000 \
        --output ~/hvs_config/imu_calibration.yaml

Measures gyro bias (mean rate at rest) and accelerometer bias
(deviation from [0, 0, +g]). Point mpu6050_node's `calibration_file`
parameter at the output file (hvs_bringup/config/hvs_params.yaml).
"""
from __future__ import annotations

import argparse
import os
import statistics
import sys
import time

import yaml

from hvs_imu.mpu6050 import Mpu6050, GRAVITY


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bus", type=int, default=1)
    parser.add_argument("--address", type=lambda s: int(s, 0), default=0x68)
    parser.add_argument("--samples", type=int, default=2000)
    parser.add_argument("--output", default=os.path.expanduser("~/hvs_config/imu_calibration.yaml"))
    args = parser.parse_args(argv)

    print("IMU calibration: keep the robot STILL and LEVEL.")
    dev = Mpu6050(args.bus, args.address)
    dev.initialize()
    time.sleep(0.5)

    ax, ay, az, gx, gy, gz = [], [], [], [], [], []
    t0 = time.time()
    for i in range(args.samples):
        accel, gyro, _ = dev.read_si()
        ax.append(accel[0]); ay.append(accel[1]); az.append(accel[2])
        gx.append(gyro[0]); gy.append(gyro[1]); gz.append(gyro[2])
        if i % 200 == 0:
            print(f"  {i}/{args.samples}")
        time.sleep(0.005)
    dev.close()
    dur = time.time() - t0

    gyro_bias = [statistics.fmean(gx), statistics.fmean(gy), statistics.fmean(gz)]
    accel_bias = [statistics.fmean(ax), statistics.fmean(ay),
                  statistics.fmean(az) - GRAVITY]
    gyro_noise = [statistics.pstdev(gx), statistics.pstdev(gy), statistics.pstdev(gz)]

    # sanity: motion during calibration invalidates it
    if max(gyro_noise) > 0.05:
        print("ERROR: too much motion detected during calibration "
              f"(gyro stddev {max(gyro_noise):.3f} rad/s). Re-run while still.",
              file=sys.stderr)
        return 1

    out = {
        "gyro_bias_radps": [round(v, 6) for v in gyro_bias],
        "accel_bias_mps2": [round(v, 6) for v in accel_bias],
        "gyro_noise_stddev_radps": [round(v, 6) for v in gyro_noise],
        "samples": args.samples,
        "duration_s": round(dur, 1),
        "generated": time.strftime("%Y-%m-%d %H:%M:%S"),
    }
    os.makedirs(os.path.dirname(os.path.abspath(args.output)), exist_ok=True)
    with open(args.output, "w") as f:
        yaml.safe_dump(out, f, default_flow_style=False)
    print(f"\nWrote {args.output}")
    print(f"  gyro bias  (rad/s): {out['gyro_bias_radps']}")
    print(f"  accel bias (m/s^2): {out['accel_bias_mps2']}")
    return 0


if __name__ == "__main__":
    sys.exit(main())

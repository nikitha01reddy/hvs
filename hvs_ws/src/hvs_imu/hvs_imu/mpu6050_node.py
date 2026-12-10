"""hvs_imu.mpu6050_node — MPU6050 ROS 2 driver.

Publishes sensor_msgs/Imu:
- imu/data_raw: calibrated accel + gyro, orientation invalid
- imu/data: adds complementary-filter roll/pitch and integrated yaw
  (yaw is relative and drifts; robot_localization fuses yaw *rate*).

Calibration offsets come from config/imu_calibration.yaml, produced with
`ros2 run hvs_imu imu_calibrate` while the robot is stationary and level.
Also publishes hvs/imu_ok (std_msgs/Bool) for the safety manager and
hvs/tilt_deg (std_msgs/Float32) for roll-over monitoring.
"""
from __future__ import annotations

import math
import os

import rclpy
from rclpy.node import Node

import yaml
from sensor_msgs.msg import Imu, Temperature
from std_msgs.msg import Bool, Float32

from hvs_imu.mpu6050 import Mpu6050, GRAVITY


class Mpu6050Node(Node):
    def __init__(self) -> None:
        super().__init__("mpu6050_node")
        self.declare_parameter("i2c_bus", 1)
        self.declare_parameter("i2c_address", 0x68)
        self.declare_parameter("rate_hz", 100.0)
        self.declare_parameter("frame_id", "imu_link")
        self.declare_parameter("calibration_file", "")
        self.declare_parameter("complementary_alpha", 0.98)
        self.declare_parameter("tilt_warn_deg", 20.0)

        self.offsets = {"gyro": [0.0, 0.0, 0.0], "accel": [0.0, 0.0, 0.0]}
        self._load_calibration()

        self.pub_raw = self.create_publisher(Imu, "imu/data_raw", 50)
        self.pub_data = self.create_publisher(Imu, "imu/data", 50)
        self.pub_temp = self.create_publisher(Temperature, "imu/temperature", 5)
        self.pub_ok = self.create_publisher(Bool, "hvs/imu_ok", 5)
        self.pub_tilt = self.create_publisher(Float32, "hvs/tilt_deg", 5)

        self.roll = self.pitch = self.yaw = 0.0
        self._last_t = None
        self._fail_count = 0
        self.dev = None
        self._connect()

        self.create_timer(1.0 / float(self.get_parameter("rate_hz").value), self._tick)
        self.create_timer(1.0, self._health_tick)

    def _load_calibration(self) -> None:
        path = self.get_parameter("calibration_file").value
        if path and os.path.isfile(path):
            with open(path) as f:
                data = yaml.safe_load(f) or {}
            self.offsets["gyro"] = [float(v) for v in data.get("gyro_bias_radps", [0, 0, 0])]
            self.offsets["accel"] = [float(v) for v in data.get("accel_bias_mps2", [0, 0, 0])]
            self.get_logger().info(f"Loaded IMU calibration from {path}")
        else:
            self.get_logger().warning(
                "No IMU calibration file; run `ros2 run hvs_imu imu_calibrate` "
                "(docs/HARDWARE_SETUP.md §IMU) for accurate odometry fusion.")

    def _connect(self) -> None:
        try:
            self.dev = Mpu6050(int(self.get_parameter("i2c_bus").value),
                               int(self.get_parameter("i2c_address").value))
            self.dev.initialize()
            self.get_logger().info("MPU6050 initialised")
            self._fail_count = 0
        except Exception as e:  # noqa: BLE001 - any I2C failure
            self.dev = None
            self.get_logger().error(f"MPU6050 init failed: {e}")

    def _tick(self) -> None:
        if self.dev is None:
            self._fail_count += 1
            if self._fail_count % 200 == 1:
                self._connect()
            return
        try:
            accel, gyro, temp_c = self.dev.read_si()
        except Exception as e:  # noqa: BLE001
            self._fail_count += 1
            if self._fail_count in (1, 50):
                self.get_logger().error(f"MPU6050 read failed: {e}")
            if self._fail_count > 200:
                self.dev = None
            return
        self._fail_count = 0

        go = self.offsets["gyro"]
        ao = self.offsets["accel"]
        gx, gy, gz = (gyro[i] - go[i] for i in range(3))
        ax, ay, az = (accel[i] - ao[i] for i in range(3))

        now = self.get_clock().now()
        stamp = now.to_msg()
        t = now.nanoseconds * 1e-9
        dt = (t - self._last_t) if self._last_t else 0.0
        self._last_t = t

        raw = Imu()
        raw.header.stamp = stamp
        raw.header.frame_id = self.get_parameter("frame_id").value
        raw.linear_acceleration.x, raw.linear_acceleration.y, raw.linear_acceleration.z = ax, ay, az
        raw.angular_velocity.x, raw.angular_velocity.y, raw.angular_velocity.z = gx, gy, gz
        raw.linear_acceleration_covariance = _diag3(0.04)
        raw.angular_velocity_covariance = _diag3(0.0004)
        raw.orientation_covariance[0] = -1.0   # orientation not provided
        self.pub_raw.publish(raw)

        # complementary filter (roll/pitch from gravity, gyro integration)
        if dt > 0.0:
            alpha = float(self.get_parameter("complementary_alpha").value)
            acc_roll = math.atan2(ay, az) if (ay or az) else 0.0
            acc_pitch = math.atan2(-ax, math.sqrt(ay * ay + az * az) or 1e-9)
            self.roll = alpha * (self.roll + gx * dt) + (1 - alpha) * acc_roll
            self.pitch = alpha * (self.pitch + gy * dt) + (1 - alpha) * acc_pitch
            self.yaw = _wrap(self.yaw + gz * dt)

        data = Imu()
        data.header = raw.header
        data.linear_acceleration = raw.linear_acceleration
        data.angular_velocity = raw.angular_velocity
        data.linear_acceleration_covariance = raw.linear_acceleration_covariance
        data.angular_velocity_covariance = raw.angular_velocity_covariance
        qx, qy, qz, qw = _rpy_to_quat(self.roll, self.pitch, self.yaw)
        data.orientation.x, data.orientation.y = qx, qy
        data.orientation.z, data.orientation.w = qz, qw
        data.orientation_covariance = [0.02, 0.0, 0.0,
                                       0.0, 0.02, 0.0,
                                       0.0, 0.0, 0.5]  # yaw drifts: large cov
        self.pub_data.publish(data)

        tmsg = Temperature()
        tmsg.header = raw.header
        tmsg.temperature = float(temp_c)
        self.pub_temp.publish(tmsg)

        tilt = math.degrees(math.sqrt(self.roll ** 2 + self.pitch ** 2))
        self.pub_tilt.publish(Float32(data=float(tilt)))
        if tilt > float(self.get_parameter("tilt_warn_deg").value):
            self.get_logger().warning(f"Excessive tilt: {tilt:.1f} deg",
                                      throttle_duration_sec=2.0)

    def _health_tick(self) -> None:
        self.pub_ok.publish(Bool(data=self.dev is not None and self._fail_count < 20))


def _diag3(v: float):
    return [v, 0.0, 0.0, 0.0, v, 0.0, 0.0, 0.0, v]


def _wrap(a: float) -> float:
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


def _rpy_to_quat(r: float, p: float, y: float):
    cr, sr = math.cos(r / 2), math.sin(r / 2)
    cp, sp = math.cos(p / 2), math.sin(p / 2)
    cy, sy = math.cos(y / 2), math.sin(y / 2)
    return (sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy)


def main(args=None):
    rclpy.init(args=args)
    node = Mpu6050Node()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

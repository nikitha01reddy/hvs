"""Low-level MPU6050 register driver (I2C). No ROS imports.

Datasheet: InvenSense MPU-6000/6050 register map rev 4.2.
Wiring: VCC->3.3V, GND, SDA->Pi GPIO2, SCL->Pi GPIO3, AD0->GND (addr 0x68).
Enable I2C with raspi-config; the bus is /dev/i2c-1 on a Pi 4.
"""
from __future__ import annotations

import struct
import time

MPU6050_ADDR = 0x68
REG_PWR_MGMT_1 = 0x6B
REG_SMPLRT_DIV = 0x19
REG_CONFIG = 0x1A
REG_GYRO_CONFIG = 0x1B
REG_ACCEL_CONFIG = 0x1C
REG_ACCEL_XOUT_H = 0x3B
REG_WHO_AM_I = 0x75

GRAVITY = 9.80665

# full-scale selections used: ±4 g, ±500 deg/s
ACCEL_FS_SEL = 0x08          # AFS_SEL=1 -> ±4 g, 8192 LSB/g
GYRO_FS_SEL = 0x08           # FS_SEL=1  -> ±500 dps, 65.5 LSB/(deg/s)
ACCEL_LSB_PER_G = 8192.0
GYRO_LSB_PER_DPS = 65.5
DEG2RAD = 3.141592653589793 / 180.0


class Mpu6050:
    def __init__(self, bus_num: int = 1, address: int = MPU6050_ADDR) -> None:
        import smbus2  # python3-smbus / smbus2 (requirements.txt)
        self.bus = smbus2.SMBus(bus_num)
        self.address = address

    def initialize(self) -> None:
        who = self.bus.read_byte_data(self.address, REG_WHO_AM_I)
        if who not in (0x68, 0x69, 0x70, 0x71):  # 0x70/71: MPU6500/9250 clones
            raise IOError(f"Unexpected WHO_AM_I 0x{who:02X} at 0x{self.address:02X}")
        # wake up, clock = X gyro PLL (recommended)
        self.bus.write_byte_data(self.address, REG_PWR_MGMT_1, 0x01)
        time.sleep(0.1)
        # DLPF 20 Hz (CONFIG=4), sample rate = 1kHz/(1+9) = 100 Hz
        self.bus.write_byte_data(self.address, REG_CONFIG, 0x04)
        self.bus.write_byte_data(self.address, REG_SMPLRT_DIV, 9)
        self.bus.write_byte_data(self.address, REG_GYRO_CONFIG, GYRO_FS_SEL)
        self.bus.write_byte_data(self.address, REG_ACCEL_CONFIG, ACCEL_FS_SEL)
        time.sleep(0.05)

    def read_raw(self):
        """Returns (ax, ay, az, temp, gx, gy, gz) raw int16."""
        data = self.bus.read_i2c_block_data(self.address, REG_ACCEL_XOUT_H, 14)
        return struct.unpack(">7h", bytes(data))

    def read_si(self):
        """Returns (accel m/s^2 xyz, gyro rad/s xyz, temp degC)."""
        ax, ay, az, t, gx, gy, gz = self.read_raw()
        accel = tuple(v / ACCEL_LSB_PER_G * GRAVITY for v in (ax, ay, az))
        gyro = tuple(v / GYRO_LSB_PER_DPS * DEG2RAD for v in (gx, gy, gz))
        temp_c = t / 340.0 + 36.53
        return accel, gyro, temp_c

    def close(self) -> None:
        try:
            self.bus.close()
        except Exception:
            pass

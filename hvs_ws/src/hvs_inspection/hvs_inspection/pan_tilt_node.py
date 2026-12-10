"""hvs_inspection.pan_tilt_node — PCA9685 pan-tilt camera mechanism driver.

Drives the two MG996R/DS3218 metal-gear servos on the metal pan-tilt
bracket through the PCA9685 16-channel PWM driver (I2C 0x40, 50 Hz).

  subscribe: hvs/pan_tilt/command  (geometry_msgs/Vector3: x=pan°, y=tilt°)
  publish:   hvs/pan_tilt/state    (geometry_msgs/Vector3, commanded angles)

Angles are degrees relative to centre, clamped to configured limits, and
slew-limited so the camera head moves smoothly. Servos are parked at
centre on startup and PWM is released on shutdown.

Power note (docs/HARDWARE_SETUP.md): MG996R stall current ~2.5 A; power
the PCA9685 V+ rail from the 12V->5V converter, NOT from the Pi 5V pin.
"""
from __future__ import annotations

import time

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Vector3

PCA9685_ADDR = 0x40
REG_MODE1 = 0x00
REG_PRESCALE = 0xFE
REG_LED0_ON_L = 0x06


class Pca9685:
    """Minimal PCA9685 register driver (50 Hz servo PWM)."""

    def __init__(self, bus_num: int = 1, address: int = PCA9685_ADDR) -> None:
        import smbus2
        self.bus = smbus2.SMBus(bus_num)
        self.address = address

    def initialize(self, freq_hz: float = 50.0) -> None:
        prescale = int(round(25_000_000.0 / (4096.0 * freq_hz)) - 1)
        self.bus.write_byte_data(self.address, REG_MODE1, 0x10)  # sleep
        self.bus.write_byte_data(self.address, REG_PRESCALE, prescale)
        self.bus.write_byte_data(self.address, REG_MODE1, 0x00)  # wake
        time.sleep(0.005)
        self.bus.write_byte_data(self.address, REG_MODE1, 0xA0)  # restart+AI

    def set_pulse_us(self, channel: int, pulse_us: float) -> None:
        counts = int(pulse_us * 4096.0 / 20000.0)  # 20 ms frame at 50 Hz
        counts = max(0, min(4095, counts))
        base = REG_LED0_ON_L + 4 * channel
        self.bus.write_i2c_block_data(self.address, base,
                                      [0, 0, counts & 0xFF, counts >> 8])

    def release(self, channel: int) -> None:
        base = REG_LED0_ON_L + 4 * channel
        self.bus.write_i2c_block_data(self.address, base, [0, 0, 0, 0x10])

    def close(self) -> None:
        try:
            self.bus.close()
        except Exception:  # noqa: BLE001
            pass


class PanTiltNode(Node):
    def __init__(self) -> None:
        super().__init__("pan_tilt_node")
        self.declare_parameter("i2c_bus", 1)
        self.declare_parameter("i2c_address", PCA9685_ADDR)
        self.declare_parameter("pan_channel", 0)
        self.declare_parameter("tilt_channel", 1)
        self.declare_parameter("pan_limits_deg", [-90.0, 90.0])
        self.declare_parameter("tilt_limits_deg", [-30.0, 60.0])
        self.declare_parameter("centre_pulse_us", 1500.0)
        self.declare_parameter("us_per_deg", 10.0)       # ~(2000-1000)/100°
        self.declare_parameter("slew_deg_per_s", 90.0)
        self.declare_parameter("rate_hz", 50.0)

        self.target = [0.0, 0.0]
        self.current = [0.0, 0.0]
        self.dev = None
        self._connect()

        self.create_subscription(Vector3, "hvs/pan_tilt/command", self._on_cmd, 10)
        self.pub_state = self.create_publisher(Vector3, "hvs/pan_tilt/state", 10)
        self.create_timer(1.0 / float(self.get_parameter("rate_hz").value), self._tick)

    def _connect(self) -> None:
        try:
            self.dev = Pca9685(int(self.get_parameter("i2c_bus").value),
                               int(self.get_parameter("i2c_address").value))
            self.dev.initialize(50.0)
            self._apply()
            self.get_logger().info("PCA9685 initialised, servos centred")
        except Exception as e:  # noqa: BLE001
            self.dev = None
            self.get_logger().error(f"PCA9685 init failed: {e}")

    def _on_cmd(self, msg: Vector3) -> None:
        pan_lim = [float(v) for v in self.get_parameter("pan_limits_deg").value]
        tilt_lim = [float(v) for v in self.get_parameter("tilt_limits_deg").value]
        self.target[0] = max(pan_lim[0], min(pan_lim[1], float(msg.x)))
        self.target[1] = max(tilt_lim[0], min(tilt_lim[1], float(msg.y)))

    def _tick(self) -> None:
        if self.dev is None:
            return
        step = float(self.get_parameter("slew_deg_per_s").value) / \
            float(self.get_parameter("rate_hz").value)
        moved = False
        for i in range(2):
            d = self.target[i] - self.current[i]
            if abs(d) > 1e-3:
                self.current[i] += max(-step, min(step, d))
                moved = True
        if moved:
            self._apply()
        state = Vector3(x=self.current[0], y=self.current[1], z=0.0)
        self.pub_state.publish(state)

    def _apply(self) -> None:
        centre = float(self.get_parameter("centre_pulse_us").value)
        upd = float(self.get_parameter("us_per_deg").value)
        try:
            self.dev.set_pulse_us(int(self.get_parameter("pan_channel").value),
                                  centre + self.current[0] * upd)
            self.dev.set_pulse_us(int(self.get_parameter("tilt_channel").value),
                                  centre + self.current[1] * upd)
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f"PCA9685 write failed: {e}")
            self.dev = None

    def destroy_node(self):
        if self.dev is not None:
            try:
                self.dev.release(int(self.get_parameter("pan_channel").value))
                self.dev.release(int(self.get_parameter("tilt_channel").value))
                self.dev.close()
            except Exception:  # noqa: BLE001
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = PanTiltNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

"""hvs_thermal.mlx90640_node — MLX90640 thermal camera driver + hotspot monitor.

Reads the 24x32 far-infrared array over I2C (0x33) using the
adafruit-circuitpython-mlx90640 driver (requirements.txt) and publishes:

  thermal/frame   std_msgs/Float32MultiArray   raw temperatures, °C, 24x32
  thermal/image   sensor_msgs/Image (bgr8)     colorized, upscaled (for operator)
  thermal/stats   hvs_interfaces/ThermalStats  measured min/max/mean + derived
                                               hotspot classification
  hvs/thermal_ok  std_msgs/Bool

Measurement vs classification: t_min/t_max/t_mean are MEASURED values
(sensor accuracy ±1–2 °C typical, emissivity-dependent). hotspot_count and
`anomaly` are DERIVED classifications against configurable thresholds
(absolute_threshold_c, or delta_above_mean_c for ambient-relative
anomalies) and must be verified by a qualified engineer before any
maintenance decision — see docs/SAFETY.md.

Mounted behind the HDPE IR-transparent dome (BOM item 52): HDPE attenuates
LWIR; calibrate `emissivity_gain` against a blackbody/known source.
"""
from __future__ import annotations

import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy

from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Float32MultiArray, MultiArrayDimension

from hvs_interfaces.msg import ThermalStats

ROWS, COLS = 24, 32


def repair_dead_pixels(frame: np.ndarray,
                       t_min_valid: float = -40.0,
                       t_max_valid: float = 300.0) -> np.ndarray:
    """Replace out-of-range or non-finite pixels using valid neighbor averages.

    MLX90640 units can report ~-273.15 C (0 K) on permanent dead pixels. Clipping
    directly to -40 C would corrupt t_min, t_mean, and relative anomaly flags.
    """
    valid = np.isfinite(frame) & (frame >= t_min_valid) & (frame <= t_max_valid)
    if valid.all():
        return frame
    out = frame.copy()
    rows, cols = frame.shape
    fallback = float(np.median(frame[valid])) if valid.any() else 25.0
    for r, c in zip(*np.where(~valid)):
        r0, r1 = max(0, r - 1), min(rows, r + 2)
        c0, c1 = max(0, c - 1), min(cols, c + 2)
        nbr_vals = frame[r0:r1, c0:c1][valid[r0:r1, c0:c1]]
        out[r, c] = float(nbr_vals.mean()) if nbr_vals.size else fallback
    return np.clip(out, t_min_valid, t_max_valid)


class Mlx90640Node(Node):
    def __init__(self) -> None:
        super().__init__("mlx90640_node")
        self.declare_parameter("i2c_bus", 1)
        self.declare_parameter("refresh_hz", 4.0)       # 2/4/8 Hz supported
        self.declare_parameter("frame_id", "thermal_link")
        self.declare_parameter("absolute_threshold_c", 70.0)
        self.declare_parameter("delta_above_mean_c", 25.0)
        self.declare_parameter("emissivity_gain", 1.0)
        self.declare_parameter("image_scale", 10)       # 24x32 -> 240x320
        self.declare_parameter("palette_min_c", 10.0)
        self.declare_parameter("palette_max_c", 90.0)

        qos = QoSProfile(depth=2, reliability=QoSReliabilityPolicy.BEST_EFFORT)
        self.pub_frame = self.create_publisher(Float32MultiArray, "thermal/frame", qos)
        self.pub_image = self.create_publisher(Image, "thermal/image", qos)
        self.pub_stats = self.create_publisher(ThermalStats, "thermal/stats", 10)
        self.pub_ok = self.create_publisher(Bool, "hvs/thermal_ok", 5)

        self.latest_stats: ThermalStats | None = None
        self.latest_frame: np.ndarray | None = None
        self.dev = None
        self._buf = [0.0] * (ROWS * COLS)
        self._fail = 0
        self._connect()

        self.create_timer(1.0 / float(self.get_parameter("refresh_hz").value), self._tick)
        self.create_timer(1.0, lambda: self.pub_ok.publish(
            Bool(data=self.dev is not None and self._fail < 5)))

    def _connect(self) -> None:
        try:
            import adafruit_mlx90640
            import board
            import busio
            # Linux I2C ignores Python bus frequency and uses dtparam=i2c_arm_baudrate.
            i2c = busio.I2C(board.SCL, board.SDA)
            self.dev = adafruit_mlx90640.MLX90640(i2c)
            rate_map = {2.0: adafruit_mlx90640.RefreshRate.REFRESH_2_HZ,
                        4.0: adafruit_mlx90640.RefreshRate.REFRESH_4_HZ,
                        8.0: adafruit_mlx90640.RefreshRate.REFRESH_8_HZ}
            hz = float(self.get_parameter("refresh_hz").value)
            self.dev.refresh_rate = rate_map.get(hz, adafruit_mlx90640.RefreshRate.REFRESH_4_HZ)
            self.get_logger().info(f"MLX90640 initialised at {hz} Hz "
                                   f"(serial {[hex(v) for v in self.dev.serial_number]})")
        except Exception as e:  # noqa: BLE001
            self.dev = None
            self.get_logger().error(
                f"MLX90640 init failed: {e}. Check I2C wiring (addr 0x33), "
                "`pip install adafruit-circuitpython-mlx90640` and that "
                "dtparam=i2c_arm_baudrate=400000 is set (docs/HARDWARE_SETUP.md).")

    def _tick(self) -> None:
        if self.dev is None:
            self._fail += 1
            if self._fail % 40 == 1:
                self._connect()
            return
        try:
            self.dev.getFrame(self._buf)
        except Exception as e:  # noqa: BLE001 - transient page errors are normal
            self._fail += 1
            if self._fail in (3, 20):
                self.get_logger().warning(f"MLX90640 frame error: {e}")
            if self._fail > 40:
                self.dev = None
            return
        self._fail = 0

        gain = float(self.get_parameter("emissivity_gain").value)
        frame = np.asarray(self._buf, dtype=np.float32).reshape(ROWS, COLS) * gain
        frame = repair_dead_pixels(frame)
        self.latest_frame = frame
        stamp = self.get_clock().now().to_msg()
        frame_id = self.get_parameter("frame_id").value

        # raw frame
        arr = Float32MultiArray()
        arr.layout.dim = [MultiArrayDimension(label="rows", size=ROWS, stride=ROWS * COLS),
                          MultiArrayDimension(label="cols", size=COLS, stride=COLS)]
        arr.data = [float(v) for v in frame.flatten()]
        self.pub_frame.publish(arr)

        # stats + derived hotspot classification
        t_min = float(frame.min())
        t_max = float(frame.max())
        t_mean = float(frame.mean())
        abs_thr = float(self.get_parameter("absolute_threshold_c").value)
        delta_thr = float(self.get_parameter("delta_above_mean_c").value)
        effective_thr = min(abs_thr, t_mean + delta_thr)
        hot_mask = frame >= effective_thr
        max_idx = np.unravel_index(int(frame.argmax()), frame.shape)

        st = ThermalStats()
        st.header.stamp = stamp
        st.header.frame_id = frame_id
        st.t_min, st.t_max, st.t_mean = t_min, t_max, t_mean
        st.hotspot_count = int(hot_mask.sum())
        st.hotspot_threshold = float(effective_thr)
        st.anomaly = bool(t_max >= abs_thr or (t_max - t_mean) >= delta_thr)
        st.max_row, st.max_col = int(max_idx[0]), int(max_idx[1])
        self.latest_stats = st
        self.pub_stats.publish(st)
        if st.anomaly:
            self.get_logger().warning(
                f"Thermal anomaly flagged: max {t_max:.1f}°C at ({st.max_row},{st.max_col}), "
                f"mean {t_mean:.1f}°C (classification, verify per docs/SAFETY.md)",
                throttle_duration_sec=5.0)

        self._publish_colorized(frame, stamp, frame_id)

    def _publish_colorized(self, frame: np.ndarray, stamp, frame_id: str) -> None:
        lo = float(self.get_parameter("palette_min_c").value)
        hi = float(self.get_parameter("palette_max_c").value)
        norm = np.clip((frame - lo) / max(1e-3, hi - lo), 0.0, 1.0)
        scale = int(self.get_parameter("image_scale").value)
        try:
            import cv2
            img8 = (norm * 255).astype(np.uint8)
            img8 = cv2.resize(img8, (COLS * scale, ROWS * scale),
                              interpolation=cv2.INTER_CUBIC)
            bgr = cv2.applyColorMap(img8, cv2.COLORMAP_INFERNO)
        except ImportError:
            # OpenCV-free fallback: grayscale repeated into BGR, nearest upscale
            img8 = (norm * 255).astype(np.uint8)
            img8 = np.kron(img8, np.ones((scale, scale), dtype=np.uint8))
            bgr = np.stack([img8] * 3, axis=-1)
        msg = Image()
        msg.header.stamp = stamp
        msg.header.frame_id = frame_id
        msg.height, msg.width = bgr.shape[:2]
        msg.encoding = "bgr8"
        msg.step = msg.width * 3
        msg.data = np.ascontiguousarray(bgr).tobytes()
        self.pub_image.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = Mlx90640Node()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        # ROS 2 Jazzy shuts down the context on SIGINT automatically.
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

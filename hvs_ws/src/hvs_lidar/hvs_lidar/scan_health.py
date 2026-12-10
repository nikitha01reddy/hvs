"""hvs_lidar.scan_health — RPLidar A1M8 health monitoring.

Watches /scan and publishes hvs/lidar_ok (std_msgs/Bool) for the safety
manager. A scan stream is healthy when frames arrive at >= min_rate_hz
and at least min_valid_fraction of the returns are finite ranges.
"""
from __future__ import annotations

import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy

from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool


class ScanHealth(Node):
    def __init__(self) -> None:
        super().__init__("scan_health")
        self.declare_parameter("scan_topic", "scan")
        self.declare_parameter("min_rate_hz", 3.0)
        self.declare_parameter("min_valid_fraction", 0.15)

        self._last_rx = None
        self._valid_fraction = 0.0
        qos = QoSProfile(depth=5, reliability=QoSReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(LaserScan, self.get_parameter("scan_topic").value,
                                 self._on_scan, qos)
        self.pub_ok = self.create_publisher(Bool, "hvs/lidar_ok", 5)
        self.create_timer(0.5, self._tick)
        self._warned = False

    def _on_scan(self, msg: LaserScan) -> None:
        self._last_rx = time.monotonic()
        total = len(msg.ranges)
        if total == 0:
            self._valid_fraction = 0.0
            return
        valid = sum(1 for r in msg.ranges
                    if math.isfinite(r) and msg.range_min <= r <= msg.range_max)
        self._valid_fraction = valid / total

    def _tick(self) -> None:
        max_age = 1.0 / float(self.get_parameter("min_rate_hz").value)
        fresh = self._last_rx is not None and (time.monotonic() - self._last_rx) < max_age * 2.0
        ok = fresh and self._valid_fraction >= float(
            self.get_parameter("min_valid_fraction").value)
        self.pub_ok.publish(Bool(data=bool(ok)))
        if not ok and not self._warned:
            self.get_logger().warning(
                f"LiDAR unhealthy (fresh={fresh}, valid={self._valid_fraction:.0%})")
            self._warned = True
        elif ok:
            self._warned = False


def main(args=None):
    rclpy.init(args=args)
    node = ScanHealth()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

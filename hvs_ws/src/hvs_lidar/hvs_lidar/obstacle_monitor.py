"""hvs_lidar.obstacle_monitor — LiDAR + ultrasonic proximity zones.

Independent of Nav2's costmaps, this node gives the safety manager a
simple, fast proximity picture: minimum range per sector (front / left /
right / rear) combining the 360° LaserScan with the three waterproof
ultrasonic sensors (which see low obstacles like cables below the LiDAR
plane). Publishes hvs_interfaces/ObstacleReport with hard-stop and
slow-down zone flags.

Zone semantics (configurable):
  stop zone: obstacle inside stop_range in the direction of travel
  slow zone: obstacle inside slow_range in the direction of travel
hvs_safety turns these into GATE_STOP / GATE_SLOW while moving forward.
"""
from __future__ import annotations

import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy

from sensor_msgs.msg import LaserScan, Range
from hvs_interfaces.msg import ObstacleReport

INF = float("inf")


class ObstacleMonitor(Node):
    def __init__(self) -> None:
        super().__init__("obstacle_monitor")
        self.declare_parameter("stop_range_m", 0.35)
        self.declare_parameter("slow_range_m", 0.80)
        self.declare_parameter("front_half_angle_deg", 50.0)
        self.declare_parameter("rear_half_angle_deg", 50.0)
        self.declare_parameter("scan_forward_offset_rad", 0.0)  # lidar yaw vs base_link
        self.declare_parameter("use_ultrasonic", True)
        self.declare_parameter("rate_hz", 10.0)

        self._sector_min = {"front": INF, "left": INF, "right": INF, "rear": INF}
        self._us = [INF, INF, INF]      # left, centre, right
        self._us_time = [0.0, 0.0, 0.0]

        qos = QoSProfile(depth=5, reliability=QoSReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(LaserScan, "scan", self._on_scan, qos)
        for i in range(3):
            self.create_subscription(Range, f"hvs/ultrasonic/range_{i}",
                                     lambda m, idx=i: self._on_range(idx, m), qos)
        self.pub = self.create_publisher(ObstacleReport, "hvs/obstacle_report", 10)
        self.create_timer(1.0 / float(self.get_parameter("rate_hz").value), self._tick)

    def _on_range(self, idx: int, msg: Range) -> None:
        self._us[idx] = msg.range if math.isfinite(msg.range) else INF
        self._us_time[idx] = time.monotonic()

    def _on_scan(self, msg: LaserScan) -> None:
        front_half = math.radians(float(self.get_parameter("front_half_angle_deg").value))
        rear_half = math.radians(float(self.get_parameter("rear_half_angle_deg").value))
        offset = float(self.get_parameter("scan_forward_offset_rad").value)
        mins = {"front": INF, "left": INF, "right": INF, "rear": INF}
        angle = msg.angle_min
        for r in msg.ranges:
            a = _wrap(angle + offset)
            angle += msg.angle_increment
            if not (math.isfinite(r) and msg.range_min <= r <= msg.range_max):
                continue
            if abs(a) <= front_half:
                key = "front"
            elif abs(a) >= math.pi - rear_half:
                key = "rear"
            elif a > 0:
                key = "left"
            else:
                key = "right"
            if r < mins[key]:
                mins[key] = r
        self._sector_min = mins

    def _tick(self) -> None:
        mins = dict(self._sector_min)
        if self.get_parameter("use_ultrasonic").value:
            now = time.monotonic()
            # ultrasonic layout: 0 left-forward, 1 centre-forward, 2 right-forward
            for idx, key in ((0, "front"), (1, "front"), (2, "front")):
                if now - self._us_time[idx] < 0.5 and self._us[idx] < mins[key]:
                    mins[key] = self._us[idx]

        stop_r = float(self.get_parameter("stop_range_m").value)
        slow_r = float(self.get_parameter("slow_range_m").value)
        rep = ObstacleReport()
        rep.header.stamp = self.get_clock().now().to_msg()
        rep.header.frame_id = "base_link"
        rep.min_range_front = _pub(mins["front"])
        rep.min_range_left = _pub(mins["left"])
        rep.min_range_right = _pub(mins["right"])
        rep.min_range_rear = _pub(mins["rear"])
        rep.stop_zone_violated = mins["front"] < stop_r
        rep.slow_zone_violated = mins["front"] < slow_r
        self.pub.publish(rep)


def _pub(v: float) -> float:
    return float(v) if math.isfinite(v) else 0.0   # 0.0 = nothing seen


def _wrap(a: float) -> float:
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

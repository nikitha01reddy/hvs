"""hvs_vegetation.vegetation_detector — ROS 2 vegetation detection node.

Runs the classical ExG+HSV detector (hvs_vegetation.detector) on the RGB
camera stream at a Pi-friendly rate, projects detections to ground
coordinates in base_link, flags which fall inside the configured spray
zone, and publishes hvs_interfaces/VegetationTargetArray on
hvs/vegetation/targets (+ an annotated debug image).

Detections are classifications, not verified targets: hvs_vegetation.
spray_controller and hvs_safety apply the full interlock chain before any
pump activation.
"""
from __future__ import annotations

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy

from sensor_msgs.msg import CompressedImage, Image

from hvs_interfaces.msg import VegetationTarget, VegetationTargetArray
from hvs_vegetation.detector import (CameraGroundModel, Detection,
                                     DetectorConfig, detect, in_spray_zone)

try:
    import cv2
except ImportError:  # pragma: no cover
    cv2 = None


class VegetationDetector(Node):
    def __init__(self) -> None:
        super().__init__("vegetation_detector")
        self.declare_parameter("rate_hz", 2.0)
        self.declare_parameter("min_confidence", 0.35)
        self.declare_parameter("publish_debug_image", True)
        # detector
        self.declare_parameter("exg_threshold", 20)
        self.declare_parameter("min_area_px", 400.0)
        # camera ground model — CALIBRATE (docs/HARDWARE_SETUP.md §Vegetation)
        self.declare_parameter("fx", 500.0)
        self.declare_parameter("fy", 500.0)
        self.declare_parameter("cx", 320.0)
        self.declare_parameter("cy", 240.0)
        self.declare_parameter("camera_height_m", 0.35)
        self.declare_parameter("camera_pitch_rad", 0.45)
        self.declare_parameter("camera_forward_m", 0.20)
        self.declare_parameter("max_range_m", 3.0)
        # spray zone (base_link metres): footprint of the hooded nozzle
        self.declare_parameter("spray_zone_x_min", 0.30)
        self.declare_parameter("spray_zone_x_max", 0.70)
        self.declare_parameter("spray_zone_y_min", -0.20)
        self.declare_parameter("spray_zone_y_max", 0.20)

        qos = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT)
        self._frame = None
        self.create_subscription(CompressedImage, "camera/image_raw/compressed",
                                 self._on_jpeg, qos)
        self.pub_targets = self.create_publisher(VegetationTargetArray,
                                                 "hvs/vegetation/targets", 10)
        self.pub_debug = self.create_publisher(Image, "hvs/vegetation/debug_image", qos)
        self.create_timer(1.0 / float(self.get_parameter("rate_hz").value), self._tick)
        self._next_id = 0

    def _on_jpeg(self, msg: CompressedImage) -> None:
        self._frame = (msg.header, bytes(msg.data))

    def _ground_model(self) -> CameraGroundModel:
        p = self.get_parameter
        return CameraGroundModel(
            fx=float(p("fx").value), fy=float(p("fy").value),
            cx=float(p("cx").value), cy=float(p("cy").value),
            camera_height_m=float(p("camera_height_m").value),
            camera_pitch_rad=float(p("camera_pitch_rad").value),
            camera_forward_m=float(p("camera_forward_m").value),
            max_range_m=float(p("max_range_m").value))

    def _zone(self) -> dict:
        p = self.get_parameter
        return {"x_min": float(p("spray_zone_x_min").value),
                "x_max": float(p("spray_zone_x_max").value),
                "y_min": float(p("spray_zone_y_min").value),
                "y_max": float(p("spray_zone_y_max").value)}

    def _tick(self) -> None:
        if cv2 is None or self._frame is None:
            return
        header, jpeg = self._frame
        self._frame = None
        bgr = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)
        if bgr is None:
            return

        cfg = DetectorConfig(
            exg_threshold=int(self.get_parameter("exg_threshold").value),
            min_area_px=float(self.get_parameter("min_area_px").value))
        dets = detect(bgr, cfg, self._ground_model())
        min_conf = float(self.get_parameter("min_confidence").value)
        zone = self._zone()

        out = VegetationTargetArray()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = "base_link"
        for d in dets:
            if d.confidence < min_conf:
                continue
            t = VegetationTarget()
            t.header = out.header
            self._next_id = (self._next_id + 1) % 2 ** 31
            t.id = self._next_id
            t.pixel_x, t.pixel_y = float(d.cx), float(d.cy)
            t.area_px = float(d.area_px)
            t.confidence = float(d.confidence)
            if d.ground_x is not None:
                t.ground_point.header = out.header
                t.ground_point.point.x = float(d.ground_x)
                t.ground_point.point.y = float(d.ground_y)
                t.in_spray_zone = in_spray_zone(d.ground_x, d.ground_y, zone)
            else:
                t.in_spray_zone = False
            out.targets.append(t)
        self.pub_targets.publish(out)

        if self.get_parameter("publish_debug_image").value:
            self._publish_debug(bgr, dets, zone, out.header)

    def _publish_debug(self, bgr, dets, zone, header) -> None:
        for d in dets:
            color = (0, 200, 0)
            if d.ground_x is not None and in_spray_zone(d.ground_x, d.ground_y, zone):
                color = (0, 0, 230)
            cv2.circle(bgr, (int(d.cx), int(d.cy)), 10, color, 2)
            label = f"{d.confidence:.2f}"
            if d.ground_x is not None:
                label += f" ({d.ground_x:.2f},{d.ground_y:.2f})m"
            cv2.putText(bgr, label, (int(d.cx) + 12, int(d.cy)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1)
        msg = Image()
        msg.header.stamp = header.stamp
        msg.header.frame_id = "camera_link"
        msg.height, msg.width = bgr.shape[:2]
        msg.encoding = "bgr8"
        msg.step = msg.width * 3
        msg.data = np.ascontiguousarray(bgr).tobytes()
        self.pub_debug.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = VegetationDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

"""hvs_inspection.camera_node — USB HD wide-angle RGB camera driver.

OpenCV V4L2 capture publishing:
  camera/image_raw             sensor_msgs/Image (bgr8)
  camera/image_raw/compressed  sensor_msgs/CompressedImage (JPEG)
  camera/camera_info           sensor_msgs/CameraInfo (from optional YAML)
  hvs/camera_ok                std_msgs/Bool (for the safety manager)

Raspberry Pi 4 note: publishing raw 1080p images saturates CPU/DDS; the
default is 640x480 @ 10 Hz with JPEG for the operator link, while full
resolution stills are grabbed on demand by inspection_recorder through the
camera/capture_still service (std_srvs/Trigger writes the latest frame).
"""
from __future__ import annotations

import os
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy

import numpy as np
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_msgs.msg import Bool

try:
    import cv2
except ImportError:  # pragma: no cover
    cv2 = None

try:
    import yaml
except ImportError:  # pragma: no cover
    yaml = None


class CameraNode(Node):
    def __init__(self) -> None:
        super().__init__("camera_node")
        self.declare_parameter("device", "/dev/video0")
        self.declare_parameter("width", 640)
        self.declare_parameter("height", 480)
        self.declare_parameter("fps", 10.0)
        self.declare_parameter("frame_id", "camera_link")
        self.declare_parameter("jpeg_quality", 80)
        self.declare_parameter("publish_raw", True)
        self.declare_parameter("camera_info_file", "")

        qos = QoSProfile(depth=2, reliability=QoSReliabilityPolicy.BEST_EFFORT)
        self.pub_raw = self.create_publisher(Image, "camera/image_raw", qos)
        self.pub_jpeg = self.create_publisher(CompressedImage,
                                              "camera/image_raw/compressed", qos)
        self.pub_info = self.create_publisher(CameraInfo, "camera/camera_info", qos)
        self.pub_ok = self.create_publisher(Bool, "hvs/camera_ok", 5)

        self.cam_info = self._load_camera_info()
        self.cap = None
        self._latest = None          # (stamp, ndarray) guarded by lock
        self._lock = threading.Lock()
        self._fail = 0

        self._open()
        period = 1.0 / float(self.get_parameter("fps").value)
        self.create_timer(period, self._tick)
        self.create_timer(1.0, lambda: self.pub_ok.publish(
            Bool(data=self.cap is not None and self._fail < 10)))

    def latest_frame(self):
        with self._lock:
            return self._latest

    def _load_camera_info(self):
        path = self.get_parameter("camera_info_file").value
        info = CameraInfo()
        info.header.frame_id = self.get_parameter("frame_id").value
        info.width = int(self.get_parameter("width").value)
        info.height = int(self.get_parameter("height").value)
        if path and yaml and os.path.isfile(path):
            with open(path) as f:
                d = yaml.safe_load(f) or {}
            info.k = [float(v) for v in d.get("camera_matrix", {}).get("data", [0] * 9)]
            info.d = [float(v) for v in d.get("distortion_coefficients", {}).get("data", [])]
            info.distortion_model = d.get("distortion_model", "plumb_bob")
            self.get_logger().info(f"Loaded camera intrinsics from {path}")
        return info

    def _open(self) -> None:
        if cv2 is None:
            self.get_logger().fatal("OpenCV not installed (python3-opencv)")
            return
        dev = self.get_parameter("device").value
        cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
        if not cap.isOpened():
            self.get_logger().error(f"Cannot open camera {dev}")
            self.cap = None
            return
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, int(self.get_parameter("width").value))
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, int(self.get_parameter("height").value))
        cap.set(cv2.CAP_PROP_FPS, float(self.get_parameter("fps").value))
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self.cap = cap
        self.get_logger().info(f"Camera open: {dev} "
                               f"{cap.get(cv2.CAP_PROP_FRAME_WIDTH):.0f}x"
                               f"{cap.get(cv2.CAP_PROP_FRAME_HEIGHT):.0f}")

    def _tick(self) -> None:
        if self.cap is None:
            self._fail += 1
            if self._fail % 50 == 1:
                self._open()
            return
        ok, frame = self.cap.read()
        if not ok or frame is None:
            self._fail += 1
            if self._fail > 50:
                self.get_logger().error("Camera read failing; reopening")
                try:
                    self.cap.release()
                except Exception:  # noqa: BLE001
                    pass
                self.cap = None
                self._fail = 0
            return
        self._fail = 0
        stamp = self.get_clock().now().to_msg()
        with self._lock:
            self._latest = (stamp, frame)

        frame_id = self.get_parameter("frame_id").value
        if self.get_parameter("publish_raw").value:
            msg = Image()
            msg.header.stamp = stamp
            msg.header.frame_id = frame_id
            msg.height, msg.width = frame.shape[:2]
            msg.encoding = "bgr8"
            msg.step = msg.width * 3
            msg.data = frame.tobytes()
            self.pub_raw.publish(msg)

        q = int(self.get_parameter("jpeg_quality").value)
        ok, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, q])
        if ok:
            cmsg = CompressedImage()
            cmsg.header.stamp = stamp
            cmsg.header.frame_id = frame_id
            cmsg.format = "jpeg"
            cmsg.data = np.asarray(buf).tobytes()
            self.pub_jpeg.publish(cmsg)

        self.cam_info.header.stamp = stamp
        self.pub_info.publish(self.cam_info)

    def destroy_node(self):
        if self.cap is not None:
            try:
                self.cap.release()
            except Exception:  # noqa: BLE001
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CameraNode()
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

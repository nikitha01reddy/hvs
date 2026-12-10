"""hvs_inspection.inspection_recorder — timestamped, location-tagged records.

Service hvs/capture_inspection (hvs_interfaces/CaptureInspection) captures:
  * latest RGB JPEG from the camera
  * latest 24x32 thermal frame (.npy) + thermal stats
  * robot pose (map frame via TF; odom fallback) for location tagging

into inspection_data/<session>/, appending an entry to records.jsonl.
Record naming: <UTC timestamp>_<label>, e.g. 20261103T051500Z_transformer_bay_1.

The mission manager calls this at every inspection waypoint; the operator
can also call it manually:
  ros2 service call /hvs/capture_inspection hvs_interfaces/srv/CaptureInspection "{label: manual_check}"
Retrieval: files are plain JPEG/NPY/JSONL under inspection_data/ (rsync or
scp them off the Pi); reports/ summaries are built by hvs_mission.
"""
from __future__ import annotations

import json
import os
import re
import time
from datetime import datetime, timezone

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy

import tf2_ros
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Float32MultiArray

from hvs_interfaces.msg import ThermalStats
from hvs_interfaces.srv import CaptureInspection

ROWS, COLS = 24, 32


class InspectionRecorder(Node):
    def __init__(self) -> None:
        super().__init__("inspection_recorder")
        self.declare_parameter("data_dir", os.path.expanduser("~/HVS-Bot/inspection_data"))
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("max_age_s", 3.0)

        qos = QoSProfile(depth=2, reliability=QoSReliabilityPolicy.BEST_EFFORT)
        self._jpeg = None        # (monotonic, bytes)
        self._thermal = None     # (monotonic, np.ndarray)
        self._stats = None       # (monotonic, ThermalStats)
        self.create_subscription(CompressedImage, "camera/image_raw/compressed",
                                 self._on_jpeg, qos)
        self.create_subscription(Float32MultiArray, "thermal/frame",
                                 self._on_thermal, qos)
        self.create_subscription(ThermalStats, "thermal/stats", self._on_stats, 10)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.session = datetime.now(timezone.utc).strftime("session_%Y%m%dT%H%M%SZ")
        self.session_dir = os.path.join(self.get_parameter("data_dir").value, self.session)
        os.makedirs(self.session_dir, exist_ok=True)
        self.index_path = os.path.join(self.session_dir, "records.jsonl")
        self.get_logger().info(f"Inspection session dir: {self.session_dir}")

        self.create_service(CaptureInspection, "hvs/capture_inspection", self._on_capture)

    # ----------------------------- inputs -------------------------------
    def _on_jpeg(self, msg: CompressedImage) -> None:
        self._jpeg = (time.monotonic(), bytes(msg.data))

    def _on_thermal(self, msg: Float32MultiArray) -> None:
        if len(msg.data) == ROWS * COLS:
            self._thermal = (time.monotonic(),
                             np.asarray(msg.data, dtype=np.float32).reshape(ROWS, COLS))

    def _on_stats(self, msg: ThermalStats) -> None:
        self._stats = (time.monotonic(), msg)

    def _pose(self):
        base = self.get_parameter("base_frame").value
        for frame in (self.get_parameter("map_frame").value,
                      self.get_parameter("odom_frame").value):
            try:
                tf = self.tf_buffer.lookup_transform(
                    frame, base, rclpy.time.Time(),
                    timeout=rclpy.duration.Duration(seconds=0.5))
                q = tf.transform.rotation
                import math
                yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                                 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
                return {"frame": frame,
                        "x": round(tf.transform.translation.x, 3),
                        "y": round(tf.transform.translation.y, 3),
                        "yaw": round(yaw, 3)}
            except Exception:  # noqa: BLE001 - try next frame
                continue
        return {"frame": "none", "x": None, "y": None, "yaw": None}

    # ----------------------------- capture ------------------------------
    def _on_capture(self, req: CaptureInspection.Request,
                    res: CaptureInspection.Response):
        now = time.monotonic()
        max_age = float(self.get_parameter("max_age_s").value)
        label = re.sub(r"[^A-Za-z0-9_-]+", "_", req.label or "inspection")[:60]
        record_id = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ") + "_" + label

        image_path = thermal_path = ""
        parts = []

        if self._jpeg and now - self._jpeg[0] < max_age:
            image_path = os.path.join(self.session_dir, record_id + "_rgb.jpg")
            with open(image_path, "wb") as f:
                f.write(self._jpeg[1])
            parts.append("rgb")
        if self._thermal is not None and now - self._thermal[0] < max_age:
            thermal_path = os.path.join(self.session_dir, record_id + "_thermal.npy")
            np.save(thermal_path, self._thermal[1])
            parts.append("thermal")

        if not parts:
            res.success = False
            res.message = "no fresh camera or thermal data available"
            return res

        stats = None
        if self._stats and now - self._stats[0] < max_age:
            s = self._stats[1]
            stats = {"t_min": round(s.t_min, 2), "t_max": round(s.t_max, 2),
                     "t_mean": round(s.t_mean, 2),
                     "hotspot_count": int(s.hotspot_count),
                     "hotspot_threshold": round(s.hotspot_threshold, 2),
                     "anomaly": bool(s.anomaly),
                     "max_pixel": [int(s.max_row), int(s.max_col)]}

        entry = {
            "record_id": record_id,
            "label": req.label,
            "utc": datetime.now(timezone.utc).isoformat(timespec="seconds"),
            "pose": self._pose(),
            "image": os.path.basename(image_path) if image_path else None,
            "thermal": os.path.basename(thermal_path) if thermal_path else None,
            "thermal_stats": stats,
        }
        with open(self.index_path, "a") as f:
            f.write(json.dumps(entry) + "\n")

        res.success = True
        res.record_id = record_id
        res.image_path = image_path
        res.thermal_path = thermal_path
        res.message = f"captured {'+'.join(parts)} at {entry['pose']}"
        self.get_logger().info(f"Inspection record {record_id}: {res.message}")
        return res


def main(args=None):
    rclpy.init(args=args)
    node = InspectionRecorder()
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

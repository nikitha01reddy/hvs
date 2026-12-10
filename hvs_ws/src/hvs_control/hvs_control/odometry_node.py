"""hvs_control.odometry_node — wheel odometry from encoder telemetry.

Consumes hvs/wheel_telemetry (hvs_interfaces/WheelTelemetry) and publishes
nav_msgs/Odometry on odom/wheel. Left side = mean(FL, RL), right side =
mean(FR, RR). Covariances are configured for robot_localization: wheel
odometry is trusted for x and yaw-rate, not for y (skid platform).

TF: by default this node does NOT publish odom->base_link because the EKF
(hvs_sensor_fusion) owns that transform. Set publish_tf:=true only when
running without the EKF.
"""
from __future__ import annotations

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy

from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster

from hvs_interfaces.msg import WheelTelemetry
from hvs_control.kinematics import (DriveGeometry, wheel_deltas_to_odom,
                                    integrate_pose)


class OdometryNode(Node):
    def __init__(self) -> None:
        super().__init__("odometry_node")
        self.declare_parameter("wheel_radius_m", 0.050)
        self.declare_parameter("track_width_m", 0.42)
        self.declare_parameter("ticks_per_rev", 356.3)
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("publish_tf", False)

        self.geom = DriveGeometry(
            wheel_radius_m=self.get_parameter("wheel_radius_m").value,
            track_width_m=self.get_parameter("track_width_m").value,
            ticks_per_rev=self.get_parameter("ticks_per_rev").value,
        )
        self.x = self.y = self.theta = 0.0
        self.v = self.w = 0.0
        self._last = None          # (stamp_s, left_ticks, right_ticks)

        qos = QoSProfile(depth=10, reliability=QoSReliabilityPolicy.BEST_EFFORT)
        self.sub = self.create_subscription(WheelTelemetry, "hvs/wheel_telemetry",
                                            self._on_telemetry, qos)
        self.pub = self.create_publisher(Odometry, "odom/wheel", 20)
        self.tf_broadcaster = TransformBroadcaster(self)

    def _on_telemetry(self, msg: WheelTelemetry) -> None:
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        left = (msg.encoder_ticks[0] + msg.encoder_ticks[2]) / 2.0
        right = (msg.encoder_ticks[1] + msg.encoder_ticks[3]) / 2.0
        if self._last is None:
            self._last = (stamp, left, right)
            return
        t0, l0, r0 = self._last
        dt = stamp - t0
        if dt <= 0.0:
            return
        self._last = (stamp, left, right)

        d_dist, d_theta = wheel_deltas_to_odom(self.geom, left - l0, right - r0)
        self.x, self.y, self.theta = integrate_pose(self.x, self.y, self.theta,
                                                    d_dist, d_theta)
        self.v = d_dist / dt
        self.w = d_theta / dt

        odom = Odometry()
        odom.header.stamp = msg.header.stamp
        odom.header.frame_id = self.get_parameter("odom_frame").value
        odom.child_frame_id = self.get_parameter("base_frame").value
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = math.sin(self.theta / 2.0)
        odom.pose.pose.orientation.w = math.cos(self.theta / 2.0)
        odom.twist.twist.linear.x = self.v
        odom.twist.twist.angular.z = self.w
        # covariances tuned for EKF fusion (see hvs_sensor_fusion/config/ekf.yaml)
        odom.pose.covariance = _diag6(0.02, 0.02, 1e6, 1e6, 1e6, 0.05)
        odom.twist.covariance = _diag6(0.02, 1e6, 1e6, 1e6, 1e6, 0.05)
        self.pub.publish(odom)

        if self.get_parameter("publish_tf").value:
            tf = TransformStamped()
            tf.header = odom.header
            tf.child_frame_id = odom.child_frame_id
            tf.transform.translation.x = self.x
            tf.transform.translation.y = self.y
            tf.transform.rotation = odom.pose.pose.orientation
            self.tf_broadcaster.sendTransform(tf)


def _diag6(*vals):
    cov = [0.0] * 36
    for i, v in enumerate(vals):
        cov[i * 7] = float(v)
    return cov


def main(args=None):
    rclpy.init(args=args)
    node = OdometryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

"""hvs_navigation.waypoint_mission — waypoint sequencing + return-to-home.

Drives Nav2's NavigateToPose action through a configurable list of map-frame
waypoints (config/waypoints.yaml), records the home pose (current map pose at
start), and exposes:

  services:
    hvs/waypoints/start        (hvs_interfaces/StartMission)
    hvs/waypoints/stop         (std_srvs/Trigger)   cancel current goal
    hvs/waypoints/return_home  (std_srvs/Trigger)
    hvs/waypoints/advance      (std_srvs/Trigger)   proceed past a reached wp
  topics out:
    hvs/waypoints/current      (std_msgs/UInt32)
    hvs/waypoints/total        (std_msgs/UInt32)
    hvs/waypoints/event        (std_msgs/String)
        events: started | reached:<i>:<name> | failed:<i> | complete |
                returning_home | home_reached | stopped | error:<msg>

After `reached`, the node either dwells pause_at_waypoint_s (default) or,
with wait_for_advance=true (full-mission launch), holds position until the
mission manager finishes inspection/vegetation work and calls `advance`.

The mission manager (hvs_mission) orchestrates this node; waypoints here are
positions only — inspection captures at waypoints are triggered by the
mission manager on `reached:` events.
"""
from __future__ import annotations

import math
import os

import rclpy
import yaml
from rclpy.action import ActionClient
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import String, UInt32
from std_srvs.srv import Trigger

import tf2_ros

from hvs_interfaces.srv import StartMission


class WaypointMission(Node):
    def __init__(self) -> None:
        super().__init__("waypoint_mission")
        self.declare_parameter("waypoint_file", "")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("goal_timeout_s", 240.0)
        self.declare_parameter("wait_for_advance", False)
        self.declare_parameter("pause_at_waypoint_s", 2.0)

        self.nav_client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.pub_current = self.create_publisher(UInt32, "hvs/waypoints/current", 10)
        self.pub_total = self.create_publisher(UInt32, "hvs/waypoints/total", 10)
        self.pub_event = self.create_publisher(String, "hvs/waypoints/event", 10)

        self.create_service(StartMission, "hvs/waypoints/start", self._on_start)
        self.create_service(Trigger, "hvs/waypoints/stop", self._on_stop)
        self.create_service(Trigger, "hvs/waypoints/return_home", self._on_return_home)
        self.create_service(Trigger, "hvs/waypoints/advance", self._on_advance)
        self._awaiting_advance = False
        self._pause_timer = None

        self.waypoints: list = []
        self.index = -1
        self.active = False
        self.returning = False
        self.home_pose: PoseStamped | None = None
        self._goal_handle = None
        self._timeout_timer = None

    # ----------------------------- helpers -----------------------------
    def _event(self, text: str) -> None:
        self.get_logger().info(f"waypoint event: {text}")
        self.pub_event.publish(String(data=text))

    def _load_waypoints(self, path: str) -> bool:
        if not path:
            path = self.get_parameter("waypoint_file").value
        if not path or not os.path.isfile(path):
            self._event(f"error:waypoint file not found: {path}")
            return False
        with open(path) as f:
            data = yaml.safe_load(f) or {}
        wps = data.get("waypoints", [])
        if not wps:
            self._event("error:no waypoints in file")
            return False
        self.waypoints = []
        for wp in wps:
            self.waypoints.append({
                "name": str(wp.get("name", f"wp{len(self.waypoints)}")),
                "x": float(wp["x"]), "y": float(wp["y"]),
                "yaw": float(wp.get("yaw", 0.0)),
            })
        self.pub_total.publish(UInt32(data=len(self.waypoints)))
        return True

    def _current_pose(self) -> PoseStamped | None:
        try:
            tf = self.tf_buffer.lookup_transform(
                self.get_parameter("map_frame").value,
                self.get_parameter("base_frame").value,
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=1.0))
        except Exception as e:  # noqa: BLE001 - any TF failure
            self._event(f"error:tf lookup failed: {e}")
            return None
        p = PoseStamped()
        p.header.frame_id = self.get_parameter("map_frame").value
        p.header.stamp = self.get_clock().now().to_msg()
        p.pose.position.x = tf.transform.translation.x
        p.pose.position.y = tf.transform.translation.y
        p.pose.orientation = tf.transform.rotation
        return p

    def _pose_from_wp(self, wp: dict) -> PoseStamped:
        p = PoseStamped()
        p.header.frame_id = self.get_parameter("map_frame").value
        p.header.stamp = self.get_clock().now().to_msg()
        p.pose.position.x = wp["x"]
        p.pose.position.y = wp["y"]
        p.pose.orientation.z = math.sin(wp["yaw"] / 2.0)
        p.pose.orientation.w = math.cos(wp["yaw"] / 2.0)
        return p

    # ----------------------------- services ----------------------------
    def _on_start(self, req: StartMission.Request, res: StartMission.Response):
        if self.active:
            res.accepted, res.message = False, "mission already active"
            return res
        if not self._load_waypoints(req.waypoint_file):
            res.accepted, res.message = False, "failed to load waypoints"
            return res
        if not self.nav_client.wait_for_server(timeout_sec=3.0):
            res.accepted, res.message = False, "Nav2 navigate_to_pose server unavailable"
            return res
        self.home_pose = self._current_pose()
        if self.home_pose is None:
            res.accepted, res.message = False, "cannot resolve current pose (TF)"
            return res
        self.index = 0
        self.active = True
        self.returning = False
        self._event("started")
        self._send_goal(self._pose_from_wp(self.waypoints[0]))
        res.accepted = True
        res.message = f"mission started with {len(self.waypoints)} waypoints"
        return res

    def _on_stop(self, req, res):
        self._cancel()
        self.active = False
        self.returning = False
        self._event("stopped")
        res.success, res.message = True, "mission stopped"
        return res

    def _on_return_home(self, req, res):
        if self.home_pose is None:
            self.home_pose = self._current_pose()
            if self.home_pose is None:
                res.success, res.message = False, "no home pose and TF unavailable"
                return res
        self._cancel()
        self.active = True
        self.returning = True
        self._event("returning_home")
        self._send_goal(self.home_pose)
        res.success, res.message = True, "returning to home pose"
        return res

    # --------------------------- Nav2 action ---------------------------
    def _send_goal(self, pose: PoseStamped) -> None:
        self.pub_current.publish(UInt32(data=max(0, self.index)))
        goal = NavigateToPose.Goal()
        goal.pose = pose
        future = self.nav_client.send_goal_async(goal)
        future.add_done_callback(self._on_goal_response)
        self._arm_timeout()

    def _arm_timeout(self) -> None:
        self._disarm_timeout()
        t = float(self.get_parameter("goal_timeout_s").value)
        self._timeout_timer = self.create_timer(t, self._on_goal_timeout)

    def _disarm_timeout(self) -> None:
        if self._timeout_timer is not None:
            self._timeout_timer.cancel()
            self._timeout_timer = None

    def _on_goal_timeout(self) -> None:
        self._disarm_timeout()
        if self.active:
            self._event(f"failed:{self.index} (timeout)")
            self._cancel()
            self._advance(success=False)

    def _on_goal_response(self, future) -> None:
        handle = future.result()
        if not handle.accepted:
            self._event(f"failed:{self.index} (goal rejected)")
            self._advance(success=False)
            return
        self._goal_handle = handle
        handle.get_result_async().add_done_callback(self._on_result)

    def _on_result(self, future) -> None:
        self._disarm_timeout()
        if not self.active:
            return
        status = future.result().status
        succeeded = status == 4  # GoalStatus.STATUS_SUCCEEDED
        if self.returning:
            self.active = False
            self.returning = False
            self._event("home_reached" if succeeded else "error:return home failed")
            return
        if succeeded:
            name = self.waypoints[self.index]["name"] if 0 <= self.index < len(self.waypoints) else ""
            self._event(f"reached:{self.index}:{name}")
            if self.get_parameter("wait_for_advance").value:
                self._awaiting_advance = True   # mission manager will advance
                return
            pause = float(self.get_parameter("pause_at_waypoint_s").value)
            if pause > 0.0:
                self._pause_timer = self.create_timer(pause, self._pause_done)
                return
        else:
            self._event(f"failed:{self.index} (status {status})")
        self._advance(success=succeeded)

    def _pause_done(self) -> None:
        if self._pause_timer is not None:
            self._pause_timer.cancel()
            self._pause_timer = None
        self._advance(success=True)

    def _on_advance(self, req, res):
        if not self.active or not self._awaiting_advance:
            res.success, res.message = False, "not waiting at a waypoint"
            return res
        self._awaiting_advance = False
        self._advance(success=True)
        res.success, res.message = True, "advancing"
        return res

    def _advance(self, success: bool) -> None:
        if not self.active or self.returning:
            return
        self.index += 1
        if self.index >= len(self.waypoints):
            self.active = False
            self._event("complete")
            return
        self._send_goal(self._pose_from_wp(self.waypoints[self.index]))

    def _cancel(self) -> None:
        self._disarm_timeout()
        self._awaiting_advance = False
        if self._pause_timer is not None:
            self._pause_timer.cancel()
            self._pause_timer = None
        if self._goal_handle is not None:
            try:
                self._goal_handle.cancel_goal_async()
            except Exception:  # noqa: BLE001
                pass
            self._goal_handle = None


def main(args=None):
    rclpy.init(args=args)
    node = WaypointMission()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

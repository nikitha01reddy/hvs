"""hvs_vegetation.spray_controller — interlocked spot-spray sequencing.

Watches hvs/vegetation/targets while the mission is in VEGETATION mode and,
for each persistent in-zone target, requests a spray through the SAFETY
MANAGER (hvs/request_spray) — never directly through the pump. The safety
manager re-verifies every interlock (robot stationary, correct mode,
E-stop clear, no faults, target inside spray zone) and the firmware applies
its own final checks and hard duration limit, so a spray fires only when
ALL layers agree (docs/SAFETY.md §Spray interlocks).

Behaviour:
- a target must be seen in the spray zone for `confirm_frames` consecutive
  detection cycles before a request is made (no single-frame activations:
  an unverified camera classification alone never triggers the pump);
- `operator_authorization` (parameter, default false) must be set true by
  the operator (LoRa VEG_AUTH command or ros2 param) for any spraying;
- cooldown between sprays; per-mission spray budget to bound chemical use.
"""
from __future__ import annotations

import time

import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry
from std_msgs.msg import String

from hvs_interfaces.msg import MissionStatus, VegetationTargetArray
from hvs_interfaces.srv import RequestSpray


class SprayController(Node):
    def __init__(self) -> None:
        super().__init__("spray_controller")
        self.declare_parameter("operator_authorization", False)
        self.declare_parameter("min_confidence", 0.5)
        self.declare_parameter("confirm_frames", 3)
        self.declare_parameter("spray_duration_ms", 1500)
        self.declare_parameter("cooldown_s", 5.0)
        self.declare_parameter("max_sprays_per_mission", 20)
        self.declare_parameter("stationary_speed_mps", 0.02)

        self._mode = MissionStatus.STATE_STANDBY
        self._speed = 1.0
        self._confirm: dict = {}       # quantised position -> count
        self._last_spray = 0.0
        self._spray_count = 0
        self._pending = False

        self.create_subscription(VegetationTargetArray, "hvs/vegetation/targets",
                                 self._on_targets, 10)
        self.create_subscription(MissionStatus, "hvs/mission_status", self._on_mission, 10)
        self.create_subscription(Odometry, "odometry/filtered", self._on_odom, 10)
        self.pub_event = self.create_publisher(String, "hvs/vegetation/event", 10)
        self.cli_spray = self.create_client(RequestSpray, "hvs/request_spray")

    def _on_mission(self, msg: MissionStatus) -> None:
        if msg.state != self._mode:
            self._confirm.clear()
            if msg.state == MissionStatus.STATE_VEGETATION:
                self._spray_count = 0
        self._mode = msg.state

    def _on_odom(self, msg: Odometry) -> None:
        self._speed = abs(msg.twist.twist.linear.x) + abs(msg.twist.twist.angular.z)

    def _event(self, text: str) -> None:
        self.get_logger().info(f"spray event: {text}")
        self.pub_event.publish(String(data=text))

    def _on_targets(self, msg: VegetationTargetArray) -> None:
        if self._mode != MissionStatus.STATE_VEGETATION:
            return
        if not bool(self.get_parameter("operator_authorization").value):
            return  # spraying disabled until the operator authorizes it
        if self._pending:
            return
        now = time.monotonic()
        if now - self._last_spray < float(self.get_parameter("cooldown_s").value):
            return
        if self._spray_count >= int(self.get_parameter("max_sprays_per_mission").value):
            self._event("budget_exhausted")
            return
        if self._speed > float(self.get_parameter("stationary_speed_mps").value):
            self._confirm.clear()   # moved: confirmation restarts
            return

        min_conf = float(self.get_parameter("min_confidence").value)
        need = int(self.get_parameter("confirm_frames").value)
        seen = set()
        for t in msg.targets:
            if not t.in_spray_zone or t.confidence < min_conf:
                continue
            key = (round(t.ground_point.point.x, 1), round(t.ground_point.point.y, 1))
            seen.add(key)
            self._confirm[key] = self._confirm.get(key, 0) + 1
            if self._confirm[key] >= need:
                self._request_spray(t)
                self._confirm.clear()
                return
        # drop confirmation counts for targets no longer seen
        for key in list(self._confirm):
            if key not in seen:
                del self._confirm[key]

    def _request_spray(self, target) -> None:
        if not self.cli_spray.service_is_ready():
            self._event("error:safety manager spray service unavailable")
            return
        req = RequestSpray.Request()
        req.target_id = int(target.id)
        req.target_x = float(target.ground_point.point.x)
        req.target_y = float(target.ground_point.point.y)
        req.duration_ms = int(self.get_parameter("spray_duration_ms").value)
        self._pending = True
        self._event(f"requesting:target {target.id} at "
                    f"({req.target_x:.2f},{req.target_y:.2f})m conf {target.confidence:.2f}")
        self.cli_spray.call_async(req).add_done_callback(self._on_spray_done)

    def _on_spray_done(self, future) -> None:
        self._pending = False
        try:
            res = future.result()
        except Exception as e:  # noqa: BLE001
            self._event(f"error:spray request failed: {e}")
            return
        if res.granted:
            self._spray_count += 1
            self._last_spray = time.monotonic()
            self._event(f"sprayed ({self._spray_count} this mission)")
        else:
            self._event(f"denied:{res.message}")


def main(args=None):
    rclpy.init(args=args)
    node = SprayController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

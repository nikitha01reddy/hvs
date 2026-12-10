"""hvs_control.cmd_mux — velocity source multiplexer + safety gate.

Selects between manual (cmd_vel_manual, LoRa/teleop) and autonomous
(cmd_vel_nav, Nav2) velocity commands based on the mission state, applies
the safety gate from hvs_safety (OK / SLOW / STOP / ESTOP), clamps to
velocity limits and republishes at a fixed rate on cmd_vel_out, which is
what hvs_motor_driver.base_bridge streams to the firmware.

Manual/autonomous mode switching therefore happens here, commanded by
hvs_mission.mission_manager via hvs/mission_status.
"""
from __future__ import annotations

import time

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from hvs_interfaces.msg import MissionStatus, SafetyStatus

NAV_STATES = (MissionStatus.STATE_AUTONOMOUS, MissionStatus.STATE_INSPECTING,
              MissionStatus.STATE_VEGETATION, MissionStatus.STATE_RETURN_HOME)


class CmdMux(Node):
    def __init__(self) -> None:
        super().__init__("cmd_mux")
        self.declare_parameter("rate_hz", 20.0)
        self.declare_parameter("max_linear_mps", 0.6)
        self.declare_parameter("max_angular_radps", 1.2)
        self.declare_parameter("slow_scale", 0.3)
        self.declare_parameter("source_timeout_s", 0.6)
        self.declare_parameter("safety_timeout_s", 1.0)

        self._manual = (None, Twist())   # (monotonic time, msg)
        self._nav = (None, Twist())
        self._mode = MissionStatus.STATE_STANDBY
        self._gate = SafetyStatus.GATE_STOP   # fail safe until safety reports
        self._safety_time = None

        self.create_subscription(Twist, "cmd_vel_manual", self._on_manual, 10)
        self.create_subscription(Twist, "cmd_vel_nav", self._on_nav, 10)
        self.create_subscription(MissionStatus, "hvs/mission_status", self._on_mission, 10)
        self.create_subscription(SafetyStatus, "hvs/safety_status", self._on_safety, 10)
        self.pub = self.create_publisher(Twist, "cmd_vel_out", 10)
        self.create_timer(1.0 / float(self.get_parameter("rate_hz").value), self._tick)

    def _on_manual(self, msg: Twist) -> None:
        self._manual = (time.monotonic(), msg)

    def _on_nav(self, msg: Twist) -> None:
        self._nav = (time.monotonic(), msg)

    def _on_mission(self, msg: MissionStatus) -> None:
        self._mode = msg.state

    def _on_safety(self, msg: SafetyStatus) -> None:
        self._gate = msg.gate_level
        self._safety_time = time.monotonic()

    def _select(self) -> Twist:
        now = time.monotonic()
        timeout = float(self.get_parameter("source_timeout_s").value)
        if self._mode == MissionStatus.STATE_MANUAL:
            t, msg = self._manual
        elif self._mode in NAV_STATES:
            t, msg = self._nav
        else:
            return Twist()
        if t is None or now - t > timeout:
            return Twist()   # stale source -> zero velocity
        return msg

    def _tick(self) -> None:
        out = Twist()
        now = time.monotonic()
        safety_fresh = (self._safety_time is not None and
                        now - self._safety_time <
                        float(self.get_parameter("safety_timeout_s").value))
        gate = self._gate if safety_fresh else SafetyStatus.GATE_STOP

        if gate in (SafetyStatus.GATE_STOP, SafetyStatus.GATE_ESTOP):
            self.pub.publish(out)   # explicit zero-velocity command
            return

        sel = self._select()
        scale = float(self.get_parameter("slow_scale").value) \
            if gate == SafetyStatus.GATE_SLOW else 1.0
        max_v = float(self.get_parameter("max_linear_mps").value)
        max_w = float(self.get_parameter("max_angular_radps").value)
        out.linear.x = _clamp(sel.linear.x * scale, max_v)
        out.angular.z = _clamp(sel.angular.z * scale, max_w)
        self.pub.publish(out)


def _clamp(v: float, limit: float) -> float:
    return max(-limit, min(limit, float(v)))


def main(args=None):
    rclpy.init(args=args)
    node = CmdMux()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

"""hvs_mission.mission_manager — operating-state machine and orchestration.

States (hvs_interfaces/MissionStatus, matching the repo's
Control_Systems/State_Machines design: IDLE/NAVIGATING/INSPECTING/RETURN
extended with vegetation and fault handling):

  BOOT ──(base telemetry healthy)──> STANDBY <──> MANUAL
  STANDBY/MANUAL ──start_mission──> AUTONOMOUS
  AUTONOMOUS ──waypoint reached──> INSPECTING (capture RGB+thermal)
  INSPECTING ──(vegetation enabled)──> VEGETATION (dwell, spray interlocked)
  INSPECTING/VEGETATION ──advance──> AUTONOMOUS
  AUTONOMOUS ──all waypoints done──> RETURN_HOME ──home──> COMPLETE ──> STANDBY
  any ──safety gate ESTOP──> FAULT ──(operator reset + set_mode)──> STANDBY

Entry/exit actions, per-state timeouts and emergency transitions follow
the state-machine TASKS design. Orchestrates hvs_navigation.waypoint_mission
(started with wait_for_advance:=true), hvs_inspection.inspection_recorder
and, indirectly, hvs_vegetation; publishes hvs/mission_status (consumed by
cmd_mux for manual/autonomous source switching) and hvs/mission_event.
Writes the end-of-mission report into reports/.
"""
from __future__ import annotations

import os
import time
from datetime import datetime, timezone

import rclpy
from rclpy.node import Node

from std_msgs.msg import String, UInt32
from std_srvs.srv import Trigger

from hvs_interfaces.msg import MissionStatus, SafetyStatus
from hvs_interfaces.srv import CaptureInspection, SetMode, StartMission

from hvs_mission.report import find_latest_session, generate_report, load_records

S = MissionStatus
STATE_NAMES = {S.STATE_BOOT: "BOOT", S.STATE_STANDBY: "STANDBY",
               S.STATE_MANUAL: "MANUAL", S.STATE_AUTONOMOUS: "AUTONOMOUS",
               S.STATE_INSPECTING: "INSPECTING", S.STATE_VEGETATION: "VEGETATION",
               S.STATE_RETURN_HOME: "RETURN_HOME", S.STATE_COMPLETE: "COMPLETE",
               S.STATE_FAULT: "FAULT"}


class MissionManager(Node):
    def __init__(self) -> None:
        super().__init__("mission_manager")
        self.declare_parameter("status_rate_hz", 2.0)
        self.declare_parameter("boot_timeout_s", 60.0)
        self.declare_parameter("inspect_settle_s", 1.5)
        self.declare_parameter("veg_dwell_s", 10.0)
        self.declare_parameter("inspection_data_dir",
                               os.path.expanduser("~/HVS-Bot/inspection_data"))
        self.declare_parameter("reports_dir", os.path.expanduser("~/HVS-Bot/reports"))
        self.declare_parameter("skip_capture_prefix", "transit")

        self.state = S.STATE_BOOT
        self.message = "booting: waiting for base telemetry"
        self.enable_inspection = True
        self.enable_vegetation = False
        self.wp_current = 0
        self.wp_total = 0
        self._current_label = ""
        self._safety: SafetyStatus | None = None
        self._boot_t = time.monotonic()
        self._mission_id = ""
        self._events: list = []
        self._dwell_timer = None
        self._complete_timer = None
        self._captures = 0

        self.pub_status = self.create_publisher(MissionStatus, "hvs/mission_status", 10)
        self.pub_event = self.create_publisher(String, "hvs/mission_event", 10)

        self.create_subscription(SafetyStatus, "hvs/safety_status", self._on_safety, 10)
        self.create_subscription(String, "hvs/waypoints/event", self._on_wp_event, 10)
        self.create_subscription(String, "hvs/comm_loss_action", self._on_comm_loss, 10)
        self.create_subscription(UInt32, "hvs/waypoints/current",
                                 lambda m: setattr(self, "wp_current", m.data), 10)
        self.create_subscription(UInt32, "hvs/waypoints/total",
                                 lambda m: setattr(self, "wp_total", m.data), 10)

        self.cli_wp_start = self.create_client(StartMission, "hvs/waypoints/start")
        self.cli_wp_stop = self.create_client(Trigger, "hvs/waypoints/stop")
        self.cli_wp_home = self.create_client(Trigger, "hvs/waypoints/return_home")
        self.cli_wp_advance = self.create_client(Trigger, "hvs/waypoints/advance")
        self.cli_capture = self.create_client(CaptureInspection, "hvs/capture_inspection")

        self.create_service(SetMode, "hvs/set_mode", self._on_set_mode)
        self.create_service(StartMission, "hvs/start_mission", self._on_start_mission)
        self.create_service(Trigger, "hvs/return_home", self._on_return_home)

        self.create_timer(1.0 / float(self.get_parameter("status_rate_hz").value),
                          self._publish_status)

    # ---------------------------- utilities -----------------------------
    def _set_state(self, state: int, message: str = "") -> None:
        if state != self.state:
            self._log(f"state {STATE_NAMES[self.state]} -> {STATE_NAMES[state]}"
                      + (f": {message}" if message else ""))
        self.state = state
        self.message = message

    def _log(self, event: str) -> None:
        self.get_logger().info(event)
        self._events.append({"utc": datetime.now(timezone.utc).isoformat(timespec="seconds"),
                             "event": event})
        self.pub_event.publish(String(data=event))

    def _publish_status(self) -> None:
        msg = MissionStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.state = self.state
        msg.state_name = STATE_NAMES[self.state]
        msg.current_waypoint = int(self.wp_current)
        msg.total_waypoints = int(self.wp_total)
        msg.message = self.message
        self.pub_status.publish(msg)
        # BOOT -> STANDBY once the safety manager sees healthy base telemetry
        if self.state == S.STATE_BOOT:
            if self._safety is not None and self._safety.base_link_ok:
                self._set_state(S.STATE_STANDBY, "hardware checks passed")
            elif time.monotonic() - self._boot_t > \
                    float(self.get_parameter("boot_timeout_s").value):
                self.message = "boot timeout: base telemetry missing (check Arduino link)"

    # ----------------------------- safety --------------------------------
    def _on_safety(self, msg: SafetyStatus) -> None:
        self._safety = msg
        if msg.gate_level == SafetyStatus.GATE_ESTOP and self.state not in (
                S.STATE_BOOT, S.STATE_FAULT):
            self._cancel_timers()
            self._call(self.cli_wp_stop, Trigger.Request())
            self._set_state(S.STATE_FAULT,
                            "E-stop/fault latched: " + ", ".join(msg.active_faults))

    def _on_comm_loss(self, msg: String) -> None:
        if msg.data == "return_home" and self.state in (
                S.STATE_AUTONOMOUS, S.STATE_INSPECTING, S.STATE_VEGETATION):
            self._log("operator link lost: returning home (comm_loss_policy)")
            self._go_home()

    # --------------------------- mode services ---------------------------
    def _on_set_mode(self, req: SetMode.Request, res: SetMode.Response):
        gate = self._safety.gate_level if self._safety else SafetyStatus.GATE_STOP
        if req.mode == S.STATE_MANUAL:
            if self.state == S.STATE_FAULT and gate == SafetyStatus.GATE_ESTOP:
                res.accepted, res.message = False, "fault latched: reset first"
                return res
            self._cancel_mission("manual mode requested")
            self._set_state(S.STATE_MANUAL, "manual control enabled")
            res.accepted, res.message = True, "MANUAL"
        elif req.mode == S.STATE_STANDBY:
            if self.state == S.STATE_FAULT and gate == SafetyStatus.GATE_ESTOP:
                res.accepted, res.message = False, "fault latched: reset first"
                return res
            self._cancel_mission("standby requested")
            self._set_state(S.STATE_STANDBY, "standing by")
            res.accepted, res.message = True, "STANDBY"
        elif req.mode == S.STATE_RETURN_HOME:
            ok = self._go_home()
            res.accepted = ok
            res.message = "returning home" if ok else "cannot return home now"
        else:
            res.accepted = False
            res.message = "only MANUAL(2), STANDBY(1) and RETURN_HOME(6) can be set directly"
        return res

    def _on_start_mission(self, req: StartMission.Request, res: StartMission.Response):
        gate = self._safety.gate_level if self._safety else SafetyStatus.GATE_STOP
        if self.state not in (S.STATE_STANDBY, S.STATE_MANUAL):
            res.accepted, res.message = False, f"cannot start from {STATE_NAMES[self.state]}"
            return res
        if gate in (SafetyStatus.GATE_STOP, SafetyStatus.GATE_ESTOP):
            res.accepted, res.message = False, "safety gate is not clear"
            return res
        if not self.cli_wp_start.service_is_ready():
            res.accepted, res.message = False, "waypoint mission node unavailable"
            return res
        self.enable_inspection = bool(req.enable_inspection)
        self.enable_vegetation = bool(req.enable_vegetation)
        self._mission_id = datetime.now(timezone.utc).strftime("mission_%Y%m%dT%H%M%SZ")
        self._events = []
        self._captures = 0
        self._log(f"mission {self._mission_id} starting "
                  f"(inspection={self.enable_inspection}, vegetation={self.enable_vegetation})")
        self.cli_wp_start.call_async(req).add_done_callback(self._on_wp_started)
        self._set_state(S.STATE_AUTONOMOUS, "starting waypoint navigation")
        res.accepted, res.message = True, f"{self._mission_id} started"
        return res

    def _on_wp_started(self, future) -> None:
        try:
            r = future.result()
        except Exception as e:  # noqa: BLE001
            self._set_state(S.STATE_STANDBY, f"waypoint start failed: {e}")
            return
        if not r.accepted:
            self._set_state(S.STATE_STANDBY, f"waypoint start rejected: {r.message}")

    def _on_return_home(self, req, res):
        ok = self._go_home()
        res.success = ok
        res.message = "returning home" if ok else "return home unavailable"
        return res

    def _go_home(self) -> bool:
        if not self.cli_wp_home.service_is_ready():
            return False
        self._cancel_timers()
        self.cli_wp_home.call_async(Trigger.Request())
        self._set_state(S.STATE_RETURN_HOME, "returning to home position")
        return True

    def _cancel_mission(self, reason: str) -> None:
        self._cancel_timers()
        if self.state in (S.STATE_AUTONOMOUS, S.STATE_INSPECTING,
                          S.STATE_VEGETATION, S.STATE_RETURN_HOME):
            self._call(self.cli_wp_stop, Trigger.Request())
            self._log(f"mission cancelled: {reason}")

    def _cancel_timers(self) -> None:
        for t in (self._dwell_timer, self._complete_timer):
            if t is not None:
                t.cancel()
        self._dwell_timer = self._complete_timer = None

    def _call(self, client, request) -> None:
        if client.service_is_ready():
            client.call_async(request)

    # ------------------------- waypoint events ---------------------------
    def _on_wp_event(self, msg: String) -> None:
        ev = msg.data
        if ev.startswith("reached:"):
            parts = ev.split(":", 2)
            self._current_label = parts[2] if len(parts) > 2 else f"wp{parts[1]}"
            skip = self._current_label.startswith(
                self.get_parameter("skip_capture_prefix").value)
            if self.state in (S.STATE_AUTONOMOUS,) and not skip:
                self._set_state(S.STATE_INSPECTING, f"inspecting {self._current_label}")
                settle = float(self.get_parameter("inspect_settle_s").value)
                self._dwell_timer = self.create_timer(settle, self._do_capture)
            else:
                self._advance()
        elif ev.startswith("failed:"):
            self._log(f"waypoint {ev}")
        elif ev == "complete":
            self._log("all waypoints visited")
            self._go_home()
        elif ev == "home_reached":
            self._finish_mission()
        elif ev.startswith("error:") and self.state == S.STATE_RETURN_HOME:
            self._set_state(S.STATE_FAULT, f"return home failed ({ev})")

    def _do_capture(self) -> None:
        self._cancel_timers()
        if self.state != S.STATE_INSPECTING:
            return
        if self.enable_inspection and self.cli_capture.service_is_ready():
            req = CaptureInspection.Request()
            req.label = self._current_label
            self.cli_capture.call_async(req).add_done_callback(self._on_capture_done)
        else:
            self._after_inspection()

    def _on_capture_done(self, future) -> None:
        try:
            r = future.result()
            if r.success:
                self._captures += 1
                self._log(f"inspection captured: {r.record_id}")
            else:
                self._log(f"inspection capture failed: {r.message}")
        except Exception as e:  # noqa: BLE001
            self._log(f"inspection capture error: {e}")
        self._after_inspection()

    def _after_inspection(self) -> None:
        if self.enable_vegetation and self.state == S.STATE_INSPECTING:
            self._set_state(S.STATE_VEGETATION,
                            f"vegetation dwell at {self._current_label}")
            dwell = float(self.get_parameter("veg_dwell_s").value)
            self._dwell_timer = self.create_timer(dwell, self._end_veg_dwell)
        else:
            self._advance()

    def _end_veg_dwell(self) -> None:
        self._cancel_timers()
        if self.state == S.STATE_VEGETATION:
            self._advance()

    def _advance(self) -> None:
        if self.state in (S.STATE_INSPECTING, S.STATE_VEGETATION, S.STATE_AUTONOMOUS):
            self._set_state(S.STATE_AUTONOMOUS, "navigating to next waypoint")
            self._call(self.cli_wp_advance, Trigger.Request())

    # --------------------------- completion ------------------------------
    def _finish_mission(self) -> None:
        self._set_state(S.STATE_COMPLETE, "mission complete: generating report")
        try:
            data_dir = self.get_parameter("inspection_data_dir").value
            records = load_records(find_latest_session(data_dir) or "")
            summary = {
                "mission_id": self._mission_id or "manual_session",
                "waypoints_total": int(self.wp_total),
                "inspection_captures": self._captures,
                "vegetation_enabled": self.enable_vegetation,
                "result": "complete",
            }
            path = generate_report(self._mission_id or "manual_session",
                                   self._events, records,
                                   self.get_parameter("reports_dir").value, summary)
            self._log(f"report written: {path}")
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f"report generation failed: {e}")
        self._complete_timer = self.create_timer(5.0, self._back_to_standby)

    def _back_to_standby(self) -> None:
        self._cancel_timers()
        if self.state == S.STATE_COMPLETE:
            self._set_state(S.STATE_STANDBY, "ready")


def main(args=None):
    rclpy.init(args=args)
    node = MissionManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

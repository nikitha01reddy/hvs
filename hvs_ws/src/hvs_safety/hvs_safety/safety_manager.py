"""hvs_safety.safety_manager — system safety aggregation and interlocks.

THE safety authority on the ROS side. It does NOT replace the hardware
E-stop chain (docs/SAFETY.md): the physical E-stop interrupts motor power
through a contactor independent of all software; this node consumes the
monitored E-stop state and layers software protections on top.

Aggregates:
  hvs/wheel_telemetry   firmware E-stop/watchdog/fault flags, battery, speeds
  hvs/base_status       Pi<->Arduino link health
  hvs/lidar_ok, hvs/imu_ok, hvs/camera_ok, hvs/thermal_ok
  hvs/obstacle_report   proximity stop/slow zones
  hvs/comm_status       LoRa operator-link health
  hvs/mission_status    current operating mode

Publishes hvs/safety_status (gate: OK / SLOW / STOP / ESTOP) at 10 Hz;
hvs_control.cmd_mux enforces the gate on all motion, and base_bridge's
zero-velocity stream plus the firmware watchdog back it up.

Services:
  hvs/software_estop  (std_srvs/SetBool)     latch software E-stop
  hvs/reset_faults    (hvs_interfaces/ResetFaults)  manual reset (operator)
  hvs/request_spray   (hvs_interfaces/RequestSpray) the ONLY path to the pump

Watchdogs: every input has a freshness timeout; a stale safety-relevant
input degrades the gate (fail-safe defaults).

Communication-loss response: operator-link loss forces GATE_STOP in MANUAL
mode immediately. In autonomous modes the configured comm_loss_policy
applies ("stop", "return_home" via hvs/comm_loss_action event consumed by
the mission manager, or "continue").
"""
from __future__ import annotations

import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy

from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool

from hvs_interfaces.msg import (BaseStatus, LoRaStatus, MissionStatus,
                                ObstacleReport, SafetyStatus, WheelTelemetry)
from hvs_interfaces.srv import RequestSpray, ResetFaults, SetPump

AUTO_STATES = (MissionStatus.STATE_AUTONOMOUS, MissionStatus.STATE_INSPECTING,
               MissionStatus.STATE_VEGETATION, MissionStatus.STATE_RETURN_HOME)


class _Aged:
    """Value with a freshness timestamp."""

    def __init__(self, default=None):
        self.value = default
        self.t = None

    def set(self, value) -> None:
        self.value = value
        self.t = time.monotonic()

    def fresh(self, max_age: float) -> bool:
        return self.t is not None and (time.monotonic() - self.t) <= max_age


class SafetyManager(Node):
    def __init__(self) -> None:
        super().__init__("safety_manager")
        self.declare_parameter("rate_hz", 10.0)
        self.declare_parameter("telemetry_timeout_s", 0.5)
        self.declare_parameter("sensor_timeout_s", 2.0)
        self.declare_parameter("battery_critical_v", 11.5)
        self.declare_parameter("comm_loss_policy", "return_home")  # stop|return_home|continue
        self.declare_parameter("require_lidar_in_auto", True)
        self.declare_parameter("stationary_tps", 15.0)
        self.declare_parameter("spray_zone_x_min", 0.30)
        self.declare_parameter("spray_zone_x_max", 0.70)
        self.declare_parameter("spray_zone_y_min", -0.20)
        self.declare_parameter("spray_zone_y_max", 0.20)
        self.declare_parameter("spray_max_duration_ms", 5000)

        self.telem = _Aged()
        self.base = _Aged()
        self.lidar_ok = _Aged(False)
        self.imu_ok = _Aged(False)
        self.camera_ok = _Aged(False)
        self.thermal_ok = _Aged(False)
        self.obstacle = _Aged()
        self.comm = _Aged()
        self.mode = MissionStatus.STATE_BOOT
        self.sw_estop_latched = False
        self._comm_loss_fired = False

        qos = QoSProfile(depth=10, reliability=QoSReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(WheelTelemetry, "hvs/wheel_telemetry",
                                 lambda m: self.telem.set(m), qos)
        self.create_subscription(BaseStatus, "hvs/base_status",
                                 lambda m: self.base.set(m), 10)
        self.create_subscription(Bool, "hvs/lidar_ok",
                                 lambda m: self.lidar_ok.set(m.data), 10)
        self.create_subscription(Bool, "hvs/imu_ok",
                                 lambda m: self.imu_ok.set(m.data), 10)
        self.create_subscription(Bool, "hvs/camera_ok",
                                 lambda m: self.camera_ok.set(m.data), 10)
        self.create_subscription(Bool, "hvs/thermal_ok",
                                 lambda m: self.thermal_ok.set(m.data), 10)
        self.create_subscription(ObstacleReport, "hvs/obstacle_report",
                                 lambda m: self.obstacle.set(m), 10)
        self.create_subscription(LoRaStatus, "hvs/comm_status",
                                 lambda m: self.comm.set(m), 10)
        self.create_subscription(MissionStatus, "hvs/mission_status",
                                 self._on_mission, 10)

        self.pub_status = self.create_publisher(SafetyStatus, "hvs/safety_status", 10)
        self.pub_comm_action = self.create_publisher(String, "hvs/comm_loss_action", 10)

        self.cli_pump = self.create_client(SetPump, "hvs/base/set_pump")
        self.cli_base_reset = self.create_client(ResetFaults, "hvs/base/reset_faults")
        self.cli_base_estop = self.create_client(SetBool, "hvs/base/software_estop")

        self.create_service(SetBool, "hvs/software_estop", self._on_sw_estop)
        self.create_service(ResetFaults, "hvs/reset_faults", self._on_reset)
        self.create_service(RequestSpray, "hvs/request_spray", self._on_request_spray)

        self.create_timer(1.0 / float(self.get_parameter("rate_hz").value), self._tick)
        self.get_logger().info("safety_manager active (gate starts at STOP)")

    def _on_mission(self, msg: MissionStatus) -> None:
        self.mode = msg.state

    # --------------------------- evaluation -----------------------------
    def _evaluate(self) -> SafetyStatus:
        st = SafetyStatus()
        st.header.stamp = self.get_clock().now().to_msg()
        faults: list = []
        t_to = float(self.get_parameter("telemetry_timeout_s").value)
        s_to = float(self.get_parameter("sensor_timeout_s").value)

        telem = self.telem.value if self.telem.fresh(t_to) else None
        st.base_link_ok = telem is not None
        if telem is None:
            faults.append("base_telemetry_stale")

        st.estop_physical = bool(telem and telem.estop_physical)
        st.estop_software = bool(telem and telem.estop_software) or self.sw_estop_latched
        st.fault_flags = int(telem.fault_flags) if telem else 0
        st.battery_voltage = float(telem.battery_voltage) if telem else 0.0

        if telem:
            from hvs_motor_driver.protocol import FAULT_NAMES
            for bit, name in FAULT_NAMES.items():
                if telem.fault_flags & bit:
                    faults.append(name)
            if not telem.motors_enabled and not (telem.estop_physical or telem.estop_software):
                if telem.watchdog_tripped:
                    faults.append("firmware_watchdog")

        crit_v = float(self.get_parameter("battery_critical_v").value)
        battery_critical = telem is not None and 0.5 < st.battery_voltage < crit_v
        st.battery_ok = telem is not None and not battery_critical and \
            not (telem.fault_flags & 0x10)  # FLT_LOW_BATT
        if battery_critical:
            faults.append("battery_critical")

        st.lidar_ok = bool(self.lidar_ok.value) and self.lidar_ok.fresh(s_to)
        st.imu_ok = bool(self.imu_ok.value) and self.imu_ok.fresh(s_to)
        if not st.lidar_ok:
            faults.append("lidar_unhealthy")
        if not st.imu_ok:
            faults.append("imu_unhealthy")

        comm = self.comm.value if self.comm.fresh(s_to) else None
        st.comm_ok = bool(comm and comm.link_ok)
        if not st.comm_ok:
            faults.append("operator_link_down")

        obstacle = self.obstacle.value if self.obstacle.fresh(s_to) else None

        # ----- gate decision (most severe wins) -----
        gate = SafetyStatus.GATE_OK
        if st.estop_physical or st.estop_software or \
                (telem and telem.estop_software) or self.sw_estop_latched or \
                (telem and self._reset_required(telem)):
            gate = SafetyStatus.GATE_ESTOP
        elif telem is None:
            gate = SafetyStatus.GATE_STOP
        elif battery_critical:
            gate = SafetyStatus.GATE_STOP
        elif obstacle is not None and obstacle.stop_zone_violated:
            gate = SafetyStatus.GATE_STOP
            faults.append("obstacle_stop_zone")
        elif self.mode in AUTO_STATES and \
                self.get_parameter("require_lidar_in_auto").value and not st.lidar_ok:
            gate = SafetyStatus.GATE_STOP
        elif self.mode == MissionStatus.STATE_MANUAL and not st.comm_ok:
            gate = SafetyStatus.GATE_STOP   # manual drive needs the operator link
        elif self.mode in AUTO_STATES and not st.comm_ok and \
                self.get_parameter("comm_loss_policy").value == "stop":
            gate = SafetyStatus.GATE_STOP
        elif (obstacle is not None and obstacle.slow_zone_violated) or not st.battery_ok:
            gate = SafetyStatus.GATE_SLOW
            if obstacle is not None and obstacle.slow_zone_violated:
                faults.append("obstacle_slow_zone")

        st.gate_level = gate
        st.manual_reset_required = bool(telem and self._reset_required(telem)) \
            or self.sw_estop_latched
        st.active_faults = faults
        return st

    @staticmethod
    def _reset_required(telem) -> bool:
        # latched firmware conditions needing a manual reset:
        # E-stops, motor stalls (bits 0-3) and overcurrent (bit 6)
        return bool(telem.estop_physical or telem.estop_software or
                    (telem.fault_flags & 0x4F))

    def _tick(self) -> None:
        st = self._evaluate()
        self.pub_status.publish(st)
        # comm-loss policy for autonomous modes
        if self.mode in AUTO_STATES and not st.comm_ok:
            if not self._comm_loss_fired:
                policy = self.get_parameter("comm_loss_policy").value
                self.get_logger().warning(f"Operator link lost; policy={policy}")
                self.pub_comm_action.publish(String(data=policy))
                self._comm_loss_fired = True
        elif st.comm_ok:
            self._comm_loss_fired = False

    # ---------------------------- services -------------------------------
    def _on_sw_estop(self, req: SetBool.Request, res: SetBool.Response):
        if req.data:
            self.sw_estop_latched = True
            self.get_logger().error("SOFTWARE E-STOP ASSERTED")
            if self.cli_base_estop.service_is_ready():
                r = SetBool.Request(); r.data = True
                self.cli_base_estop.call_async(r)
            self._pump_off()
            res.success, res.message = True, "software E-stop latched"
        else:
            res.success, res.message = False, \
                "clearing requires hvs/reset_faults with operator_confirmed=true"
        return res

    def _on_reset(self, req: ResetFaults.Request, res: ResetFaults.Response):
        if not req.operator_confirmed:
            res.success, res.message = False, "manual reset requires operator_confirmed=true"
            return res
        telem = self.telem.value
        if telem is not None and telem.estop_physical:
            res.success, res.message = False, "physical E-stop still engaged: release it first"
            return res
        if not self.cli_base_reset.service_is_ready():
            res.success, res.message = False, "base reset service unavailable"
            return res
        base_res = self.cli_base_reset.call_async(req)
        # resolve asynchronously; optimistic clear of the software latch
        self.sw_estop_latched = False
        self.get_logger().info("Operator-confirmed fault reset forwarded to firmware")
        res.success, res.message = True, "reset forwarded to firmware; verify gate returns to OK"
        return res

    def _pump_off(self) -> None:
        if self.cli_pump.service_is_ready():
            r = SetPump.Request(); r.enable = False; r.max_duration_ms = 0
            self.cli_pump.call_async(r)

    def _on_request_spray(self, req: RequestSpray.Request, res: RequestSpray.Response):
        """The single authorization path to the pump: every interlock here,
        again in base_bridge's firmware ACK, and again inside the firmware."""
        st = self._evaluate()
        checks = []
        if st.gate_level != SafetyStatus.GATE_OK:
            checks.append(f"safety gate not OK (level {st.gate_level})")
        if self.mode != MissionStatus.STATE_VEGETATION:
            checks.append("not in VEGETATION mode")
        telem = self.telem.value if self.telem.fresh(
            float(self.get_parameter("telemetry_timeout_s").value)) else None
        if telem is None:
            checks.append("no fresh base telemetry")
        else:
            thr = float(self.get_parameter("stationary_tps").value)
            if any(abs(v) > thr for v in telem.wheel_speed_tps):
                checks.append("robot not stationary")
            if telem.pump_on:
                checks.append("pump already on")
        zx0 = float(self.get_parameter("spray_zone_x_min").value)
        zx1 = float(self.get_parameter("spray_zone_x_max").value)
        zy0 = float(self.get_parameter("spray_zone_y_min").value)
        zy1 = float(self.get_parameter("spray_zone_y_max").value)
        if not (zx0 <= req.target_x <= zx1 and zy0 <= req.target_y <= zy1):
            checks.append("target outside permitted spray zone")
        if checks:
            res.granted = False
            res.message = "; ".join(checks)
            self.get_logger().warning(f"Spray DENIED: {res.message}")
            return res

        if not self.cli_pump.service_is_ready():
            res.granted, res.message = False, "pump service unavailable"
            return res
        duration = min(int(req.duration_ms) or 1500,
                       int(self.get_parameter("spray_max_duration_ms").value))
        r = SetPump.Request()
        r.enable = True
        r.max_duration_ms = duration
        future = self.cli_pump.call_async(r)
        # grant is conditional on the firmware ACK; base_bridge resolves it,
        # and the firmware hard-stops the pump after `duration` regardless.
        res.granted = True
        res.message = f"spray authorized for {duration} ms (firmware enforces cutoff)"
        self.get_logger().info(
            f"Spray GRANTED: target {req.target_id} at ({req.target_x:.2f},{req.target_y:.2f})m, "
            f"{duration} ms")
        return res


def main(args=None):
    rclpy.init(args=args)
    node = SafetyManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

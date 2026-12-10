"""hvs_communication.lora_node — 433 MHz LoRa operator link.

Serial port to a UART LoRa module in transparent mode (e.g. EBYTE
E32-433T on the Pi's UART or a USB-TTL adapter; the operator side runs
firmware/arduino_nano_rx + scripts/operator_console.py).

Downlink (robot -> operator):
  L_TLM_STATUS at telemetry_rate_hz (bandwidth-budgeted, default 2 Hz)
  L_TLM_EVENT for waypoint/vegetation/safety events

Uplink (operator -> robot), each validated (CRC + length) and ACKed:
  movement (L_CMD_TWIST -> cmd_vel_manual), mode changes, mission start,
  return home, E-stop, operator-confirmed reset, spray authorization,
  manual inspection capture, pan-tilt, ping.

Link health: publishes hvs/comm_status (LoRaStatus). If no valid operator
frame arrives within link_timeout_s the link is reported down and
hvs_safety applies the communication-loss response (docs/SAFETY.md).
"""
from __future__ import annotations

import math
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy

from geometry_msgs.msg import Twist, Vector3
from nav_msgs.msg import Odometry
from rcl_interfaces.srv import SetParameters
from rcl_interfaces.msg import Parameter, ParameterValue, ParameterType
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

from hvs_interfaces.msg import (LoRaStatus, MissionStatus, ObstacleReport,
                                SafetyStatus, ThermalStats, WheelTelemetry)
from hvs_interfaces.srv import CaptureInspection, ResetFaults, SetMode, StartMission

from hvs_motor_driver import protocol as proto
from hvs_communication import lora_protocol as lp


try:
    import serial
except ImportError:  # pragma: no cover
    serial = None


class LoRaNode(Node):
    def __init__(self) -> None:
        super().__init__("lora_node")
        self.declare_parameter("port", "/dev/hvs_lora")
        self.declare_parameter("fallback_port", "/dev/ttyUSB0")
        self.declare_parameter("baud", 9600)
        self.declare_parameter("telemetry_rate_hz", 2.0)
        self.declare_parameter("link_timeout_s", 5.0)

        qos = QoSProfile(depth=10, reliability=QoSReliabilityPolicy.BEST_EFFORT)
        # state caches for the downlink
        self._safety = None
        self._mission = None
        self._telem = None
        self._obstacle = None
        self._thermal = None
        self._pose = (0.0, 0.0, 0.0)
        self._veg_auth = False
        self.create_subscription(SafetyStatus, "hvs/safety_status",
                                 lambda m: setattr(self, "_safety", m), 10)
        self.create_subscription(MissionStatus, "hvs/mission_status",
                                 lambda m: setattr(self, "_mission", m), 10)
        self.create_subscription(WheelTelemetry, "hvs/wheel_telemetry",
                                 lambda m: setattr(self, "_telem", m), qos)
        self.create_subscription(ObstacleReport, "hvs/obstacle_report",
                                 lambda m: setattr(self, "_obstacle", m), 10)
        self.create_subscription(ThermalStats, "thermal/stats",
                                 lambda m: setattr(self, "_thermal", m), 10)
        self.create_subscription(Odometry, "odometry/filtered", self._on_odom, 10)
        for topic in ("hvs/waypoints/event", "hvs/vegetation/event", "hvs/mission_event"):
            self.create_subscription(String, topic,
                                     lambda m, t=topic: self._send_event(m.data), 10)

        self.pub_cmd = self.create_publisher(Twist, "cmd_vel_manual", 10)
        self.pub_pan_tilt = self.create_publisher(Vector3, "hvs/pan_tilt/command", 10)
        self.pub_link = self.create_publisher(LoRaStatus, "hvs/comm_status", 10)

        self.cli_mode = self.create_client(SetMode, "hvs/set_mode")
        self.cli_start = self.create_client(StartMission, "hvs/start_mission")
        self.cli_home = self.create_client(Trigger, "hvs/return_home")
        self.cli_estop = self.create_client(SetBool, "hvs/software_estop")
        self.cli_reset = self.create_client(ResetFaults, "hvs/reset_faults")
        self.cli_capture = self.create_client(CaptureInspection, "hvs/capture_inspection")
        self.cli_veg_param = self.create_client(
            SetParameters, "/spray_controller/set_parameters")

        self._lock = threading.Lock()
        self._ser = None
        self._parser = proto.Parser()
        self._tx_seq = 0
        self._tx_frames = 0
        self._last_rx = None
        self._stop = threading.Event()
        threading.Thread(target=self._reader_loop, daemon=True).start()

        self.create_timer(1.0 / float(self.get_parameter("telemetry_rate_hz").value),
                          self._telemetry_tick)
        self.create_timer(1.0, self._link_tick)

    # ------------------------------ serial ------------------------------
    def _open(self):
        if serial is None:
            self.get_logger().fatal("pyserial not installed")
            time.sleep(5)
            return None
        for port in (self.get_parameter("port").value,
                     self.get_parameter("fallback_port").value):
            try:
                s = serial.Serial(port, int(self.get_parameter("baud").value), timeout=0.1)
                self.get_logger().info(f"LoRa module on {port}")
                return s
            except (OSError, serial.SerialException):
                continue
        return None

    def _reader_loop(self) -> None:
        while not self._stop.is_set():
            with self._lock:
                ser = self._ser
            if ser is None:
                ser = self._open()
                with self._lock:
                    self._ser = ser
                if ser is None:
                    time.sleep(2.0)
                    continue
            try:
                data = ser.read(128)
            except (OSError, serial.SerialException):
                self.get_logger().warning("LoRa serial lost; reconnecting")
                with self._lock:
                    self._ser = None
                continue
            if not data:
                continue
            for frame in self._parser.feed(data):
                self._last_rx = time.monotonic()
                self._handle(frame)

    def _send(self, msg_id: int, payload: bytes = b"") -> None:
        with self._lock:
            if self._ser is None:
                return
            try:
                self._tx_seq = (self._tx_seq + 1) & 0xFF
                self._ser.write(proto.build_frame(msg_id, self._tx_seq, payload))
                self._tx_frames += 1
            except (OSError, serial.SerialException):
                self._ser = None

    def _ack(self, cmd_id: int, ok: bool = True) -> None:
        self._send(lp.L_ACK, bytes([cmd_id & 0xFF, 0 if ok else 1]))

    def _send_event(self, text: str) -> None:
        self._send(lp.L_TLM_EVENT, text.encode("utf-8")[:48])

    # --------------------------- uplink handling -------------------------
    def _handle(self, frame: proto.Frame) -> None:
        mid, pl = frame.msg_id, frame.payload
        try:
            if mid == lp.L_CMD_PING:
                pass  # rx timestamp already updated
            elif mid == lp.L_CMD_TWIST and len(pl) == 4:
                v, w = lp.unpack_twist(pl)
                t = Twist()
                t.linear.x, t.angular.z = v, w
                self.pub_cmd.publish(t)
            elif mid == lp.L_CMD_MODE and len(pl) == 1:
                self._call(self.cli_mode, SetMode.Request(mode=pl[0]))
                self._ack(mid)
            elif mid == lp.L_CMD_ESTOP:
                req = SetBool.Request(); req.data = True
                self._call(self.cli_estop, req)
                self._ack(mid)
            elif mid == lp.L_CMD_RESET:
                req = ResetFaults.Request(); req.operator_confirmed = True
                self._call(self.cli_reset, req)
                self._ack(mid)
            elif mid == lp.L_CMD_START_MISSION and len(pl) == 1:
                req = StartMission.Request()
                req.waypoint_file = ""
                req.enable_inspection = bool(pl[0] & lp.MISSION_FLAG_INSPECTION)
                req.enable_vegetation = bool(pl[0] & lp.MISSION_FLAG_VEGETATION)
                self._call(self.cli_start, req)
                self._ack(mid)
            elif mid == lp.L_CMD_RETURN_HOME:
                self._call(self.cli_home, Trigger.Request())
                self._ack(mid)
            elif mid == lp.L_CMD_VEG_AUTH and len(pl) == 1:
                self._set_veg_auth(bool(pl[0]))
                self._ack(mid)
            elif mid == lp.L_CMD_CAPTURE:
                req = CaptureInspection.Request(); req.label = "operator_manual"
                self._call(self.cli_capture, req)
                self._ack(mid)
            elif mid == lp.L_CMD_PAN_TILT and len(pl) == 4:
                pan, tilt = lp.unpack_pan_tilt(pl)
                self.pub_pan_tilt.publish(Vector3(x=pan, y=tilt, z=0.0))
            else:
                self._ack(mid, ok=False)
        except Exception as e:  # noqa: BLE001 - never die on a bad frame
            self.get_logger().error(f"uplink handling failed for 0x{mid:02X}: {e}")
            self._ack(mid, ok=False)

    def _call(self, client, request) -> None:
        if client.service_is_ready():
            client.call_async(request)
        else:
            self.get_logger().warning(f"service {client.srv_name} unavailable")

    def _set_veg_auth(self, enable: bool) -> None:
        self._veg_auth = enable
        p = Parameter()
        p.name = "operator_authorization"
        p.value = ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=enable)
        req = SetParameters.Request(parameters=[p])
        self._call(self.cli_veg_param, req)
        self.get_logger().warning(f"Operator spray authorization: {enable}")

    # ----------------------------- downlink ------------------------------
    def _on_odom(self, msg: Odometry) -> None:
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self._pose = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw)

    def _telemetry_tick(self) -> None:
        s, m, t = self._safety, self._mission, self._telem
        flags = 0
        if s:
            flags |= lp.FLAG_ESTOP_PHY * int(s.estop_physical)
            flags |= lp.FLAG_ESTOP_SW * int(s.estop_software)
            flags |= lp.FLAG_BASE_OK * int(s.base_link_ok)
            flags |= lp.FLAG_LIDAR_OK * int(s.lidar_ok)
            flags |= lp.FLAG_RESET_REQ * int(s.manual_reset_required)
        if t and t.pump_on:
            flags |= lp.FLAG_PUMP_ON
        if self._veg_auth:
            flags |= lp.FLAG_VEG_AUTH
        status = lp.StatusTelemetry(
            battery_cv=int((t.battery_voltage if t else 0.0) * 100),
            gate_level=int(s.gate_level) if s else SafetyStatus.GATE_STOP,
            mode=int(m.state) if m else 0,
            flags=flags,
            wp_current=int(m.current_waypoint) if m else 0,
            wp_total=int(m.total_waypoints) if m else 0,
            pose_x_cm=int(self._pose[0] * 100),
            pose_y_cm=int(self._pose[1] * 100),
            yaw_mrad=int(self._pose[2] * 1000),
            front_mm=int((self._obstacle.min_range_front if self._obstacle else 0.0) * 1000),
            thermal_max_dc=int((self._thermal.t_max if self._thermal else 0.0) * 10),
            fault_flags=int(s.fault_flags) if s else 0,
        )
        self._send(lp.L_TLM_STATUS, status.pack())

    def _link_tick(self) -> None:
        msg = LoRaStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        age = (time.monotonic() - self._last_rx) if self._last_rx else 1e9
        msg.last_rx_age = float(age)
        msg.link_ok = age < float(self.get_parameter("link_timeout_s").value)
        msg.rx_frames = int(self._parser.frames_ok)
        msg.crc_errors = int(self._parser.crc_errors)
        msg.tx_frames = int(self._tx_frames)
        msg.last_rssi = 0
        self.pub_link.publish(msg)

    def destroy_node(self):
        self._stop.set()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = LoRaNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

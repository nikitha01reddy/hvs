"""hvs_motor_driver.base_bridge — ROS 2 bridge to the Arduino Mega.

- Streams velocity setpoints (from /cmd_vel_out, already safety-gated by
  hvs_control.cmd_mux) to the firmware at tx_rate_hz; sends PING when idle
  so the firmware watchdog stays fed only while ROS is alive and willing.
- Decodes 50 Hz telemetry into WheelTelemetry, BatteryState, Range x3 and
  BaseStatus.
- Exposes the raw pump service (called ONLY by hvs_safety.safety_manager),
  fault reset and software E-stop services.
- Pushes PID/battery configuration to the firmware on (re)connect.
- Reconnects automatically if the serial link drops.
"""
from __future__ import annotations

import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSDurabilityPolicy

from geometry_msgs.msg import Twist
from sensor_msgs.msg import BatteryState, Range
from std_srvs.srv import SetBool

from hvs_interfaces.msg import WheelTelemetry, BaseStatus
from hvs_interfaces.srv import SetPump, ResetFaults

from hvs_motor_driver import protocol as proto

try:
    import serial
except ImportError:  # pragma: no cover - dependency documented in requirements.txt
    serial = None

US_FRAMES = ("ultrasonic_left_link", "ultrasonic_centre_link", "ultrasonic_right_link")


class BaseBridge(Node):
    def __init__(self) -> None:
        super().__init__("base_bridge")

        self.declare_parameter("port", "/dev/hvs_arduino")
        self.declare_parameter("fallback_port", "/dev/ttyACM0")
        self.declare_parameter("baud", 115200)
        self.declare_parameter("tx_rate_hz", 25.0)
        self.declare_parameter("cmd_timeout_s", 0.4)   # stop streaming stale cmds
        self.declare_parameter("wheel_radius_m", 0.050)
        self.declare_parameter("track_width_m", 0.42)
        self.declare_parameter("ticks_per_rev", 356.3)
        self.declare_parameter("max_wheel_speed_mps", 0.50)
        self.declare_parameter("pid_kp", 0.60)
        self.declare_parameter("pid_ki", 2.50)
        self.declare_parameter("pid_kd", 0.0)
        self.declare_parameter("accel_limit_tps2", 1500.0)
        self.declare_parameter("battery_low_v", 12.0)
        self.declare_parameter("ultrasonic_fov_rad", 0.5)
        self.declare_parameter("ultrasonic_max_m", 4.5)

        from hvs_control.kinematics import DriveGeometry, twist_to_wheel_tps
        self._twist_to_wheel_tps = twist_to_wheel_tps
        self.geom = DriveGeometry(
            wheel_radius_m=self.get_parameter("wheel_radius_m").value,
            track_width_m=self.get_parameter("track_width_m").value,
            ticks_per_rev=self.get_parameter("ticks_per_rev").value,
            max_wheel_speed_mps=self.get_parameter("max_wheel_speed_mps").value,
        )

        sensor_qos = QoSProfile(depth=10, reliability=QoSReliabilityPolicy.BEST_EFFORT,
                                durability=QoSDurabilityPolicy.VOLATILE)
        self.pub_wheel = self.create_publisher(WheelTelemetry, "hvs/wheel_telemetry", sensor_qos)
        self.pub_batt = self.create_publisher(BatteryState, "hvs/battery", 10)
        self.pub_status = self.create_publisher(BaseStatus, "hvs/base_status", 10)
        self.pub_range = [self.create_publisher(Range, f"hvs/ultrasonic/range_{i}", sensor_qos)
                          for i in range(3)]

        self.sub_cmd = self.create_subscription(Twist, "cmd_vel_out", self._on_cmd_vel, 10)

        self.srv_pump = self.create_service(SetPump, "hvs/base/set_pump", self._on_set_pump)
        self.srv_reset = self.create_service(ResetFaults, "hvs/base/reset_faults", self._on_reset)
        self.srv_estop = self.create_service(SetBool, "hvs/base/software_estop", self._on_sw_estop)

        self._lock = threading.Lock()
        self._ser = None
        self._parser = proto.Parser()
        self._tx_seq = 0
        self._tx_frames = 0
        self._last_cmd = (0.0, 0.0)
        self._last_cmd_time = 0.0
        self._last_telem_time = 0.0
        self._last_ack = None
        self._stop = threading.Event()
        self._reader = threading.Thread(target=self._reader_loop, daemon=True)
        self._reader.start()

        tx_period = 1.0 / float(self.get_parameter("tx_rate_hz").value)
        self.create_timer(tx_period, self._tx_tick)
        self.create_timer(0.5, self._status_tick)
        self.get_logger().info("base_bridge started (port=%s)" % self.get_parameter("port").value)

    # ------------------------------ serial ------------------------------
    def _open_serial(self):
        if serial is None:
            self.get_logger().fatal("pyserial not installed: pip install pyserial")
            time.sleep(5.0)
            return None
        for port in (self.get_parameter("port").value,
                     self.get_parameter("fallback_port").value):
            try:
                s = serial.Serial(port, int(self.get_parameter("baud").value), timeout=0.05)
                self.get_logger().info(f"Connected to Arduino on {port}")
                time.sleep(2.0)  # Mega resets on open (DTR); wait for boot
                self._push_config(s)
                return s
            except (OSError, serial.SerialException):
                continue
        return None

    def _push_config(self, s) -> None:
        cfg = [
            (proto.CFG_KP, self.get_parameter("pid_kp").value),
            (proto.CFG_KI, self.get_parameter("pid_ki").value),
            (proto.CFG_KD, self.get_parameter("pid_kd").value),
            (proto.CFG_ACCEL_LIMIT, self.get_parameter("accel_limit_tps2").value),
            (proto.CFG_BATT_LOW_V, self.get_parameter("battery_low_v").value),
        ]
        for pid, val in cfg:
            s.write(proto.build_frame(proto.MSG_CMD_CONFIG, self._next_seq(),
                                      proto.pack_config(pid, float(val))))
        s.flush()

    def _next_seq(self) -> int:
        self._tx_seq = (self._tx_seq + 1) & 0xFF
        self._tx_frames += 1
        return self._tx_seq

    def _send(self, msg_id: int, payload: bytes = b"") -> bool:
        with self._lock:
            if self._ser is None:
                return False
            try:
                self._ser.write(proto.build_frame(msg_id, self._next_seq(), payload))
                return True
            except (OSError, serial.SerialException):
                self._close_serial()
                return False

    def _close_serial(self) -> None:
        try:
            if self._ser:
                self._ser.close()
        except Exception:
            pass
        self._ser = None

    def _reader_loop(self) -> None:
        while not self._stop.is_set():
            with self._lock:
                ser = self._ser
            if ser is None:
                ser = self._open_serial()
                with self._lock:
                    self._ser = ser
                if ser is None:
                    time.sleep(1.0)
                    continue
            try:
                data = ser.read(256)
            except (OSError, serial.SerialException):
                self.get_logger().warning("Serial link lost; reconnecting")
                with self._lock:
                    self._close_serial()
                continue
            if not data:
                continue
            for frame in self._parser.feed(data):
                self._handle_frame(frame)

    # --------------------------- frame handling --------------------------
    def _handle_frame(self, frame: proto.Frame) -> None:
        if frame.msg_id == proto.MSG_TELEMETRY:
            try:
                t = proto.unpack_telemetry(frame.payload)
            except ValueError as e:
                self.get_logger().warning(f"Bad telemetry: {e}")
                return
            self._last_telem_time = time.monotonic()
            self._publish_telemetry(t)
        elif frame.msg_id == proto.MSG_ACK:
            if len(frame.payload) == 3:
                msg_id, seq, result = frame.payload
                self._last_ack = (msg_id, seq, result)
                if result != proto.ACK_OK:
                    self.get_logger().warning(
                        f"Firmware rejected msg 0x{msg_id:02X} (seq {seq}, result {result})")
        elif frame.msg_id == proto.MSG_HELLO:
            ver = tuple(frame.payload[:2]) if len(frame.payload) >= 2 else ("?", "?")
            self.get_logger().info(f"Firmware hello, protocol v{ver[0]}.{ver[1]}")

    def _publish_telemetry(self, t: proto.Telemetry) -> None:
        now = self.get_clock().now().to_msg()

        wt = WheelTelemetry()
        wt.header.stamp = now
        wt.header.frame_id = "base_link"
        wt.encoder_ticks = list(t.encoder_ticks)
        wt.wheel_speed_tps = [float(v) for v in t.wheel_speed_tps]
        wt.pwm = list(t.pwm)
        wt.battery_voltage = float(t.battery_v)
        wt.ultrasonic_m = [float(v) for v in t.ultrasonic_m]
        wt.estop_physical = t.estop_physical
        wt.estop_software = t.estop_software
        wt.motors_enabled = t.motors_enabled
        wt.pump_on = t.pump_on
        wt.watchdog_tripped = t.watchdog_tripped
        wt.fault_flags = t.faults
        self.pub_wheel.publish(wt)

        b = BatteryState()
        b.header.stamp = now
        b.voltage = float(t.battery_v)
        b.present = True
        b.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LIFE
        b.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
        self.pub_batt.publish(b)

        fov = float(self.get_parameter("ultrasonic_fov_rad").value)
        max_m = float(self.get_parameter("ultrasonic_max_m").value)
        for i, dist in enumerate(t.ultrasonic_m):
            r = Range()
            r.header.stamp = now
            r.header.frame_id = US_FRAMES[i]
            r.radiation_type = Range.ULTRASOUND
            r.field_of_view = fov
            r.min_range = 0.25
            r.max_range = max_m
            r.range = float(dist) if dist > 0.0 else float("inf")
            self.pub_range[i].publish(r)

    # ------------------------------ tx path -------------------------------
    def _on_cmd_vel(self, msg: Twist) -> None:
        self._last_cmd = (msg.linear.x, msg.angular.z)
        self._last_cmd_time = time.monotonic()

    def _tx_tick(self) -> None:
        now = time.monotonic()
        if now - self._last_cmd_time < float(self.get_parameter("cmd_timeout_s").value):
            v, w = self._last_cmd
            left, right = self._twist_to_wheel_tps(self.geom, v, w)
            self._send(proto.MSG_CMD_VEL, proto.pack_cmd_vel(left, right))
        else:
            # keep firmware watchdog fed, but command zero motion explicitly
            self._send(proto.MSG_CMD_VEL, proto.pack_cmd_vel(0, 0))

    def _status_tick(self) -> None:
        st = BaseStatus()
        st.header.stamp = self.get_clock().now().to_msg()
        with self._lock:
            st.serial_connected = self._ser is not None
        age = time.monotonic() - self._last_telem_time if self._last_telem_time else 1e9
        st.last_telemetry_age = float(age)
        st.rx_frames = int(self._parser.frames_ok)
        st.crc_errors = int(self._parser.crc_errors)
        st.tx_frames = int(self._tx_frames)
        self.pub_status.publish(st)

    # ------------------------------ services ------------------------------
    def _wait_ack(self, msg_id: int, timeout: float = 0.5):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            ack = self._last_ack
            if ack and ack[0] == msg_id:
                self._last_ack = None
                return ack[2]
            time.sleep(0.01)
        return None

    def _on_set_pump(self, req: SetPump.Request, res: SetPump.Response):
        self._last_ack = None
        ok = self._send(proto.MSG_CMD_PUMP, proto.pack_pump(req.enable, req.max_duration_ms))
        if not ok:
            res.accepted, res.message = False, "serial link down"
            return res
        result = self._wait_ack(proto.MSG_CMD_PUMP)
        if result == proto.ACK_OK:
            res.accepted, res.message = True, "pump command accepted by firmware"
        elif result is None:
            res.accepted, res.message = False, "no ACK from firmware"
        else:
            res.accepted, res.message = False, "firmware interlock rejected pump command"
        return res

    def _on_reset(self, req: ResetFaults.Request, res: ResetFaults.Response):
        if not req.operator_confirmed:
            res.success, res.message = False, "manual reset requires operator_confirmed=true"
            return res
        self._last_ack = None
        if not self._send(proto.MSG_CMD_RESET):
            res.success, res.message = False, "serial link down"
            return res
        result = self._wait_ack(proto.MSG_CMD_RESET)
        if result == proto.ACK_OK:
            res.success, res.message = True, "faults reset"
        elif result == proto.ACK_REJECTED:
            res.success, res.message = False, "rejected: physical E-stop still engaged"
        else:
            res.success, res.message = False, "no ACK from firmware"
        return res

    def _on_sw_estop(self, req: SetBool.Request, res: SetBool.Response):
        ok = self._send(proto.MSG_CMD_ESTOP, proto.pack_estop(req.data))
        res.success = ok
        res.message = "software E-stop %s sent" % ("ASSERT" if req.data else "clear-request") \
            if ok else "serial link down"
        return res

    def destroy_node(self):
        self._stop.set()
        self._close_serial()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = BaseBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

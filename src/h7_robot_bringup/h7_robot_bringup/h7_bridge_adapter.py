"""One H7 serial owner for ROS task leases and the existing operator UI."""
import json
import time

from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rcl_interfaces.msg import ParameterDescriptor
from interfaces.msg import ActuatorCommand, ControlState
from interfaces.srv import AcquireControl, ReleaseControl
from std_srvs.srv import Trigger
from std_msgs.msg import String, UInt64

from .h7_control import Command, ControlLease
from .operator_gateway.manual import ManualDrive
from .ros_support import stamp_ns


class H7BridgeAdapter(Node):
    # The fleet node supplies its surface session and transport.
    boat_type: type
    link_type: type
    under_type = None
    action_type = None

    def __init__(self, **kwargs):
        super().__init__("pool_h7_bridge", **kwargs)
        defaults = dict(serial_enabled=False, output_enabled=False, brush_supported=True,
                        low_speed_percent=20,
                        serial_port="/dev/serial/by-path/platform-3610000.usb-usb-0:2.4:1.0-port0",
                        baud=115200, ui_enabled=True,
                        start_under=False, under_config="")
        for name, value in defaults.items():
            self.declare_parameter(name, value, ParameterDescriptor(read_only=True))
        self.p = {name: self.get_parameter(name).value for name in defaults}
        if self.p["serial_enabled"] and self.get_parameter("use_sim_time").value:
            raise ValueError("hardware bridge cannot use simulated time")
        self.boat = self.boat_type(self.p["brush_supported"], self.p["low_speed_percent"])
        self.core = ControlLease(self.boat, self.p["output_enabled"])
        self.manual = {"surface": ManualDrive(self.boat)}
        self.link = None
        self.action_bridge = None
        self.under_gateway = None
        self.mapping_edge_pub = self.create_publisher(UInt64, '/pool_cleaning/hardware/ch12_mapping_edge', 1)
        if self.p["start_under"]:
            from under_bridge.config import load, default_path
            from under_bridge.runtime import Gateway
            config = load(self.p["under_config"] or default_path())
            # start_under enables a logical device on the surface-owned bus.
            config['h7']['enabled'] = bool(self.p['serial_enabled'])
            self.under_gateway = Gateway(config, shared=True, model=self.under_type() if self.under_type else None)
            self.manual["underwater"] = ManualDrive(self.under_gateway.under, underwater=True)
            self.under_pub = self.create_publisher(String, '/under/status', 5)
            self.under_sub = self.create_subscription(String, '/under/command', self._under_command, 10)
            self.under_stop_srv = self.create_service(Trigger, '/under/stop', self._under_stop)
            self.under_pending = []
            self.under_stop_pending = False
        if self.p['ui_enabled']:
            self.operator_sub = self.create_subscription(String, '/operator/manual_input', self._operator_input, 10)
            self.operator_pub = self.create_publisher(String, '/operator/board_state', 1)
        if self.p["serial_enabled"]:
            import serial
            self.link = self.link_type(dict(port=self.p["serial_port"], baud=self.p["baud"]),
                                   self.boat, serial.Serial,
                                   under=self.under_gateway.under if self.under_gateway else None)
            self.link.before_reply = self._before_reply
        self.state_pub = self.create_publisher(ControlState, "/pool_cleaning/hardware/control_state", 5)
        self.acquire_srv = self.create_service(AcquireControl, "/pool_cleaning/hardware/acquire_control", self._acquire)
        self.release_srv = self.create_service(ReleaseControl, "/pool_cleaning/hardware/release_control", self._release)
        self.command_sub = self.create_subscription(ActuatorCommand, "/pool_cleaning/hardware/actuator_command",
            self._command, QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.stop_srv = self.create_service(Trigger, "/pool_cleaning/hardware/safe_stop", self._safe_stop)
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(.005, self._tick, clock=steady)
        self.next_state = self.next_ui = 0.
        self.ui_ack_times = None
        if self.under_gateway and self.action_type:
            self.action_bridge = self.action_type(self)

    def _under_command(self, message):
        from under_bridge.runtime import decode_control
        try:
            data = decode_control(message.data.encode())
            if (self.under_gateway.router.is_stop(data)
                    and data.get('command_source', 'ros') == 'ros'):
                self.under_stop_pending = True
            elif len(self.under_pending) < 64:
                self.under_pending.append(data)
        except (ValueError, UnicodeError, RecursionError) as error:
            self.under_gateway.router.error = str(error)

    def _under_stop(self, request, response):
        if self.action_bridge:
            self.action_bridge.cancel("水下停止请求", time.monotonic())
        self.under_pending.clear()
        self.under_stop_pending = True
        response.success = self.under_gateway.under.source != 'RC'
        response.message = ('Stop requested; inspect command acknowledgement' if response.success
                            else 'RC owns motors; ordinary stop does not override handheld control')
        return response

    def _before_reply(self, now):
        # Evaluate leases after observing RC/epoch changes, immediately before TX.
        self._expire_manual(now)
        self.core.tick(now, self.get_clock().now().nanoseconds)
        if self.under_gateway:
            self.under_gateway.router.tick(now)
        if self.action_bridge:
            self.action_bridge.before_reply(now)

    def _acquire(self, request, response):
        response.token, response.message = self.core.acquire(request.owner, time.monotonic())
        response.success = bool(response.token)
        response.epoch = self.boat.epoch or 0
        response.first_command_timeout_ms = round(self.core.first_command_timeout * 1000)
        response.max_command_ttl_ms = round(self.core.ttl * 1000)
        self.state_pub.publish(self._state(time.monotonic()))
        return response

    def _release(self, request, response):
        response.success = self.core.release(request.token, time.monotonic())
        response.message = "released" if response.success else "token is not the current owner"
        return response

    def _command(self, msg):
        cmd = Command(msg.token, msg.sequence, stamp_ns(msg.computed_at), stamp_ns(msg.valid_until),
                      msg.direction, msg.speed_percent, msg.mode, msg.brush_enabled, msg.brush_percent,
                      msg.thrust_enabled, msg.thrust_percent, stamp_ns(msg.direction_until))
        self.core.accept(cmd, time.monotonic(), self.get_clock().now().nanoseconds)

    def _safe_stop(self, request, response):
        now = time.monotonic()
        self.core.stop(now, "ROS safe stop")
        self.boat.stop(now, "ROS safe stop")
        response.success, response.message = True, "outputs requested neutral; inspect matching 485 command acknowledgement"
        return response

    def _manual_block(self, device):
        if not self.p["output_enabled"]:
            return "硬件输出已关闭"
        if device == "surface" and self.core.token:
            return "自动任务占用水面控制权"
        if device == "underwater" and self.action_bridge and self.action_bridge.occupied:
            return "水下跟随正在运行"
        if device == "underwater" and self.under_gateway.router.owner == "ros":
            return "ROS 占用水下控制权"
        return ""

    def _expire_manual(self, now):
        for device, drive in self.manual.items():
            drive.tick(now, self._manual_block(device))

    def _operator_input(self, message):
        try:
            data = json.loads(message.data)
            device = data["device"]
            now = time.monotonic()
            self.manual[device].input(data, now, self._manual_block(device))
        except (ValueError, KeyError, TypeError) as error:
            self.get_logger().warning(f"Invalid operator input: {error}")

    def _state(self, now):
        b, c = self.boat, self.core
        f = b.feedback or {}
        m = ControlState()
        m.stamp = self.get_clock().now().to_msg()
        m.connected = b.opened and b.last_ctrl_at is not None and 0 <= now-b.last_ctrl_at < b.feedback_timeout
        m.connection_id, m.epoch = b.session, b.epoch or 0
        m.source, m.armed, m.result = f.get("source", ""), bool(f.get("armed", False)), f.get("result", "UNKNOWN")
        m.ctrl_age_sec = now-b.last_ctrl_at if b.last_ctrl_at is not None else 1e6
        m.ack_age_sec = now-b.last_ack_at if b.last_ack_at is not None else 1e6
        m.allow_fifth_thruster = self.p["output_enabled"]
        m.brush_supported = b.brush_supported
        m.motion_authorized, m.owner = bool(c.token), c.owner
        m.state = "ACTIVE" if c.token else ("READY" if c.ready(now) else "NOT_READY")
        m.reason = c.reason if c.token else b.error or c.reason
        return m

    def _tick(self):
        now = time.monotonic()
        if self.p["serial_enabled"] and self.get_parameter("use_sim_time").value:
            self.core.stop(now, "simulated clock enabled during hardware operation")
            self.boat.stop(now, "simulated clock enabled during hardware operation")
            if self.link:
                self.link.close("simulated clock enabled")
            return
        if self.under_gateway:
            if self.under_stop_pending and self.action_bridge:
                self.action_bridge.cancel('ROS stop', now)
            if self.under_stop_pending:
                self.under_gateway.router.stop(now, 'ROS stop')
            else:
                self.under_gateway.router.handle_batch(self.under_pending, now, source='ros')
            self.under_pending.clear()
            self.under_stop_pending = False
            self.under_gateway.step(now)
        self._expire_manual(now)
        if self.link:
            self.link.step(now)  # _before_reply checks the lease before writing.
            sample_at = self.link.mapping_switch.take_edge()
            if sample_at is not None:
                self.mapping_edge_pub.publish(UInt64(data=int(sample_at * 1e9)))
        now = time.monotonic()
        self.core.tick(now, self.get_clock().now().nanoseconds)
        if self.action_bridge:
            self.action_bridge.tick(now)
        if now >= self.next_state:
            self.state_pub.publish(self._state(now))
            if self.under_gateway:
                self.under_pub.publish(String(data=json.dumps(self.under_gateway.snapshot(now), allow_nan=False)))
            self.next_state = now+.05
        if self.p['ui_enabled']:
            ack_times = (self.boat.last_ack_at,
                         self.under_gateway.under.last_ack_at if self.under_gateway else None)
            if now < self.next_ui and ack_times == self.ui_ack_times:
                return
            states = {device: drive.state(now, self._manual_block(device)) for device, drive in self.manual.items()}
            if self.link:
                rc = self.link.rc_snapshot(now)
                if rc:
                    states['surface'].update(rc_valid=rc['valid'], rc_flags=rc['flags'], rc_channels=rc['raw'],
                        rc_sequence=rc['sequence'], rc_age_sec=rc['age_ms']/1000)
            self.operator_pub.publish(String(data=json.dumps(dict(at=now, devices=states), allow_nan=False)))
            self.ui_ack_times = ack_times
            self.next_ui = now + .05

    def destroy_node(self):
        now = time.monotonic()
        if self.action_bridge:
            self.action_bridge.cancel("桥已关闭", now)
        self.core.stop(now, "bridge shutdown")
        self.boat.stop(now, "bridge shutdown")
        if self.under_gateway:
            self.under_gateway.router.stop(now, "bridge shutdown")
        # Bounded neutral handshake; firmware's 300 ms watchdog also remains active.
        deadline = now+.4
        while self.link and self.link.port and (not self.boat.stop_confirmed or
                (self.under_gateway and self.under_gateway.under.source != 'RC'
                 and not self.under_gateway.under.stop_confirmed)) and time.monotonic() < deadline:
            self.link.step(time.monotonic())
            time.sleep(.005)
        if self.link:
            self.link.close("bridge shutdown")
        if self.under_gateway:
            self.under_gateway.close()
        return super().destroy_node()

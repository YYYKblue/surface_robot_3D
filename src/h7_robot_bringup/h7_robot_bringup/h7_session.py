"""Existing operator intent with shared 0x41 per-device authority and acknowledgements."""
from h7_bus_bridge.protocol import DIRECTIONS, MODES
from h7_bus_bridge.session import BusSession
from collections import deque
import secrets

from h7_bus_bridge.validation import integer


class H7Session(BusSession):
    bus_node = 1
    neutral_hold = 0.3

    def __init__(self, brush_supported=True, low_speed_percent=20):
        integer(low_speed_percent, 0, 100)
        if type(brush_supported) is not bool:
            raise ValueError("brush_supported must be boolean")
        self.low_speed_percent = low_speed_percent
        self.brush_supported = brush_supported
        self.opened = self.ready = False
        self.opened_at = 0.0
        self.last_ctrl_at = None
        self.feedback = None
        self.source = self.epoch = None
        self.next_sequence = 0
        self.sent_frames = deque(maxlen=128)
        self.last_ack_sequence = self.last_ack_at = self.first_sent_at = None
        self.handshake_started_at = None
        self.feedback_lost = False
        self.mode = "four_thruster"
        self.speed = low_speed_percent
        self.direction = "stop"
        self.thrust_requested = 0
        self.brush_requested = 0
        self.brush_on = False
        self.cruise = self.manual_active = False
        self.last_drive_at = None
        self.session = secrets.token_hex(16)
        self.error = "not connected"
        self.bad_lines = 0
        self.tx_frames = 0
        self.last_tx_at = None
        self.max_tx_gap = 0.0

    def _synchronize(self, reason):
        self.autonomous_lease_active = False
        # A local token also rejects UI messages queued before takeover/recovery.
        self.session = secrets.token_hex(16)
        self.ready = self.cruise = self.manual_active = False
        self.direction = "stop"
        self.thrust_requested = 0
        self.brush_requested = 0
        self.brush_on = False
        self.last_drive_at = None
        if self.feedback:
            self.feedback["neutral_confirmed"] = False
            self.feedback.pop("acknowledged_target", None)
        self.sent_frames.clear()
        self.last_ack_sequence = self.last_ack_at = self.first_sent_at = None
        self.handshake_started_at = None
        self.last_tx_at = None
        self.error = reason

    def stop(self, now, reason="operator stop"):
        self._synchronize(reason)

    def command(self, data, now):
        if data.get("command") == "stop":
            self.stop(now)
            return
        if not self.ready:
            raise ValueError("boat not ready; neutral handshake required")
        if data.get("control_session") != self.session:
            raise ValueError("stale F1 control session; old actions discarded")
        allowed = {"target", "command_source", "control_session", "direction", "drive_mode",
                   "speed_percent", "thrust_percent", "brush_on", "brush_percent", "cruise"}
        if set(data) - allowed:
            raise ValueError("unsupported surface command; use direction, mode and percentages")
        motion = any(key in data for key in ("direction", "drive_mode", "speed_percent"))
        brush = any(key in data for key in ("brush_on", "brush_percent"))
        families = int(motion) + int(brush) + sum(key in data for key in ("thrust_percent", "cruise"))
        if families != 1:
            raise ValueError("send one F1 control group per message")
        if motion:
            direction = data.get("direction", self.direction)
            mode = data.get("drive_mode", self.mode)
            speed = data.get("speed_percent", self.speed)
            if not isinstance(direction, str) or direction not in DIRECTIONS:
                raise ValueError("unsupported F1 direction")
            if not isinstance(mode, str) or mode not in MODES:
                raise ValueError("unsupported F1 wheel mode")
            integer(speed, 0, 100)
            self.direction, self.mode, self.speed = direction, mode, speed
            if "direction" in data:
                self.cruise = False
                self.manual_active = direction != "stop"
                self.last_drive_at = now
        elif brush:
            if not self.brush_supported:
                raise ValueError("brush control disabled by bridge configuration")
            value = integer(data.get("brush_percent", self.brush_requested), -100, 100)
            enabled = data.get("brush_on", bool(value))
            if type(enabled) is not bool:
                raise ValueError("brush_on must be boolean")
            if enabled and self.feedback is not None and not self.feedback.get("motor_ready", False):
                raise ValueError("paired brushes: wait 2 seconds after board boot")
            self.brush_on = enabled
            self.brush_requested = value if enabled else 0
        elif "thrust_percent" in data:
            value = integer(data["thrust_percent"], -100, 100)
            boot_ms = 2000
            if value and self.feedback is not None and not self.feedback.get("motor_ready", False):
                raise ValueError(f"fifth thruster: wait {boot_ms // 1000} seconds after board boot")
            self.thrust_requested = value
        else:
            if type(data["cruise"]) is not bool:
                raise ValueError("cruise must be boolean")
            self.cruise = data["cruise"]
            self.direction = "forward" if self.cruise else "stop"
            self.manual_active = False
        self.error = ""

    def snapshot(self, now):
        age = None if self.last_ctrl_at is None else max(0, now - self.last_ctrl_at)
        fresh = self.opened and age is not None and age < self.feedback_timeout
        feedback = dict(self.feedback or {})
        feedback.pop("kind", None)
        feedback['sensors'] = self.sensors.snapshot(now) if fresh and self.sensors else {}
        feedback.update(session=self.session, ready=bool(self.ready and fresh),
                        tx_frames=self.tx_frames, max_tx_gap_sec=round(self.max_tx_gap, 4),
                        ack_age_sec=None if self.last_ack_at is None else round(now - self.last_ack_at, 3),
                        feedback_fresh=bool(fresh), feedback_age_sec=None if age is None else round(age, 3),
                        requested={"direction": self.direction, "drive_mode": self.mode,
                                   "speed_percent": self.speed,
                                   "thrust_percent": self.thrust_requested, "cruise": self.cruise,
                                   "brush_on": self.brush_on, "brush_percent": self.brush_requested})
        return {"type": "status", "serial_open": self.opened, "serial_connected": bool(fresh),
                "boat_hardware": {"board": "H7",
                                  "transport": "RS485",
                                  "brush_supported": self.brush_supported,
                                  "esc_init_ms": 2000,
                                  "protocol_version": self.protocol_version, "ramp_ms": 300,
                                  "brush_channels": 2, "brush_shared_control": True,
                                  "brush_reverse_ms": 1000,
                                  "pwm_feedback": "unavailable", "ramp_source": "firmware"},
                "manual_controls_locked": not (self.ready and fresh), "control_error": self.error,
                "f1_control": feedback,
                "bad_serial_lines": self.bad_lines}

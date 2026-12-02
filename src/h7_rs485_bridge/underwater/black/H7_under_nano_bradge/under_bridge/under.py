"""Underwater motion commands and feedback on the shared RS485 bus."""
from h7_bus_bridge.protocol import DIRECTIONS
from h7_bus_bridge.session import BusSession
from .session import Session
from h7_bus_bridge.validation import integer

MOTOR_PROFILE = "original_bldc"


class Under(BusSession, Session):
    bus_node = 2

    def __init__(self):
        super().__init__()
        self.sensors = None
        self.speed = 0
        self.error = "underwater RS485 not configured"

    def command(self, data, now):
        if data.get("command") == "stop":
            self.stop(now)
            return
        if not self.ready:
            raise ValueError("underwater H7 not ready; neutral handshake required")
        if data.get("control_session") != self.session:
            raise ValueError("stale underwater control session")
        allowed = {"target", "command_source", "control_session", "direction", "speed_percent"}
        if set(data) - allowed:
            raise ValueError("unsupported underwater command; use direction and speed_percent")
        if not any(k in data for k in ("direction", "speed_percent")):
            raise ValueError("send underwater direction or speed_percent")
        direction = data.get("direction", self.direction)
        speed = integer(data.get("speed_percent", self.speed), 0, 100)
        if not isinstance(direction, str) or direction not in DIRECTIONS:
            raise ValueError("unsupported underwater direction")
        self.direction, self.speed = direction, speed
        self.thrust_requested = speed if direction != "stop" else 0
        if "direction" in data:
            self.manual_active = direction != "stop"
            self.last_drive_at = now
        self.error = ""

    def snapshot(self, now):
        age = None if self.last_ctrl_at is None else max(0, now - self.last_ctrl_at)
        fresh = self.opened and age is not None and age < self.feedback_timeout
        state = dict(self.feedback or {})
        state.pop("kind", None)
        state['sensors'] = self.sensors.snapshot(now) if fresh and self.sensors else {}
        state.update(session=self.session, ready=bool(self.ready and fresh),
                     motor_profile=MOTOR_PROFILE, output_encoding="unavailable",
                     reverse_wait_ms=0, direction_zero_ms=1, ramp_ms=300,
                     feedback_fresh=bool(fresh), serial_open=self.opened,
                     feedback_age_sec=age, error=self.error,
                     requested={"direction": self.direction, "speed_percent": self.speed,
                                "top_percent": self.thrust_requested})
        return state

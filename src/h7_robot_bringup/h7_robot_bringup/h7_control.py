"""Atomic, expiring autonomous commands layered on the existing H7 session."""
from dataclasses import dataclass
import math
import secrets


@dataclass(frozen=True)
class Command:
    token: str
    sequence: int
    computed_ns: int
    deadline_ns: int
    direction: int
    speed_percent: int
    mode: int
    brush_enabled: bool
    brush_percent: float
    thrust_enabled: bool
    thrust_percent: float
    direction_until_ns: int = 0


class ControlLease:
    ttl = .15
    # The first command waits on a ROS service round trip while outputs stay
    # neutral. This is separate from the much shorter moving-command deadline.
    first_command_timeout = 1.0

    def __init__(self, boat, output_enabled=False):
        self.boat, self.output_enabled = boat, output_enabled
        self.token = self.owner = self.connection = ""
        self.epoch = 0
        self.sequence = -1
        self.expires = 0.
        self.startup_until = 0.
        self.direction_expires = None
        self.reason = "no task lease"
        self.clock_pair = None

    def ready(self, now):
        b = self.boat
        return (b.opened and b.ready and b.last_ctrl_at is not None
                and (self.token or (0 <= now-b.last_ctrl_at < b.feedback_timeout and b.last_ack_at is not None
                                    and 0 <= now-b.last_ack_at < b.feedback_timeout))
                and b.feedback and b.feedback["armed"] and b.feedback["result"] == "OK")

    def acquire(self, owner, now):
        if self.token:
            return "", "control already owned"
        if not owner or len(owner) > 128:
            return "", "invalid owner"
        if not self.output_enabled:
            return "", "hardware output disabled"
        if not self.ready(now):
            return "", "fresh armed CTRL/ACK and neutral handshake required"
        b = self.boat
        if (b.direction != "stop" or b.thrust_requested or b.brush_requested or b.brush_on
                or b.cruise or not b._neutral_report(b.feedback)):
            return "", "operator outputs must be neutral before acquiring"
        self.token, self.owner = secrets.token_hex(16), owner
        b.autonomous_lease_active = True
        self.connection, self.epoch = b.session, b.epoch
        self.sequence, self.expires = -1, now+self.first_command_timeout
        self.startup_until = self.expires
        self.clock_pair = None
        self.reason = "waiting for first autonomous command"
        return self.token, "lease acquired"

    def stop(self, now, reason):
        held = bool(self.token)
        self.token = self.owner = self.connection = ""
        self.direction_expires = None
        self.expires = 0.
        self.reason = reason
        if held:
            self.boat.autonomous_lease_active = False
            self.boat.stop(now, reason)

    def release(self, token, now):
        if not token or token != self.token:
            return False
        self.stop(now, "task released control")
        return True

    def tick(self, now, unix_ns):
        if not self.token:
            return
        if self.clock_pair:
            old_mono, old_ros = self.clock_pair
            if now < old_mono or abs((unix_ns-old_ros)/1e9-(now-old_mono)) > .05:
                self.stop(now, "control clock discontinuity")
                return
        self.clock_pair = now, unix_ns
        if not self.ready(now):
            b = self.boat
            # stop() resets the session, including the ACK timestamp and its error.
            reason = b.error if not b.ready else ""
            if not reason:
                ctrl = "missing" if b.last_ctrl_at is None else f"{now-b.last_ctrl_at:.3f}s"
                ack = "missing" if b.last_ack_at is None else f"{now-b.last_ack_at:.3f}s"
                reason = f"H7 feedback unavailable: CTRL={ctrl}, ACK={ack}"
            self.stop(now, reason)
        elif self.boat.session != self.connection or self.boat.epoch != self.epoch:
            self.stop(now, "H7 control session or board epoch changed")
        elif now >= self.expires:
            self.stop(now, "autonomous command expired")
        elif self.direction_expires is not None and now >= self.direction_expires:
            self.boat.direction = "stop"
            self.direction_expires = None

    def accept(self, cmd, now, unix_ns):
        self.tick(now, unix_ns)
        if not self.token or cmd.token != self.token or cmd.sequence <= self.sequence:
            return False
        b = self.boat
        values = (cmd.brush_percent, cmd.thrust_percent)
        valid = (all(type(v) in (float, int) and math.isfinite(v) for v in values)
                 and type(cmd.sequence) is int and cmd.sequence >= 0
                 and cmd.direction in (0, 1, 2, 3, 4) and cmd.mode in (0, 1, 2)
                 and type(cmd.speed_percent) is int and 0 <= cmd.speed_percent <= 100
                 and type(cmd.brush_enabled) is bool and type(cmd.thrust_enabled) is bool
                 and (b.brush_supported or (not cmd.brush_enabled and cmd.brush_percent == 0))
                 and abs(cmd.brush_percent) <= 100 and abs(cmd.thrust_percent) <= 30
                 and (cmd.brush_enabled or cmd.brush_percent == 0)
                 and (cmd.thrust_enabled or cmd.thrust_percent == 0)
                 and 0 <= unix_ns-cmd.computed_ns <= 150_000_000
                 and 0 < cmd.deadline_ns-cmd.computed_ns <= 150_000_000
                 and cmd.deadline_ns > unix_ns
                 and (cmd.direction_until_ns == 0
                      or cmd.computed_ns <= cmd.direction_until_ns <= cmd.deadline_ns))
        if not valid:
            self.stop(now, "invalid or expired autonomous command")
            return False
        direction = ("stop", "forward", "reverse", "left", "right")[cmd.direction]
        if cmd.direction_until_ns and unix_ns >= cmd.direction_until_ns:
            direction = "stop"
        # No partial updates: all requested actuators are replaced together.
        b.direction = direction
        b.mode = ("front_two_wheel", "four_thruster", "rear_two_wheel")[cmd.mode]
        b.speed = cmd.speed_percent
        b.brush_requested = int(round(cmd.brush_percent)) if cmd.brush_enabled else 0
        b.brush_on = cmd.brush_enabled
        b.thrust_requested = int(round(cmd.thrust_percent)) if cmd.thrust_enabled else 0
        b.cruise = b.manual_active = False
        b.last_drive_at = None
        self.expires = now+(cmd.deadline_ns-unix_ns)/1e9
        # Neutral messages during startup keep the outputs stopped. Do not let
        # the first such message shorten the original neutral acquisition window.
        if b.direction != "stop" or b.brush_requested or b.thrust_requested:
            self.startup_until = 0.
        self.expires = max(self.expires, self.startup_until)
        self.direction_expires = (None if not cmd.direction_until_ns else
                                  now+max(0, cmd.direction_until_ns-unix_ns)/1e9)
        self.sequence, self.reason = cmd.sequence, "autonomous command accepted"
        return True

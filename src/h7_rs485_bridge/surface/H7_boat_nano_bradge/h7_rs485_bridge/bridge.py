"""V4 Nano surface session and shared RS485 master discovery."""
import math

from h7_bus_bridge.protocol import PollImu, newer
from h7_bus_bridge.transport import PollClock, SerialLink
from h7_robot_bringup.h7_session import H7Session
from . import protocol


def accepted_command(model, now, max_age=.3, command_age=None):
    """Latest accepted V4 target from this device session, not measured motion."""
    event = model.feedback
    if (not model.ready or not event or event.get('protocol_version') != protocol.VERSION
            or event['result'] != 'OK' or model.source == 'RC'
            or not event['armed'] or not event['motor_ready'] or model.last_ctrl_at is None
            or not 0 <= now-model.last_ctrl_at < max_age):
        return None
    command_age = max_age if command_age is None else command_age
    return next(((cmd, at) for cmd, at in reversed(model.sent_frames)
                 if (cmd.boot, cmd.epoch, cmd.sequence) ==
                 (model.bus_boot, model.epoch, event['ack_seq'])
                 and cmd.enabled and 0 <= now-at < command_age), None)


class V4Session:
    protocol_version = protocol.VERSION
    bus_capability = 'shared_rs485_v4'
    feedback_timeout = .4
    retain_task_on_timeout = False

    def receive_sensors(self, frame, now, backlog_ms):
        self.sensors = PollImu(frame, now, node=self.bus_node, backlog_ms=backlog_ms, under_offset=44)


class Surface(V4Session, H7Session):
    pass


class FleetLink(SerialLink):
    stream_type = protocol.Stream
    encode = staticmethod(protocol.encode)
    telemetry = staticmethod(protocol.telemetry)
    rc_type = protocol.RcSample
    feedback_timeout = .4
    slot_deadline = .075
    # V4 replies end in a fixed, unused 24-byte field for both models.
    command_padding = bytes(24)
    under_reply_ms = math.ceil(66 * 10000 / 115200)

    def open(self, now):
        self.primary_at = -math.inf
        self.primary_boot = 0
        self.primary_seq = None
        super().open(now)

    def accept_traffic(self, frame, now):
        if frame.src == 1 and frame.type in (1, 3, 7):
            same_master = self.primary_boot == frame.boot
            if self.primary_boot and not same_master and not newer(frame.boot, self.primary_boot):
                return False
            # A claim echoes the underwater grant. Normal surface polls share a sequence.
            if frame.type != 7 and same_master and self.primary_seq is not None and not newer(frame.seq, self.primary_seq):
                return False
            if frame.type == 3:
                try:
                    protocol.telemetry(frame)
                except ValueError:
                    return False
            if not same_master:
                self.primary_seq = None
            if frame.type != 7:
                self.primary_seq = frame.seq
            self.primary_at, self.primary_boot = now, frame.boot
            if self.master == 2:
                self._invalidate('surface master returned')
                self.master = None
        elif frame.type == 5:
            if now - self.primary_at < 1:
                return False
            clock = self.polls[2]
            # A replacement robot may have a lower local flash boot counter.
            if clock.at is None and self.last_rx is not None and now - self.last_rx >= .4:
                self.polls[2] = PollClock()
        return True

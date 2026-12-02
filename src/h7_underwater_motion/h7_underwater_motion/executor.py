"""One action at a time: timed forward, optional IMU turn, acknowledged stop."""
from dataclasses import dataclass
import math

from .protocol import HEARTBEAT_TIMEOUT, TURNS


def wrap(angle):
    return (angle + 180) % 360 - 180


@dataclass(frozen=True)
class Feedback:
    identity: tuple
    yaw: float
    imu_seq: int
    direction: int
    speed: int
    sent: float


class Executor:
    def __init__(self):
        self.command = None
        self.phase, self.reason = 'IDLE', ''
        self.output = (0, 0)
        self.elapsed = 0.
        self.heading = self.target = None

    @property
    def active(self):
        return self.phase not in ('IDLE', 'DONE', 'FAULT', 'CANCELLED')

    def submit(self, command, now, feedback):
        old = self.command
        if old and (command.session, command.command_id) == (old.session, old.command_id):
            if command != old:
                raise ValueError('command_id already used with different parameters')
            return 'DUPLICATE'  # Never restart, re-time or renew a duplicate command.
        if self.active:
            raise ValueError('BUSY: wait for DONE before submitting the next command')
        if old and command.session == old.session and command.command_id <= old.command_id:
            raise ValueError('old command_id')
        if not feedback or feedback.direction != 0 or not math.isfinite(feedback.yaw):
            raise ValueError('fresh underwater IMU and neutral ACK required')
        self.command, self.identity = command, feedback.identity
        self.heading = wrap(feedback.yaw)
        self.forward_limit = command.forward_ms
        if command.turn == 'HEADING':
            self.target = command.target_yaw_deg
        else:
            self.target = wrap(self.heading + TURNS[command.turn]) if command.turn != 'NONE' else None
        self.elapsed, self.previous_forward = 0., False
        self.last_tick, self.last_progress = now, now
        self.deadline, self.heartbeat_seq = now + HEARTBEAT_TIMEOUT, 0
        self.reason = ''
        self.enter('FORWARD' if command.forward_ms else 'STOP_BEFORE_TURN', now)
        return 'ACCEPTED'

    def heartbeat(self, command_id, sequence, now, forward_ms=None):
        if not self.active or command_id != self.command.command_id:
            raise ValueError('no matching active command')
        if sequence <= self.heartbeat_seq:
            raise ValueError('old heartbeat sequence')
        if now >= self.deadline:
            raise ValueError('heartbeat expired; command cannot resume')
        if forward_ms is not None and self.phase == 'FORWARD':
            if self.command.turn != 'NONE' or forward_ms < self.forward_limit:
                raise ValueError('invalid forward time extension')
            self.forward_limit = forward_ms
        self.heartbeat_seq, self.deadline = sequence, now + HEARTBEAT_TIMEOUT

    def cancel(self, reason, *, fault=False):
        self.phase, self.reason = ('FAULT' if fault else 'CANCELLED'), reason
        self.output = (0, 0)

    def enter(self, phase, now):
        self.phase, self.entered = phase, now
        self.output = (0, 0)
        self.stable_at, self.samples, self.stable_seq = None, 0, None

    def tick(self, now, feedback):
        self.output = (0, 0)
        if not self.active:
            return self.output
        dt, self.last_tick = now-self.last_tick, now
        if not 0 <= dt <= .25:
            self.cancel('executor scheduling gap', fault=True)
        elif now >= self.deadline:
            self.cancel('heartbeat expired', fault=True)
        elif not feedback or feedback.identity != self.identity or not math.isfinite(feedback.yaw):
            self.cancel('underwater control, ACK, IMU or session lost', fault=True)
        else:
            self.advance(now, dt, feedback)
        return self.output

    def advance(self, now, dt, f):
        cmd = self.command
        stopped = f.direction == 0 and f.sent >= self.entered
        if self.phase == 'FORWARD':
            forward = f.direction == 1 and f.speed == cmd.forward_speed_percent
            if forward and self.previous_forward:
                self.elapsed = min(self.forward_limit, self.elapsed + dt*1000)
                self.last_progress = now
            self.previous_forward = forward
            if self.elapsed >= self.forward_limit:
                self.enter('STOP_BEFORE_TURN' if self.target is not None else 'STOPPING', now)
            elif now-self.last_progress >= 2:
                self.cancel('forward command not acknowledged', fault=True)
            else:
                self.output = (1, cmd.forward_speed_percent)
        elif self.phase in ('STOP_BEFORE_TURN', 'STOPPING'):
            if stopped:
                if self.phase == 'STOPPING':
                    self.enter('DONE', now)
                else:
                    self.turn_started = self.turn_progress = now
                    self.best_error = abs(wrap(self.target-f.yaw))
                    self.enter('TURNING', now)
            elif now-self.entered >= 2:
                self.cancel('stop command not acknowledged', fault=True)
        elif self.phase in ('TURNING', 'VERIFY_TURN'):
            error = wrap(self.target-f.yaw)
            if now-self.turn_started >= 30:
                self.cancel('turn timeout', fault=True)
            elif abs(error) <= 3:
                if self.phase != 'VERIFY_TURN':
                    self.enter('VERIFY_TURN', now)
                elif not stopped:
                    self.stable_at = None
                else:
                    if self.stable_at is None:
                        self.stable_at, self.stable_seq, self.samples = now, f.imu_seq, 0
                    if f.imu_seq != self.stable_seq:
                        self.samples += 1
                        self.stable_seq = f.imu_seq
                    if now-self.stable_at >= .4 and self.samples >= 3:
                        self.enter('DONE', now)
            else:
                if self.phase == 'VERIFY_TURN' or self.best_error-abs(error) >= 1:
                    self.best_error, self.turn_progress = abs(error), now
                if now-self.turn_progress >= 5:
                    self.cancel('turn did not converge', fault=True)
                else:
                    self.phase = 'TURNING'
                    self.output = (3 if error > 0 else 4, cmd.turn_speed_percent)

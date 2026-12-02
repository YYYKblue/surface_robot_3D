"""Distance credits and corner rendezvous for one surface coverage run."""
import math

from h7_underwater_motion.executor import wrap


def fresh(status, now):
    stamp = status.get('at')
    return type(stamp) in (float, int) and 0 <= now-stamp < .3


def available(status, now):
    return (status.get('coverage_follow_v1') and fresh(status, now)
            and status.get('ready') and status.get('feedback_fresh') and status.get('imu_valid') and status.get('session')
            and type(status.get('yaw_deg')) in (float, int) and math.isfinite(status['yaw_deg']))


class PairedRun:
    def __init__(self, status, now, run, surface_yaw, send):
        if not available(status, now):
            raise ValueError('水下未就绪，请检查机型、IMU、停车确认及水下桥版本')
        self.session = status['session']
        self.owner = 'coverage/' + run
        self.send = send
        self.yaw_offset = status['yaw_deg'] - math.degrees(surface_yaw)
        self.heading = surface_yaw
        self.leg = None
        self.furthest = 0.
        self.distance = 0.
        self.completed_ms = 0
        self.command = None
        self.next_heartbeat = 0.
        self.sequence = 0
        self.sent_at = 0.
        self.waiting = False
        self.surface_forward = False

    def progress(self, leg, xy):
        # Projection and high-water mark ignore lateral corrections and retracing.
        along = sum((v-a)*d for v, a, d in zip(xy, leg.start, (math.cos(leg.yaw), math.sin(leg.yaw))))
        along = min(math.dist(leg.start, leg.end), max(0., along))
        if self.leg is not leg:
            self.leg = leg
            self.furthest = along
        elif along > self.furthest:
            if self.surface_forward:
                self.distance += along - self.furthest
            self.furthest = along

    @property
    def earned_ms(self):
        return math.floor(self.distance * 10 + 1e-8) * 1000

    def emit(self, now, op, **fields):
        data = dict(version=1, op=op, session=self.session, command_id=self.command, **fields)
        self.send(dict(owner=self.owner, at=now, command=data))

    def stop(self, now):
        if self.command is not None:
            self.emit(now, 'stop')

    def step(self, status, now, desired_yaw):
        """Return whether surface may advance; None yaw drains the final leg."""
        if (not fresh(status, now) or status.get('session') != self.session
                or not status.get('feedback_fresh') or not status.get('imu_valid')):
            raise ValueError('水下状态过期、会话变化或 IMU 无效')
        debt = self.earned_ms - self.completed_ms
        turn = desired_yaw is not None and abs(wrap(math.degrees(desired_yaw-self.heading))) > 3.
        self.waiting = bool(turn or desired_yaw is None)
        if self.command is not None:
            matched = (status.get('owner') == self.owner and status.get('command_id') == self.command
                       and status.get('command_session') == self.session)
            phase = status.get('phase')
            if not matched:
                result = status.get('result') or {}
                if ((result.get('owner') == self.owner and result.get('command_id') == self.command
                     and result.get('code') == 'REJECTED') or now-self.sent_at >= .6):
                    raise ValueError('水下动作未获确认：'+str(result.get('message', '超时')))
                return not self.waiting
            if phase in ('CANCELLED', 'FAULT'):
                raise ValueError('水下动作终止：'+str(status.get('reason', phase)))
            if phase != 'DONE':
                if now >= self.next_heartbeat:
                    self.sequence += 1
                    fields = {}
                    if phase == 'FORWARD':
                        fields['forward_ms'] = min(debt, 3600000)
                    self.emit(now, 'heartbeat', sequence=self.sequence, **fields)
                    self.next_heartbeat = now+.15
                return not self.waiting
            self.completed_ms += status['elapsed_ms']
            debt = self.earned_ms-self.completed_ms
            self.command = None

        if not status.get('ready'):
            raise ValueError('水下控制权或停车确认已失效')
        if debt >= 1000 or turn:
            self.command = status['next_command_id']
            self.sent_at, self.next_heartbeat, self.sequence = now, now, 0
            fields = dict(turn='NONE', forward_ms=min(debt, 3600000))
            if debt == 0:
                self.heading = desired_yaw
                fields.update(turn='HEADING', target_yaw_deg=wrap(self.yaw_offset+math.degrees(desired_yaw)))
                self.waiting = False  # both start the turn in this control cycle
            self.emit(now, 'execute', forward_speed_percent=20, turn_speed_percent=15, **fields)
            return not self.waiting
        self.waiting = False
        return True

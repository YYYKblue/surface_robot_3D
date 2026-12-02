"""Manual WebSocket intent at the serial owner. Both timers use Nano CLOCK_MONOTONIC."""
import math

DIRECTIONS = {'FORWARD': 'forward', 'REVERSE': 'reverse', 'LEFT': 'left', 'RIGHT': 'right', 'STOP': 'stop'}
MODES = {'FRONT': 'front_two_wheel', 'BOTH': 'four_thruster', 'BACK': 'rear_two_wheel'}
TTL = .25


def percent(value, minimum=0):
    if type(value) is not int or not minimum <= value <= 100:
        raise ValueError('无效的输出百分比')
    return value


class ManualDrive:
    def __init__(self, board, underwater=False):
        self.board = board
        self.underwater = underwater
        self.owner = None
        self.session = None
        self.deadline = 0.

    def tick(self, now, blocked):
        if self.owner and (blocked or self.session != self.board.session):
            # The task, RC or replacement board already owns the actuators.
            self.owner = None
        elif self.owner and now >= self.deadline:
            self.release(now, 'WebSocket manual input expired')

    def release(self, now, reason):
        if self.owner and self.session == self.board.session:
            self.board.stop(now, reason)
        self.owner = None

    def state(self, now, blocked):
        board = self.board
        raw = board.feedback or {}
        ctrl = None if board.last_ctrl_at is None else max(0., now - board.last_ctrl_at)
        ack = None if board.last_ack_at is None else max(0., now - board.last_ack_at)
        fresh = bool(board.opened and ctrl is not None and ctrl < (.25 if self.underwater else .4))
        ready = bool(fresh and ack is not None and ack < .4 and board.ready and not blocked
                     and raw.get('protocol_version') == board.protocol_version
                     and raw.get('source') == 'NANO' and raw.get('armed') and raw.get('result') == 'OK')
        target = raw.get('acknowledged_target', {})
        return dict(connected=fresh, control_fresh=fresh, available=ready,
                    connection_id=board.session, epoch=board.epoch, owner=self.owner,
                    state=('ACTIVE' if self.owner else 'READY') if ready else 'NOT_READY',
                    source=raw.get('source'), armed=raw.get('armed', False), result=raw.get('result'),
                    firmware_protocol_version=raw.get('protocol_version'),
                    reason=blocked or board.error, report_age_sec=ctrl, ctrl_age_sec=ctrl, ack_age_sec=ack,
                    direction=target.get('direction', '—').upper(), speed_percent=target.get('speed_percent'),
                    allow_fifth_thruster=not bool(blocked), brush_supported=getattr(board, 'brush_supported', False),
                    model=raw.get('model'), ack_sequence=raw.get('ack_seq'), have_sequence=bool(target))

    def input(self, data, now, blocked):
        self.tick(now, blocked)
        client = data['client']
        if (not client or self.owner not in (None, client) or data['session'] != self.board.session
                or blocked or not math.isfinite(data['received']) or not 0 <= now-data['received'] < TTL):
            return
        if data['op'] == 'manual_stop':
            self.release(now, 'operator manual stop')
            return
        if data['op'] != 'manual_input' or not self.state(now, blocked)['available']:
            return
        direction = DIRECTIONS[data['direction']]
        speed = percent(data['speed_percent'])
        args = dict(control_session=self.board.session, direction=direction, speed_percent=speed)
        brush = thrust = 0
        if not self.underwater:
            args['drive_mode'] = MODES[data['mode']]
            for flag in ('brush_enabled', 'thrust_enabled'):
                if type(data[flag]) is not bool:
                    raise ValueError('无效的执行器开关')
            brush = percent(data['brush_percent'], -100) if data['brush_enabled'] else 0
            thrust = percent(data['thrust_percent'], -100) if data['thrust_enabled'] else 0
            if brush and not self.board.brush_supported:
                raise ValueError('滚刷未启用')
        active = bool((direction != 'stop' and speed) or brush or thrust)
        if not active and not self.owner:
            return
        self.owner, self.session = client, self.board.session
        self.deadline = data['received'] + TTL
        try:
            self.board.command(args, now)
            if not self.underwater:
                if self.board.brush_supported:
                    self.board.command(dict(control_session=self.session, brush_on=bool(brush), brush_percent=brush), now)
                self.board.command(dict(control_session=self.session, thrust_percent=thrust), now)
        except (ValueError, TypeError):
            self.release(now, 'invalid manual output')
            raise
        if not active:
            self.owner = None

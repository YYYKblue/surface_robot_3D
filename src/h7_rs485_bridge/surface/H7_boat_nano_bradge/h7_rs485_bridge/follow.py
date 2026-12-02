"""Single generic follow endpoint on the existing fleet serial owner."""
import json
import time

from std_msgs.msg import String
from h7_bus_bridge.protocol import DIRECTIONS
from h7_underwater_motion.protocol import VERSION, COMMAND_TOPIC, STATUS_TOPIC, parse
from h7_underwater_motion.executor import Executor, Feedback
from .bridge import accepted_command
from .protocol import VERSION as BUS_VERSION


class FollowBridge:
    def __init__(self, bridge):
        self.b, self.executor = bridge, Executor()
        self.result = None
        self.owner = None
        self.next_publish = 0.
        self.pub = bridge.create_publisher(String, STATUS_TOPIC, 5)
        self.sub = bridge.create_subscription(String, COMMAND_TOPIC, self.message, 10)
        router = bridge.under_gateway.router
        original = router.handle
        def handle(data, now, source='operator'):
            if self.occupied:
                if isinstance(data, dict) and data.get('heartbeat') is True:
                    return
                original(data, now, source)  # Validate before cancelling; no wire write here.
                self.cancel('manual underwater takeover', now)
                return  # New manual command/session required after takeover.
            return original(data, now, source)
        router.handle = handle

    @property
    def under(self):
        return self.b.under_gateway.under

    @property
    def occupied(self):
        return self.executor.active

    def blocked(self):
        drive = getattr(self.b, 'manual', {}).get('underwater')
        return bool(drive and drive.owner)

    def feedback(self, now):
        u, link = self.under, self.b.link
        # Direct-master polls are 160 ms apart: the previous ACK can refer to
        # a command ~320 ms old just before the next report. Keep report age
        # below 300 ms and the acknowledged command below the board's 400 ms lease.
        ack = accepted_command(u, now, max_age=.3, command_age=.4)
        if not link or not link.port or not ack or not u.sensors:
            return None
        imu = u.sensors.snapshot(now)['imu']
        if not imu['valid']:
            return None
        command, sent = ack
        return Feedback((u.session, u.bus_boot, u.epoch, u.model_id, link.host_boot, link.master),
                        imu['yaw_deg'], imu['sequence'], command.direction, command.speed, sent)

    def message(self, msg):
        now = time.monotonic()
        try:
            if len(msg.data) > 2048:
                raise ValueError('follow request too large')
            data = json.loads(msg.data)
        except (ValueError, TypeError, RecursionError) as exc:
            self.result = dict(command_id=None, code='REJECTED', message=str(exc))
            return
        self.dispatch(data, now)

    def dispatch(self, data, now):
        # Local Nano producers identify their stream outside the unchanged V1 request.
        if not isinstance(data, dict) or 'owner' not in data:
            self.receive(data, now)
            return
        owner = data.get('owner')
        try:
            if not isinstance(owner, str) or not 0 < len(owner) <= 128 or not now - .3 < data['at'] <= now:
                raise ValueError('invalid or expired local follow request')
            if owner.startswith('route/'):
                raise ValueError('unsupported action owner')
            self.receive(data['command'], now, owner)
        except (ValueError, KeyError, TypeError) as exc:
            self.result = dict(owner=owner if isinstance(owner, str) else None,
                               command_id=None, code='REJECTED', message=str(exc))

    def receive(self, data, now, owner=None):
        try:
            op, request = parse(data)
            if data['session'] != self.under.session:
                raise ValueError('STALE_SESSION: read current follow status')
            same_id = self.executor.command and (self.executor.command.session, self.executor.command.command_id) == (
                data['session'], data['command_id'])
            if (same_id or op != 'execute') and owner != self.owner:
                raise ValueError('command belongs to another follow client')
            if op == 'execute':
                if self.blocked():
                    raise ValueError('underwater control already owned')
                if not self.b.p['output_enabled'] or not self.b.link or not self.b.link.poll.ready:
                    raise ValueError('follow output disabled or waiting for stable V4 polls')
                if not self.executor.active and self.under.direction != 'stop':
                    raise ValueError('stop underwater manual movement before follow')
                code = self.executor.submit(request, now, self.feedback(now))
                if code == 'ACCEPTED':
                    self.owner = owner
                    router = self.b.under_gateway.router
                    router.owner = router.last_client = None
                    self.under.manual_active = False
                self.result = dict(owner=owner, command_id=data['command_id'], code=code, message=self.executor.phase)
            elif op == 'heartbeat':
                self.executor.heartbeat(data['command_id'], data['sequence'], now, data.get('forward_ms'))
            else:
                command = self.executor.command
                if not command or (command.session, command.command_id) != (data['session'], data['command_id']):
                    raise ValueError('no matching follow command to stop')
                self.cancel('explicit follow stop', now)
                self.result = dict(owner=owner, command_id=data['command_id'], code='STOPPED', message=self.executor.phase)
        except (ValueError, TypeError) as exc:
            command_id = data.get('command_id') if isinstance(data, dict) else None
            self.result = dict(owner=owner, command_id=command_id if type(command_id) is int else None,
                               code='REJECTED', message=str(exc))

    def cancel(self, reason, now):
        if self.executor.active:
            self.executor.cancel(reason)
            self.b.under_gateway.router.stop(now, reason)

    def before_reply(self, now):
        e = self.executor
        if not e.active:
            return
        if not self.b.p['output_enabled']:
            e.cancel('follow output disabled', fault=True)
        else:
            e.tick(now, self.feedback(now))
        u = self.under
        u.direction, u.speed = DIRECTIONS[e.output[0]], e.output[1]
        u.thrust_requested = e.output[1] if e.output[0] else 0
        if e.phase == 'FAULT':
            self.b.under_gateway.router.stop(now, e.reason)

    def snapshot(self, now):
        e, u = self.executor, self.under
        f, cmd = self.feedback(now), e.command
        same_session = cmd is not None and cmd.session == u.session
        imu = u.sensors.snapshot(now)['imu'] if u.sensors else {}
        neutral = bool(self.b.p['output_enabled'] and self.b.link and self.b.link.poll.ready
                       and f and f.direction == 0 and u.direction == 'stop' and not e.active and not self.blocked())
        surface = getattr(self.b, 'boat', None)
        surface_ack = accepted_command(surface, now) if surface else None
        return dict(owner=self.owner, coverage_follow_v1=True,
                    neutral_ready=neutral, feedback_fresh=bool(f),
                    surface_fresh=bool(surface_ack and self.b.link and self.b.link.master == 1),
                    surface_neutral_at=surface_ack[1] if surface_ack and surface_ack[0].neutral else None,
                    at=now, version=VERSION, protocol_version=BUS_VERSION, session=u.session,
                    model=(u.feedback or {}).get('model'), phase=e.phase, active=e.active,
                    ready=neutral and (not same_session or cmd.command_id < 0xffffffff),
                    reason=e.reason, command_id=cmd.command_id if cmd else None,
                    command_session=cmd.session if cmd else None,
                    next_command_id=(cmd.command_id+1 if same_session else 1),
                    forward_ms=e.forward_limit if cmd else 0, elapsed_ms=round(e.elapsed),
                    remaining_ms=max(0, (e.forward_limit if cmd else 0)-round(e.elapsed)),
                    forward_speed_percent=cmd.forward_speed_percent if cmd else 0,
                    turn=cmd.turn if cmd else 'NONE', turn_speed_percent=cmd.turn_speed_percent if cmd else 0,
                    initial_yaw_deg=e.heading, target_yaw_deg=e.target,
                    yaw_deg=imu.get('yaw_deg'), imu_valid=bool(imu.get('valid')),
                    imu_age_ms=imu.get('age_ms'), result=self.result,
                    ack_seq=(u.feedback or {}).get('ack_seq'))

    def tick(self, now):
        self.before_reply(now)
        if now >= self.next_publish:
            self.next_publish = now+.05
            self.pub.publish(String(data=json.dumps(self.snapshot(now), allow_nan=False)))

"""Per-device authority; operator commands remain in the existing adapters."""
import secrets
from .protocol import (Command, DIRECTIONS, MODES, PollImu, VERSION, newer,
                       SURFACE_HOLD_CAPABILITY, SURFACE_HOLD_COMMAND)


class BusSession:
    protocol_version = VERSION
    bus_capability = "shared_rs485_v3"
    feedback_timeout = .3
    retain_task_on_timeout = True
    autonomous_lease_active = False
    bus_node = 1
    sensors = None

    def open(self, now):
        self.sensors = None
        self.opened = True
        self.opened_at = now
        self.last_ctrl_at = self.feedback = None
        self.source = self.epoch = None
        self.bus_boot = None
        self.next_sequence = secrets.randbits(32)
        self.max_tx_gap = 0.
        self.tx_frames = 0
        self.feedback_lost = False
        self._synchronize('waiting for fresh 485 poll and neutral handshake')

    def disconnect(self, reason):
        self.sensors = None
        self.opened = False
        self.last_ctrl_at = self.feedback = None
        self.source = self.epoch = None
        self.bus_boot = None
        self._synchronize(str(reason))

    def unavailable(self, reason):
        self.sensors = None
        if not self.feedback_lost:
            self._synchronize(reason)
        self.feedback_lost = True
        self.last_ctrl_at = None
        self.feedback = None

    def receive_status(self, event, now, age=0.):
        if not self.opened:
            return
        event = dict(event)
        changed = (self.bus_boot, self.epoch, self.source) != (
            event['boot_id'], event['epoch'], event['source'])
        if changed or self.feedback_lost:
            self._synchronize('RC takeover' if event['source'] == 'RC' else 'neutral handshake')
            self.next_sequence = (event['ack_seq']+1) & 0xffffffff
        self.bus_boot, self.epoch, self.source = event['boot_id'], event['epoch'], event['source']
        self.last_ctrl_at = now-age
        self.feedback_lost = False
        self.feedback = event
        event['neutral_confirmed'] = False
        if self.source == 'RC':
            self.ready = False
            self.error = 'RC takeover; Nano control locked'
            return
        if self.ready and (not event['armed'] or event['result'] != 'OK'):
            self._synchronize('board revoked control; neutral handshake')
        match = next(((cmd, at) for cmd, at in reversed(self.sent_frames)
                      if (cmd.boot, cmd.epoch, cmd.sequence) ==
                      (self.bus_boot, self.epoch, event['ack_seq']) and now-at < self.feedback_timeout), None)
        if match is None or event['result'] != 'OK' or not event['armed'] or not event['motor_ready']:
            return
        ack, sent_at = match
        if self.last_ack_sequence is None or newer(ack.sequence, self.last_ack_sequence):
            self.last_ack_sequence, self.last_ack_at = ack.sequence, sent_at
        event['neutral_confirmed'] = ack.neutral
        event['acknowledged_target'] = dict(direction=DIRECTIONS[ack.direction],
            speed_percent=ack.speed, drive_mode=MODES[ack.mode],
            thrust_percent=ack.fifth, brush_percent=ack.brush, brush_on=bool(ack.brush))
        # ACK identifies an accepted command, not measured motor outputs.
        if (not self.ready and ack.neutral and self.handshake_started_at is not None
                and now-age-self.handshake_started_at >= self.neutral_hold):
            self.ready, self.error = True, ''

    def receive_sensors(self, frame, now, backlog_ms):
        self.sensors = PollImu(frame, now, node=self.bus_node, backlog_ms=backlog_ms)

    def build_command(self, now):
        self.tick(now)
        if self.feedback is None or not self.bus_boot or self.epoch is None:
            return Command(0, 0, 0, 0)
        enabled = self.source != 'RC' and self.last_ctrl_at is not None and now-self.last_ctrl_at < self.feedback_timeout
        moving = enabled and self.ready
        direction = DIRECTIONS.index(self.direction) if moving else 0
        speed = self.speed if direction else 0
        if not speed:
            direction = 0
        surface = self.bus_node == 1
        flags = int(enabled)
        if moving and self.retain_task_on_timeout and self.autonomous_lease_active and self.feedback.get('flags', 0) & SURFACE_HOLD_CAPABILITY:
            flags |= SURFACE_HOLD_COMMAND
        return Command(self.bus_boot, self.epoch, self.next_sequence, flags,
                       direction, speed, MODES.index(self.mode) if surface else 0,
                       self.thrust_requested if moving and surface else 0,
                       self.brush_requested if moving and surface and self.brush_on else 0)

    def sent_command(self, command, now):
        if not command.boot:
            return
        if self.last_tx_at is not None:
            self.max_tx_gap = max(self.max_tx_gap, now-self.last_tx_at)
        self.last_tx_at = now
        self.tx_frames += 1
        self.sent_frames.append((command, now))
        self.next_sequence = (command.sequence+1) & 0xffffffff
        if command.flags & 1:
            if self.first_sent_at is None:
                self.first_sent_at = now
            if self.handshake_started_at is None:
                self.handshake_started_at = now

    def tick(self, now):
        if not self.opened:
            return
        # Timeouts alone do not revoke an armed surface task. Ownership changes are
        # handled in receive_status; the lease still expires each actuator intent.
        if self.retain_task_on_timeout and self.autonomous_lease_active and self.ready:
            return
        if self.last_ctrl_at is not None and now-self.last_ctrl_at >= self.feedback_timeout:
            self.unavailable('485 device status timeout; old actions discarded')
            return
        if self.manual_active and now-self.last_drive_at > .7:
            self.stop(now, 'manual command timeout')
        watch = self.last_ack_at if self.last_ack_at is not None else self.first_sent_at
        if self.source != 'RC' and watch is not None and now-watch >= self.feedback_timeout:
            # Waiting for a firmware neutral handshake legitimately takes >=300 ms.
            if self.ready or now-watch > .8:
                self._synchronize('command acceptance timeout; neutral handshake')

    @staticmethod
    def _neutral_report(event):
        return bool(event and event.get('neutral_confirmed') and event.get('source') == 'NANO'
                    and event.get('armed') and event.get('result') == 'OK')

    @property
    def stop_confirmed(self):
        return (self.ready and self.direction == 'stop' and not self.thrust_requested
                and not getattr(self, 'brush_requested', 0) and not getattr(self, 'cruise', False)
                and self._neutral_report(self.feedback))

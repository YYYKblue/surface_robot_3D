"""One serial owner; reply only to fresh surface (03) or fallback underwater (05) polls."""
import math
import os
import secrets
import time
from collections import Counter, deque
from pathlib import Path
from .protocol import (Command, Frame, RcSample, Stream, encode, newer, telemetry, UNDER_REPLY_WIRE_MS)

WRITE_TIMEOUT_SEC = .020


def assert_port_unused(path):
    wanted = os.path.realpath(path)
    for process in Path('/proc').glob('[0-9]*'):
        if process.name == str(os.getpid()):
            continue
        try:
            for fd in (process/'fd').iterdir():
                try:
                    if os.readlink(fd) == wanted:
                        raise RuntimeError(f'serial device already owned by PID {process.name}: {path}')
                except FileNotFoundError:
                    pass
        except (PermissionError, FileNotFoundError):
            continue


class PollClock:
    def __init__(self):
        self.boot = 0
        self.at = None
        self.ready = False
        self.jitter = float('inf')

    def reset_window(self):
        # Keep boot/sequence high-water marks: silence must not make replay valid.
        self.at = None
        self.ready = False
        self.jitter = float('inf')

    def observe(self, f, now):
        if self.boot and f.boot != self.boot and not newer(f.boot, self.boot):
            return False
        if self.boot == f.boot and not newer(f.seq, self.seq):
            return False
        if self.boot != f.boot or self.at is None or now-self.at >= .3:
            self.boot, self.seq, self.ms = f.boot, f.seq, f.ms
            self.start, self.elapsed, self.floor, self.count = now, 0., 0., 1
        else:
            dt = (f.ms-self.ms) & 0xffffffff
            if dt >= 0x80000000:
                return False
            self.elapsed += dt/1000.
            self.ms, self.seq = f.ms, f.seq
            self.count += 1
        offset = now-self.start-self.elapsed
        self.floor = min(self.floor, offset)
        self.jitter = max(0., offset-self.floor)
        self.at = now
        self.ready = (self.count >= 6 and now-self.start >= .5
                      and self.elapsed >= .5 and self.jitter <= .020)
        return True


class MappingSwitch:
    def __init__(self):
        self.reset()

    def reset(self):
        self.stable = self.candidate = self.edge_at = None

    def observe(self, raw, sample_at):
        # Use the H7 two-position switch windows and integer SBUS conversion.
        servo = (raw * 5 + 6994) // 8
        position = 0 if 950 <= servo <= 1150 else 1 if 1850 <= servo <= 2050 else None
        if position is None or position == self.stable:
            self.candidate = None
        elif self.stable is None:
            self.stable = position
        elif position == self.candidate:
            self.stable, self.candidate = position, None
            self.edge_at = sample_at
        else:
            self.candidate = position

    def take_edge(self):
        edge, self.edge_at = self.edge_at, None
        return edge


class SerialLink:
    stream_type = Stream
    rc_type = RcSample
    telemetry = staticmethod(telemetry)
    encode = staticmethod(encode)
    slot_deadline = .060
    feedback_timeout = .300
    command_padding = b''
    under_reply_ms = UNDER_REPLY_WIRE_MS

    def accept_traffic(self, frame, now):
        return True

    def __init__(self, config, model, serial_factory, under=None, clock=time.monotonic):
        self.config, self.model, self.factory, self.clock = config, model, serial_factory, clock
        self.surface = model if model.bus_node == 1 else None
        self.under = under if self.surface else model
        self.models = tuple(m for m in (self.surface, self.under) if m is not None)
        self.port = None
        self.retry_at = 0.
        self.decoder = self.stream_type()
        self.poll = PollClock()
        self.polls = {1: self.poll, 2: PollClock()}
        self.master = None
        self.rc_clock = PollClock()
        self.mapping_switch = MappingSwitch()
        self.rc_sample = None
        self.rc_at = None
        self.last_rx = None
        self.before_reply = None
        self.last_grant = None
        self.events = deque(maxlen=64)
        self.event_counts = Counter()

    def _record(self, reason, at, **details):
        self.event_counts[reason] += 1
        self.events.append(dict(reason=reason, at=at, **details))

    def diagnostics(self):
        return dict(counts=dict(self.event_counts), recent=list(self.events))

    def open(self, now):
        try:
            if self.config['baud'] != 115200:
                raise ValueError('shared RS485 requires 115200 8N1')
            if os.name == 'posix':
                assert_port_unused(self.config['port'])
            self.port = self.factory(port=self.config['port'], baudrate=115200,
                                     timeout=0, write_timeout=WRITE_TIMEOUT_SEC, exclusive=True)
            self.port.reset_input_buffer()
            self.decoder, self.poll = self.stream_type(), PollClock()
            self.polls = {1: self.poll, 2: PollClock()}
            self.master = None
            self.rc_clock = PollClock()
            self.mapping_switch.reset()
            self.rc_sample = self.rc_at = None
            self.host_boot = secrets.randbelow(0xffffffff)+1
            self.last_rx = self.last_grant = None
            for m in self.models:
                m.open(now)
        except (OSError, RuntimeError):
            self.close('cannot open shared RS485 port')
        self.retry_at = now+2.

    def close(self, reason):
        self._record('closed', self.clock(), detail=str(reason))
        self.mapping_switch.reset()
        if self.port is not None:
            try:
                self.port.reset_output_buffer()
                self.port.close()
            except OSError:
                pass
        self.port = None
        for m in self.models:
            m.disconnect(reason)

    def _invalidate(self, reason, *, poll_timeout=False):
        for m in self.models:
            if poll_timeout and getattr(m, "autonomous_lease_active", False) and getattr(m, "retain_task_on_timeout", True):
                continue
            m.unavailable(reason)

    def _observe_rc(self, frame, now, queued, trailing_ms):
        # This slot belongs to the underwater board. RC observation never grants TX.
        previous_boot = self.rc_clock.boot
        surface_boot = self.polls[1].boot
        if surface_boot and frame.boot != surface_boot and not newer(frame.boot, surface_boot):
            return
        if not self.rc_clock.observe(frame, now):
            return
        if previous_boot != frame.boot:
            self.rc_sample = self.rc_at = None
        switch = self.mapping_switch
        if self.rc_at is None or now - self.rc_at >= .300 or queued:
            switch.reset()
        try:
            sample = self.rc_type.from_poll(frame)
        except ValueError:
            self.rc_at = None
            switch.reset()
            return
        delay_ms = max(self.rc_clock.jitter * 1000, trailing_ms)
        age_ms = sample.age_ms + math.ceil((22 + len(frame.payload)) * 10000 / 115200) + delay_ms
        sample_at = now - age_ms / 1000.
        if self.rc_sample:
            if sample.sequence != self.rc_sample.sequence and not newer(sample.sequence, self.rc_sample.sequence):
                return
            if sample.faults != self.rc_sample.faults or sample.flags != 1:
                self.rc_at = None
                switch.reset()
            if sample.sequence == self.rc_sample.sequence:
                if self.rc_at is not None:
                    self.rc_at = min(self.rc_at, sample_at)
                    if now - self.rc_at >= .300:
                        switch.reset()
                return
        self.rc_sample = sample
        self.rc_at = sample_at
        if sample.flags == 1 and age_ms < 300 and delay_ms <= 20 and not queued and self.master != 2:
            switch.observe(sample.raw[11], sample_at)
        else:
            switch.reset()

    def rc_snapshot(self, now):
        sample = self.rc_sample
        if self.port is None or self.master == 2 or sample is None:
            return {}
        age = 65535 if self.rc_at is None else min(65535, max(0, round((now-self.rc_at)*1000)))
        return dict(surface_boot=self.rc_clock.boot, sequence=sample.sequence, faults=sample.faults,
                    flags=sample.flags, raw=sample.raw, servo=[(v * 5 + 6994) // 8 for v in sample.raw],
                    age_ms=age, valid=sample.flags == 1 and age < 300 and self.rc_clock.ready)

    def step(self, now):
        if self.port is None:
            if now >= self.retry_at:
                self.open(now)
            return
        try:
            wire = self.port.read(8192)
            received_at = self.clock()
            frames = self.decoder.feed(wire, received_at)
            grant = None
            for index, f in enumerate(frames):
                grant = None  # Later board traffic invalidates an earlier host slot.
                if not self.accept_traffic(f, received_at):
                    continue
                if f.type == 1:
                    # A USB read may contain the adjacent underwater reply as well.
                    # Charge its wire time; discard a batch spanning later poll slots.
                    tail = frames[index+1:]
                    trailing = len(self.decoder.data) + getattr(self.port, 'in_waiting', 0)
                    trailing += sum(22 + len(later.payload) for later in tail)
                    queued = sum(packet.type == 1 for packet in frames) > 1 or any(later.type != 2 for later in tail)
                    self._observe_rc(f, received_at, queued, trailing * 10000 / self.config['baud'])
                    continue
                try:
                    state = self.telemetry(f)
                except ValueError:
                    continue
                if state is None:
                    continue
                candidate = self.polls[f.src]
                changed_master = self.master != f.src
                if changed_master:
                    candidate.reset_window()
                previous_boot = candidate.boot
                if not candidate.observe(f, received_at):
                    continue
                self.poll = candidate
                if changed_master:
                    self._invalidate('485 master changed; old actions discarded')
                    self.master = f.src
                    if f.src == 2:
                        self.mapping_switch.reset()
                        self.rc_clock.reset_window()
                        self.rc_sample = self.rc_at = None
                    self.host_boot = secrets.randbelow(0xffffffff)+1
                if previous_boot and previous_boot != f.boot:
                    if f.src == 1 and self.rc_clock.boot != f.boot:
                        self.mapping_switch.reset()
                    self._invalidate('485 master reboot; old actions discarded')
                if self.last_rx is not None and received_at-self.last_rx >= self.feedback_timeout:
                    self._invalidate('485 poll gap; old actions discarded', poll_timeout=True)
                surface, under, under_online, under_age = state
                # Missing a TX slot does not erase a still-fresh received ACK.
                # PollClock.ready separately forbids replying to delayed polls.
                if self.poll.jitter > .020:
                    self._record('delayed_poll', received_at, poll_seq=f.seq,
                                 delay_ms=round(self.poll.jitter*1000, 3))
                self.last_rx = received_at
                backlog_ms = math.ceil(self.poll.jitter * 1000)
                wire_ms = math.ceil((22 + len(f.payload)) * 10000 / 115200)
                transit = wire_ms + backlog_ms
                if self.surface:
                    if surface is not None and transit < self.feedback_timeout * 1000:
                        self.surface.receive_status(surface, received_at, transit/1000.)
                        self.surface.receive_sensors(f, received_at, backlog_ms)
                    elif surface is None or not (getattr(self.surface, "retain_task_on_timeout", True)
                                                and getattr(self.surface, "autonomous_lease_active", False)):
                        self.surface.unavailable('surface status expired or unavailable')
                if self.under:
                    # Age of the actual underwater status, not its cached copy.
                    age = transit + (under_age + self.under_reply_ms if surface is not None else 0)
                    if under_online and age < self.feedback_timeout * 1000:
                        self.under.receive_status(under, received_at, age/1000.)
                        self.under.receive_sensors(f, received_at, backlog_ms)
                    else:
                        self.under.unavailable('underwater offline')
                grant = f
                self._record('poll', received_at, poll_seq=f.seq,
                             surface_ack=surface['ack_seq'] if surface else None,
                             under_ack=under['ack_seq'] if under else None)
            if self.last_rx is not None and received_at-self.last_rx >= self.feedback_timeout:
                self._invalidate('485 poll timeout; old actions discarded', poll_timeout=True)
                self.poll.reset_window()
            for m in self.models:
                m.tick(received_at)
            if grant is None or self.decoder.data or not self.poll.ready:
                return
            # Discarded trailing garbage is also evidence the grant may be old.
            encoded_grant = self.encode(grant)
            tail = min(len(wire), len(encoded_grant))
            if not tail or wire[-tail:] != encoded_grant[-tail:]:
                return
            key = grant.src, grant.boot, grant.seq
            if key == self.last_grant:
                return
            now = self.clock()
            if self.before_reply and self.before_reply(now) is False:
                return  # Observe passively until the operator enables a host session.
            now = self.clock()
            if getattr(self.port, 'out_waiting', 0):
                self._record('tx_busy', now, poll_seq=grant.seq)
                return
            targets = (self.surface, self.under) if grant.src == 1 else (self.under,)
            commands = [m.build_command(now) if m else Command(0, 0, 0, 0) for m in targets]
            payload = grant.boot.to_bytes(4, 'little') + b''.join(c.pack() for c in commands)
            payload += self.command_padding
            reply = self.encode(Frame(4 if grant.src == 1 else 6, 3, grant.src, self.host_boot, grant.seq,
                                 int(now*1000) & 0xffffffff, payload))
            # One physical deadline replaces independent preparation/write gates.
            # Keep wire time, measured backlog and a 2 ms guard inside the firmware deadline.
            request_wire = wire_ms / 1000.
            reply_wire = len(reply)*10/115200.
            write_at = self.clock()
            deadline = received_at + self.slot_deadline - self.poll.jitter - request_wire - reply_wire - .002
            remaining = deadline - write_at
            if remaining <= WRITE_TIMEOUT_SEC or getattr(self.port, 'in_waiting', 0):
                self._record('missed_slot', write_at, poll_seq=grant.seq,
                             remaining_ms=round(remaining*1000, 3))
                return
            # Reserve the entire bounded write; never reconfigure termios per poll.
            self.last_grant = key
            if self.port.write(reply) != len(reply):
                raise OSError('partial RS485 write; discarded, never retried')
            sent_at = self.clock()
            if sent_at-write_at > WRITE_TIMEOUT_SEC or sent_at >= deadline:
                raise OSError('RS485 write stalled; old actions discarded')
            self._record('tx', sent_at, poll_seq=grant.seq,
                         command_seq=[c.sequence for c in commands],
                         write_ms=round((sent_at-write_at)*1000, 3),
                         remaining_ms=round((deadline-sent_at)*1000, 3))
            for m, c in zip(targets, commands):
                if m:
                    m.sent_command(c, sent_at)
        except OSError as error:
            self.close(str(error))
            self.retry_at = self.clock()+2.

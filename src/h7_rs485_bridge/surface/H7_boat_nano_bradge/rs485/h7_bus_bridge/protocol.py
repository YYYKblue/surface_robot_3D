"""Shared RS485 V3 control and IMU telemetry."""
import binascii
import struct
from dataclasses import dataclass

VERSION = 0x41
# Indexed by type. Each entry is (source, destination, payload bytes).
FRAME_LAYOUT = (None, (1, 2, 80), (2, 1, 28), (1, 3, 52), (3, 1, 44),
                (2, 3, 24), (3, 2, 24), (1, 2, 4))
STATUS_SIZE = 24
SURFACE_HOLD_COMMAND = 0x04
SURFACE_HOLD_CAPABILITY = 0x20
UNDER_STATUS_OFFSET = 4 + STATUS_SIZE
HOST_POLL_WIRE_MS = 7
DIRECT_POLL_WIRE_MS = 4
UNDER_REPLY_WIRE_MS = 5
DIRECTIONS = ('stop', 'forward', 'reverse', 'left', 'right')
MODES = ('front_two_wheel', 'four_thruster', 'rear_two_wheel')
RESULTS = ('DISABLED', 'WAIT_NEUTRAL', 'OK', 'RC', 'LINK_LOST',
           'BAD_TARGET', 'INVALID', 'STOPPED', 'HEADING_FEEDBACK_FAULT')


def valid_layout(kind, src, dst, size):
    return 0 < kind < len(FRAME_LAYOUT) and FRAME_LAYOUT[kind] == (src, dst, size)


def newer(a, b):
    return 0 < ((a-b) & 0xffffffff) < 0x80000000


@dataclass(frozen=True)
class Frame:
    type: int
    src: int
    dst: int
    boot: int
    seq: int
    ms: int
    payload: bytes


def encode(frame, *, version=VERSION, layout=valid_layout):
    body = struct.pack('<BBBBHIII', version, frame.type, frame.src, frame.dst,
                       len(frame.payload), frame.boot, frame.seq, frame.ms) + frame.payload
    if not layout(frame.type, frame.src, frame.dst, len(frame.payload)) or not frame.boot:
        raise ValueError('invalid frame size/session')
    return b'\xa5\x5a' + body + struct.pack('<H', binascii.crc_hqx(body, 0xffff))


def decode(wire, *, version=VERSION, layout=valid_layout):
    if len(wire) < 22 or wire[:3] != bytes((0xa5, 0x5a, version)):
        raise ValueError('frame header')
    _, kind, src, dst, size, boot, seq, ms = struct.unpack_from('<BBBBHIII', wire, 2)
    if not layout(kind, src, dst, size) or len(wire) != 22+size or not boot:
        raise ValueError('frame size/session')
    if binascii.crc_hqx(wire[2:-2], 0xffff) != struct.unpack_from('<H', wire, len(wire)-2)[0]:
        raise ValueError('frame CRC')
    return Frame(kind, src, dst, boot, seq, ms, bytes(wire[20:-2]))


class Stream:
    def __init__(self, *, version=VERSION, layout=valid_layout):
        self.version = version
        self.layout = layout
        self.data = bytearray()
        self.at = None
        self.errors = 0

    def feed(self, data, now):
        if self.at is not None and now-self.at > .030:
            self.data.clear()
        if data:
            self.at = now
        self.data.extend(data)
        frames = []
        while len(self.data) >= 2:
            if self.data[:2] != b'\xa5\x5a':
                del self.data[0]
                continue
            if len(self.data) < 8:
                break
            size = struct.unpack_from('<H', self.data, 6)[0]
            if self.data[2] != self.version or not self.layout(*self.data[3:6], size):
                self.errors += 1
                del self.data[0]
                continue
            if len(self.data) < size+22:
                break
            try:
                frame = decode(self.data[:size+22], version=self.version, layout=self.layout)
            except ValueError:
                self.errors += 1
                del self.data[0]
                continue
            frames.append(frame)
            del self.data[:size+22]
        return frames


def status(payload):
    if len(payload) != STATUS_SIZE:
        raise ValueError('status size')
    boot, epoch, ack = struct.unpack_from('<III', payload)
    flags = struct.unpack_from('<H', payload, 20)[0]
    result = payload[22]
    if result >= len(RESULTS) or payload[23]:
        raise ValueError('status result/reserved')
    return dict(boot_id=boot, epoch=epoch, ack_seq=ack, flags=flags,
                source='RC' if flags & 8 else 'NANO', motor_ready=bool(flags & 2),
                armed=bool(flags & 4), rc_armed=bool(flags & 16), result=RESULTS[result],
                protocol_version=VERSION, output_feedback_available=False)


def telemetry(frame):
    if (frame.type, frame.src, frame.dst, len(frame.payload)) == (5, 2, 3, STATUS_SIZE):
        under = status(frame.payload)
        if under['boot_id'] != frame.boot or not under['epoch']:
            raise ValueError('underwater master identity')
        under['stm32_ms'] = frame.ms
        return None, under, True, 0
    if (frame.type, frame.src, frame.dst, len(frame.payload)) != (3, 1, 3, 4 + 2 * STATUS_SIZE):
        return None
    p = frame.payload
    if p[0] > 1 or p[1]:
        raise ValueError('online flags')
    surface, under = status(p[4:UNDER_STATUS_OFFSET]), status(p[UNDER_STATUS_OFFSET:])
    if surface['boot_id'] != frame.boot or not surface['epoch']:
        raise ValueError('surface identity')
    age = struct.unpack_from('<H', p, 2)[0]
    if p[0] and (not under['boot_id'] or not under['epoch']):
        raise ValueError('underwater identity')
    surface['stm32_ms'] = frame.ms
    return surface, under, bool(p[0] and age < 300), age


@dataclass(frozen=True)
class RcSample:
    sequence: int
    faults: int
    age_ms: int
    flags: int
    raw: tuple

    payload_size = 80

    @classmethod
    def from_poll(cls, frame):
        if (frame.type, frame.src, frame.dst, len(frame.payload)) != (1, 1, 2, cls.payload_size):
            raise ValueError('not a surface RC poll')
        p = frame.payload
        seq, faults, age, flags, reserved = struct.unpack_from('<IIHBB', p, 12)
        raw = struct.unpack_from('<16H', p, 24)
        if reserved or flags & 0xf0 or any(p[56:60]) or max(raw) > 2047:
            raise ValueError('invalid RC fields')
        return cls(seq, faults, age, flags, raw)


class PollImu:
    """Independent IMU sample in a validated master poll, aged on the host clock."""

    def __init__(self, frame, now, *, node=2, backlog_ms=0, under_offset=UNDER_STATUS_OFFSET):
        direct = frame.type == 5
        offset = 0 if direct else (4 if node == 1 else under_offset)
        self.at = now
        self.mode = 'direct' if direct else 'surface'
        self.poll_seq = frame.seq
        self.sequence, age, yaw, flags = struct.unpack_from('<IHhH', frame.payload, offset + 12)
        self.yaw = yaw / 100
        self.valid = bool(flags & 1)
        # Forwarded IMU age already includes the underwater wire and surface cache.
        self.age = age + backlog_ms + ((len(frame.payload) + 22) * 10000 + 115199) // 115200

    def snapshot(self, now):
        age = min(65535, self.age + max(0, round((now - self.at) * 1000)))
        return dict(bus_mode=self.mode, poll_seq=self.poll_seq,
                    imu=dict(sequence=self.sequence, age_ms=age, yaw_deg=self.yaw,
                             valid=self.valid and age < 500))


@dataclass(frozen=True)
class Command:
    boot: int
    epoch: int
    sequence: int
    flags: int
    direction: int = 0
    speed: int = 0
    mode: int = 0
    fifth: int = 0
    brush: int = 0

    @property
    def enabled(self):
        return self.flags in (1, 1 | SURFACE_HOLD_COMMAND)

    @property
    def neutral(self):
        return self.enabled and not any((self.direction, self.speed, self.fifth, self.brush))

    def pack(self):
        return struct.pack('<IIIBBBBbbH', self.boot, self.epoch, self.sequence,
                           self.flags, self.direction, self.speed, self.mode,
                           self.fifth, self.brush, 0)

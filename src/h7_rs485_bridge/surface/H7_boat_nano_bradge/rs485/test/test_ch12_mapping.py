"""Exercise CH12 through the real stream decoder, including source and sample lifetimes."""
import json
import struct
from dataclasses import replace

import pytest

from h7_bus_bridge.protocol import Frame, decode, encode
from h7_bus_bridge.transport import SerialLink
from h7_robot_bringup.h7_session import H7Session
from test_shared_bus import Wire
from v3_fixture import V3_SRC


@pytest.fixture
def remote():
    vectors = V3_SRC / 'H7_boat/Communication/nano_rc_vectors.json'
    valid = next(v for v in json.loads(vectors.read_text())['vectors'] if v['name'] == 'valid_channels')
    base = decode(bytes.fromhex(valid['hex']))
    wire = Wire()
    clock = [1.]
    link = SerialLink(dict(port='/unused-ch12-test', baud=115200), H7Session(),
                      lambda **kw: wire, clock=lambda: clock[0])
    link.open(clock[0])
    bus_seq = 0

    def send(raw, *, sequence=None, faults=0, flags=1, age=3, boot=100, gap=.105, batch=False, reply=False):
        nonlocal bus_seq
        bus_seq += 1
        clock[0] += gap
        payload = bytearray(base.payload)
        struct.pack_into('<I', payload, 0, 0)  # Water surface alone still relays RC.
        struct.pack_into('<IIHB', payload, 12, bus_seq if sequence is None else sequence, faults, age, flags)
        struct.pack_into('<H', payload, 46, raw)
        frame = replace(base, ms=round(clock[0]*1000), seq=bus_seq, boot=boot, payload=bytes(payload))
        wire.rx.extend(encode(frame))
        if batch:
            wire.rx.extend(encode(frame))
        if reply:
            wire.rx.extend(encode(Frame(2, 2, 1, 50, bus_seq, frame.ms, bytes(28))))
        link.step(clock[0])
        assert not wire.sent
        return link.mapping_switch.take_edge() is not None

    return send


def test_ch12_valid_edges_ignore_held_noise_and_duplicate(remote):
    assert not remote(282)
    assert not remote(1722)
    assert not remote(1722, sequence=2)
    assert remote(1725)
    assert not remote(1710)
    assert not remote(280)
    assert not remote(1002)  # In transit between detents, debouncing restarts.
    assert not remote(282)
    assert remote(290)


def test_ch12_coalesced_underwater_reply_counts_wire_age(remote):
    assert not remote(282, reply=True)
    assert not remote(1722, reply=True)
    assert not remote(1722, reply=True, age=288)  # 288 + 9 + ~4.3 ms expires.
    assert not remote(1722, reply=True)
    assert not remote(282, reply=True)
    assert remote(282, reply=True)


@pytest.mark.parametrize('interruption', [dict(flags=8), dict(flags=4), dict(age=291),
                                         dict(gap=.4), dict(batch=True), dict(faults=1),
                                         dict(boot=101), dict(sequence=2, flags=8)])
def test_ch12_recovery_establishes_new_baseline(remote, interruption):
    assert not remote(282)
    assert not remote(1722)
    assert not remote(1722, **interruption)
    options = {k: v for k, v in interruption.items() if k in ('faults', 'boot')}
    assert not remote(1722, **options)
    assert not remote(1722, **options)
    assert not remote(282, **options)
    assert remote(282, **options)

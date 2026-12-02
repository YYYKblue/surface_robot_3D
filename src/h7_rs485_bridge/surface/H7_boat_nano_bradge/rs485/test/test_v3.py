"""V3 framing, fallback and safety checks against the production control rig."""
import binascii
import json
import struct

import pytest

from h7_bus_bridge.protocol import Frame, RcSample, Stream, decode, encode, telemetry
from h7_bus_bridge.transport import SerialLink
from h7_robot_bringup.h7_session import H7Session
from h7_robot_bringup.h7_control import ControlLease
from v3_fixture import V3_SRC
from test_shared_bus import Wire, command, rig


def poll(seq, *, direct=False, under_age=7):
    p = bytearray(24 if direct else 52)
    if direct:
        struct.pack_into('<III', p, 0, 20, 1, 0)
    else:
        p[0] = 1
        struct.pack_into('<H', p, 2, under_age)
        struct.pack_into('<III', p, 4, 10, 1, 0)
        struct.pack_into('<III', p, 28, 20, 1, 0)
    return Frame(5 if direct else 3, 2 if direct else 1, 3,
                 20 if direct else 10, seq, seq*105, bytes(p))


def test_supplied_firmware_vectors_roundtrip_and_no_sensor_dependency():
    vectors = json.loads((V3_SRC/'H7_boat/Communication/bus_test_vectors.json').read_text())
    assert [v['type'] for v in vectors] == list(range(1, 8))
    for item in vectors:
        wire = bytes.fromhex(item['hex'])
        frame = decode(wire)
        assert frame.type == item['type'] and len(frame.payload) == item['payload_size']
        assert encode(frame) == wire


def test_supplied_rc_vectors_and_passive_slot():
    vectors = json.loads((V3_SRC/'H7_boat/Communication/nano_rc_vectors.json').read_text())
    wire = Wire()
    now = [0.]
    link = SerialLink(dict(port='/test', baud=115200), H7Session(), lambda **kw: wire, clock=lambda: now[0])
    link.open(0)
    for item in vectors['vectors']:
        packet = bytes.fromhex(item['hex'])
        expected = item['expected']
        wire.rx.extend(packet)
        link.step(now[0])
        assert not wire.sent
        if 'error' in expected:
            with pytest.raises(ValueError):
                RcSample.from_poll(decode(packet))
        else:
            frame = decode(packet)
            sample = RcSample.from_poll(frame)
            assert list(sample.raw) == expected['raw']
            assert [(v * 5 + 6994) // 8 for v in sample.raw] == expected['servo']
            assert (frame.boot, frame.seq, sample.sequence, sample.faults, sample.age_ms, sample.flags) == (
                expected['surface_boot'], expected['bus_seq'], expected['rc_seq'],
                expected['faults'], expected['age_ms_at_send'], expected['flags'])
            assert (sample.flags == 1 and sample.age_ms + 9 < 300) == expected['valid_at_receive_without_backlog']
        now[0] += .105


@pytest.mark.parametrize('direct', [False, True])
def test_reserved_status_byte_rejected(direct):
    f = poll(1, direct=direct)
    payload = bytearray(f.payload)
    payload[(0 if direct else 28) + 23] = 1
    with pytest.raises(ValueError, match='reserved'):
        telemetry(Frame(f.type, f.src, f.dst, f.boot, f.seq, f.ms, bytes(payload)))


def test_old_version_large_partial_crc_and_resynchronization():
    frame = poll(1)
    wire = encode(frame)
    old = bytearray(wire);old[2] = 0x40
    struct.pack_into('<H', old, len(old)-2, binascii.crc_hqx(old[2:-2], 0xffff))
    with pytest.raises(ValueError):
        decode(old)
    bad = bytearray(wire);bad[-1] ^= 1
    stream = Stream()
    assert stream.feed(old+bad+wire[:31], 0) == []
    assert stream.feed(wire[31:], .012) == [frame]


def test_surface_loss_fallback_and_return_clear_both_old_intents(rig):
    rig.run(4200)
    lease = ControlLease(rig.boat, True)
    assert lease.acquire('cleaning', 4.2)[0]
    command(rig.robot, 'forward', 4.2)
    rig.run(200)
    old = rig.robot.session
    rig.drop_surface = True
    rig.run(450)
    lease.tick(rig.time/1000, rig.time*1000000)
    assert lease.token and rig.boat.ready
    assert not rig.boat.snapshot(rig.time/1000)["serial_connected"]
    assert not rig.robot.ready and rig.under.lib.Test_Output(0) == 0
    rig.run(1800)
    lease.tick(rig.time/1000, rig.time*1000000)
    assert not lease.token and not rig.boat.ready
    assert rig.link.master == 2 and rig.robot.ready and rig.robot.stop_confirmed
    assert rig.boat.feedback is None and rig.robot.session != old
    assert rig.replies[-1].type == 6 and len(rig.replies[-1].payload) == 24
    command(rig.robot, 'forward', rig.time/1000)
    rig.run(400)
    assert rig.under.lib.Test_Output(0) > 0
    old = rig.robot.session
    rig.drop_surface = False
    rig.run(1800)
    assert rig.link.master == 1 and rig.boat.ready and rig.robot.ready
    assert rig.robot.session != old and rig.robot.direction == 'stop'
    assert rig.under.lib.Test_Output(0) == 0 and not lease.token
    with pytest.raises(ValueError):
        rig.robot.command(dict(control_session=old, direction='forward', speed_percent=20), rig.time/1000)


def test_underwater_only_boot_and_control(rig):
    rig.drop_surface = True
    rig.run(4200)
    assert rig.robot.ready and not rig.boat.ready
    assert all(f.type == 6 for f in rig.replies)
    command(rig.robot, 'reverse', 4.2)
    rig.run(450)
    assert rig.under.lib.Test_Output(0) == 40


def test_forwarded_status_age_includes_both_wire_budgets(rig):
    rig.run(4200)
    f = poll(1000, under_age=288)
    # Bypass only observation warmup; this test isolates source status age.
    rig.link.polls[1].boot = 0
    rig.wire.rx.extend(encode(f));rig.link.step(rig.time/1000)
    assert rig.robot.feedback is None and not rig.robot.ready
    assert rig.boat.feedback is not None


def test_delayed_slot_never_sends_and_silence_does_not_allow_replay():
    now = [0.]
    wire = Wire();model = H7Session()
    link = SerialLink(dict(port='/test', baud=115200), model, lambda **kw: wire, clock=lambda: now[0])
    link.open(0)
    for i in range(7):
        now[0] = i*.105;wire.rx.extend(encode(poll(i)));link.step(now[0])
    assert wire.sent
    model.direction = 'forward';model.ready = True
    link.before_reply = lambda at: now.__setitem__(0, at+.060)
    count = len(wire.sent)
    now[0] = .735;wire.rx.extend(encode(poll(7)));link.step(now[0])
    assert len(wire.sent) == count and model.direction == 'stop' and not model.ready
    now[0] = 1.1;link.step(now[0])
    wire.rx.extend(encode(poll(7)));link.step(now[0])
    assert len(wire.sent) == count and link.poll.at is None


@pytest.mark.parametrize('processing_delay, sent', [(.009, True), (.060, False)])
def test_command_encoding_time_counts_against_the_current_slot(processing_delay, sent):
    now = [0.]
    wire = Wire()
    model = H7Session()
    link = SerialLink(dict(port='/test', baud=115200), model, lambda **kw: wire, clock=lambda: now[0])
    link.open(0)
    for i in range(7):
        now[0] = i*.105
        wire.rx.extend(encode(poll(i)))
        link.step(now[0])
    count = len(wire.sent)
    assert count > 0
    build = model.build_command
    def delayed_build(at):
        now[0] += processing_delay
        return build(at)
    model.build_command = delayed_build
    now[0] = .735
    wire.rx.extend(encode(poll(7)))
    link.step(now[0])
    assert len(wire.sent) == count + int(sent) and link.port is wire


@pytest.mark.parametrize('write_delay, connected', [(.012, True), (.050, False)])
def test_bounded_usb_write_uses_remaining_wire_slot(write_delay, connected):
    now = [0.]
    wire = Wire()
    link = SerialLink(dict(port='/test', baud=115200), H7Session(), lambda **kw: wire, clock=lambda: now[0])
    link.open(0)
    for i in range(7):
        now[0] = i*.105
        wire.rx.extend(encode(poll(i)))
        link.step(now[0])
    write = wire.write
    def delayed_write(data):
        now[0] += write_delay
        return write(data)
    wire.write = delayed_write
    now[0] = .735
    wire.rx.extend(encode(poll(7)))
    link.step(now[0])
    assert (link.port is wire) == connected
    if connected:
        assert link.events[-1]['reason'] == 'tx'
        assert link.events[-1]['remaining_ms'] > 0
    else:
        assert 'write stalled' in link.events[-1]['detail']


def test_delayed_poll_retains_fresh_ack_without_granting_late_reply():
    from h7_bus_bridge.protocol import Command
    now = [0.]
    wire, model = Wire(), H7Session()
    link = SerialLink(dict(port='/test', baud=115200), model, lambda **kw: wire, clock=lambda: now[0])
    link.open(0)
    for i in range(7):
        now[0] = i*.105
        wire.rx.extend(encode(poll(i)))
        link.step(now[0])
    # A command accepted by the board is reported in the next, delayed poll.
    command = Command(10, 1, 55, 1)
    model.sent_command(command, .650)
    model.handshake_started_at = .1
    f = poll(7)
    payload = bytearray(f.payload)
    struct.pack_into('<I', payload, 12, 55)
    # Use actual status encoding flags: armed + motor-ready.
    payload[24] = 7
    payload[26] = 2
    wire.rx.extend(encode(Frame(f.type, f.src, f.dst, f.boot, f.seq, f.ms, bytes(payload))))
    now[0] = .765  # 30 ms late: too late for TX, still a fresh 115 ms command ACK.
    count = len(wire.sent)
    link.step(now[0])
    assert len(wire.sent) == count
    assert model.last_ack_sequence == 55 and model.last_ack_at == .650
    assert .727 - 1e-9 <= model.last_ctrl_at <= .728 + 1e-9
    assert model.ready
    assert link.event_counts['delayed_poll'] == 1
    # Silence must still expire the command; receipt time never extends it.
    model.tick(.951)
    assert not model.ready and model.last_ack_at is None


@pytest.mark.parametrize('backlog, expected_writes', [(.019, 1), (.021, 0)])
def test_v3_response_fits_slot_only_with_fresh_poll(backlog, expected_writes):
    now = [0.]
    wire = Wire();model = H7Session()
    link = SerialLink(dict(port='/test', baud=115200), model, lambda **kw: wire, clock=lambda: now[0])
    link.open(0)
    for i in range(7):
        now[0] = i*.105;wire.rx.extend(encode(poll(i)));link.step(now[0])
    count = len(wire.sent)
    now[0] = .735+backlog
    wire.rx.extend(encode(poll(7)));link.step(now[0])
    assert len(wire.sent) == count + expected_writes and not model.ready


def test_one_busy_tx_slot_keeps_matching_feedback_and_next_poll_resumes(rig):
    rig.run(4200)
    assert rig.boat.ready
    session = rig.boat.session
    sent = rig.boat.tx_frames
    rig.wire.out_waiting = 1
    rig.run(106)
    assert rig.boat.tx_frames == sent and rig.boat.session == session
    assert rig.boat.ready and rig.boat.last_ctrl_at is not None
    rig.wire.out_waiting = 0
    rig.run(106)
    assert rig.boat.tx_frames > sent and rig.boat.session == session


def test_under_heading_fault_keeps_surface_status_decodable():
    f = poll(9)
    payload = bytearray(f.payload)
    payload[28+22] = 8
    surface, under, _, _ = telemetry(Frame(f.type, f.src, f.dst, f.boot, f.seq, f.ms, bytes(payload)))
    assert surface['boot_id'] == f.boot and under['result'] == 'HEADING_FEEDBACK_FAULT'

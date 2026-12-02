from dataclasses import replace
import pytest
from h7_underwater_motion.protocol import parse
from h7_underwater_motion.executor import Executor, Feedback


def packet(**changes):
    return dict(version=1, op='execute', session='test', command_id=1, forward_ms=500,
                forward_speed_percent=20, turn='NONE', turn_speed_percent=15, **changes)


def command(**changes):
    return parse({**packet(), **changes})[1]


def feedback(t, direction=0, yaw=0, identity=('test',)):
    return Feedback(identity, yaw, round(t*100), direction, 20 if direction == 1 else 0, t)


@pytest.mark.parametrize('change', [dict(version=2), dict(forward_ms=True), dict(forward_ms=-1),
    dict(forward_ms=3600001), dict(forward_speed_percent=0), dict(turn_speed_percent=101),
    dict(turn='LEFT'), dict(distance_m=1), dict(session=''), dict(command_id=0),
    dict(forward_ms=0, turn='NONE'), dict(forward_ms=float('nan'))])
def test_strict_protocol(change):
    with pytest.raises(ValueError):
        parse({**packet(), **change})


def test_counts_only_acknowledged_forward_and_waits_for_final_stop():
    e = Executor(); e.submit(command(), 0, feedback(0))
    for t in (.1, .2, .3):
        assert e.tick(t, feedback(t)) == (1, 20)
    assert e.elapsed == 0
    for t in (.4, .5, .6, .7, .8, .9):
        e.heartbeat(1, round(t*100), t)
        e.tick(t, feedback(t, 1, yaw=12))  # Firmware keeps heading; Nano never adds parking correction.
    assert e.elapsed == pytest.approx(500)
    assert e.phase == 'STOPPING' and e.output == (0, 0)
    e.tick(.95, feedback(.95, 1))
    assert e.phase == 'STOPPING'
    e.tick(.98, feedback(.98))
    assert e.phase == 'DONE'


@pytest.mark.parametrize('turn,start,target,direction', [('LEFT_90', 170, -100, 3), ('RIGHT_90', -170, 100, 4)])
def test_turn_sign_wrap_stability_and_next_heading(turn, start, target, direction):
    e = Executor(); e.submit(command(forward_ms=0, turn=turn), 0, feedback(0, yaw=start))
    e.tick(.1, feedback(.1, yaw=start)); e.tick(.2, feedback(.2, yaw=start))
    assert e.output == (direction, 15) and e.target == target
    e.tick(.3, feedback(.3, direction, target)); assert e.phase == 'VERIFY_TURN'
    for t in (.4, .5, .6, .7, .81):
        e.tick(t, feedback(t, yaw=target))
    assert e.phase == 'DONE'
    assert e.submit(command(command_id=2), .82, feedback(.82, yaw=target)) == 'ACCEPTED'
    assert e.heading == target


def test_repeated_imu_sequence_does_not_complete_turn():
    e = Executor(); e.submit(command(forward_ms=0, turn='RIGHT_90'), 0, feedback(0))
    for t in (.1, .2, .3, .4, .5, .6, .7, .8):
        e.tick(t, replace(feedback(t, yaw=-90), imu_seq=1))
    assert e.phase == 'VERIFY_TURN'


def test_replay_busy_no_queue_and_no_heartbeat_renewal():
    e = Executor(); c=command(); e.submit(c, 0, feedback(0))
    e.tick(.2, feedback(.2, 1))
    with pytest.raises(ValueError, match='BUSY'): e.submit(command(command_id=2), .3, feedback(.3))
    with pytest.raises(ValueError, match='different'): e.submit(replace(c, forward_ms=600), .3, feedback(.3))
    assert e.submit(c, .9, feedback(.9)) == 'DUPLICATE' and e.deadline == 1
    e.cancel('operator'); assert e.submit(c, 1, feedback(1)) == 'DUPLICATE'
    assert e.phase == 'CANCELLED'
    e.submit(command(command_id=2), 1, feedback(1))
    e.cancel('stop')
    with pytest.raises(ValueError, match='old'): e.submit(c, 1.1, feedback(1.1))


def test_expired_or_replayed_heartbeat_cannot_resume():
    e = Executor(); e.submit(command(), 0, feedback(0))
    e.heartbeat(1, 1, .2)
    with pytest.raises(ValueError): e.heartbeat(1, 1, .3)
    assert e.deadline == 1.2
    with pytest.raises(ValueError): e.heartbeat(1, 2, 1.2)
    e.last_tick=1.1; e.tick(1.2, feedback(1.2, 1))
    assert e.phase == 'FAULT' and e.output == (0, 0)


@pytest.mark.parametrize('sample', [None, feedback(.1, identity=('reboot',)), feedback(.1, yaw=float('nan'))])
def test_loss_or_session_change_stops(sample):
    e=Executor(); e.submit(command(), 0, feedback(0)); e.tick(.1, sample)
    assert e.phase == 'FAULT' and e.output == (0, 0)


def test_turn_no_progress_and_timer_gap_stop():
    e=Executor(); e.submit(command(forward_ms=0, turn='RIGHT_90'), 0, feedback(0))
    for step in range(1, 60):
        t=step*.1
        if e.active: e.heartbeat(1, step, t)
        e.tick(t, feedback(t))
        if not e.active: break
    assert e.phase == 'FAULT' and 'converge' in e.reason
    e=Executor(); e.submit(command(), 0, feedback(0)); e.tick(.3, feedback(.3))
    assert e.phase == 'FAULT' and 'scheduling' in e.reason


def test_cumulative_heartbeat_budget_and_heading_validation():
    e = Executor()
    e.submit(command(turn='NONE'), 0., feedback(0))
    e.tick(.1, feedback(.1, 1))
    for sequence in (1, 2):
        _, request = parse(dict(version=1, session='test', command_id=1, op='heartbeat',
                                sequence=sequence, forward_ms=2000))
        e.heartbeat(1, sequence, .1, request['forward_ms'])
    assert e.forward_limit == 2000 and e.elapsed == 0
    with pytest.raises(ValueError):
        e.heartbeat(1, 3, .2, 1000)
    for target in (-181, 181, False, float('nan'), '90'):
        with pytest.raises(ValueError):
            command(turn='HEADING', target_yaw_deg=target)

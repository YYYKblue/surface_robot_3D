import math

import pytest

from h7_surface_coverage.paired import PairedRun
from h7_surface_coverage.route import Follower, Segment
from h7_underwater_motion.protocol import parse
from h7_underwater_motion.executor import Executor, Feedback


def state(now=0., **changes):
    status = dict(at=now, ready=True, feedback_fresh=True, imu_valid=True, coverage_follow_v1=True,
                  session='under', yaw_deg=12., next_command_id=1)
    return dict(status, **changes)


def test_distance_thresholds_mid_leg_retrace_turn_drift_and_remainder():
    run = PairedRun(state(), 0., 'first', 0., lambda data: None)
    leg = Segment((0.,0.), (5.,0.), 'work')
    run.surface_forward = True
    for x, y, earned in ((2.,.1,0), (2.09,.5,0), (2.10,.5,1000), (2.06,0.,1000),
                         (2.10,.1,1000), (2.39,-.1,3000)):
        run.progress(leg, (x,y))
        assert run.earned_ms == earned
    leg = Segment((2.39,0.), (2.39,2.), 'link')
    run.surface_forward = False
    run.progress(leg, (2.39,0.))
    run.progress(leg, (2.39,.07))
    run.surface_forward = True
    run.progress(leg, (2.39,.08))
    assert run.earned_ms == 4000


def test_corner_drains_confirmed_credit_then_starts_both_turns_and_drains_finish():
    # Close the simulation around the real underwater protocol parser and executor.
    sent = []
    run = PairedRun(state(), 0., 'first', 0., sent.append)
    executor = Executor()
    yaw = 12.
    old_direction = 0
    commands = []
    for tick in range(180):
        now = tick*.05
        direction, speed = executor.output
        if direction == 3:
            yaw = min(48., yaw+4.)
        feedback = Feedback(('under',), yaw, tick, old_direction, 20 if old_direction == 1 else 0, now)
        old_direction = direction
        executor.tick(now, feedback)
        status = state(now, yaw_deg=yaw)
        cmd = executor.command
        if cmd:
            status.update(owner=run.owner, command_session='under', command_id=cmd.command_id,
                          phase=executor.phase, ready=not executor.active, elapsed_ms=round(executor.elapsed),
                          next_command_id=cmd.command_id+1)
        if tick <= 10:
            run.distance = .1 if tick<10 else .31
        desired = 0. if tick < 12 else math.radians(36.)
        if tick >= 88:
            run.distance = .43
            desired = None
        advance = run.step(status, now, desired)
        for packet in sent:
            op, req = parse(packet['command'])
            if op == 'execute':
                commands.append((req, now))
                executor.submit(req, now, feedback)
                if req.turn == 'HEADING':
                    assert advance and run.completed_ms == 3000
                    assert req.target_yaw_deg == pytest.approx(48.)
            elif op == 'heartbeat':
                executor.heartbeat(req['command_id'], req['sequence'], now, req.get('forward_ms'))
        sent.clear()
        if desired == 0.:
            assert advance
        if desired and len(commands) == 1:
            assert not advance
        if desired is not None and len(commands) == 2:
            assert advance  # No further surface wait during the turn.
        if desired is None and advance:
            break
    assert [(c.forward_ms, c.turn) for c, _ in commands] == [(1000,'NONE'), (0,'HEADING'), (1000,'NONE')]
    assert run.completed_ms == 4000 and executor.phase == 'DONE' and advance


def test_ownership_freshness_and_cancel_during_unacknowledged_execute():
    sent = []
    run = PairedRun(state(), 0., 'one', 0., sent.append)
    run.distance = .1
    run.step(state(), 0., 0.)
    run.stop(.01)
    assert [p['command']['op'] for p in sent] == ['execute','stop']
    assert all(p['owner'] == 'coverage/one' and p['command']['command_id'] == 1 for p in sent)
    for bad, now in [(state(), .4), (state(.1, session='other'), .1),
                     (state(.1, feedback_fresh=False), .1), (state(.7), .7),
                     (state(.1, command_id=1, command_session='under', owner=run.owner, phase='FAULT'),.1)]:
        with pytest.raises(ValueError):
            run.step(bad, now, 0.)


def test_reversed_first_leg_guides_underwater_heading_and_credit():
    follower = Follower([Segment((0., 0.), (2., 0.), 'work')])
    follower.start((2., 0.))
    leg = follower.current
    sent = []
    run = PairedRun(state(), 0., 'reverse', 0., sent.append)
    assert run.step(state(), 0., leg.yaw)
    assert sent[-1]['command']['target_yaw_deg'] == pytest.approx(-168.)
    run.surface_forward = True
    run.progress(leg, (2., 0.))
    run.progress(leg, (1.90, 0.))
    assert run.earned_ms == 1000

"""Generic follow endpoint for the black and blue underwater models.

Linux uses the fleet native C fixture; Windows audit may substitute its ARM runner.
No test opens serial hardware or runs motors.
"""
import importlib.util
from pathlib import Path
import shutil
from types import SimpleNamespace
from unittest.mock import Mock
import pytest


@pytest.fixture(scope='module')
def boards():
    if not shutil.which('gcc'):
        pytest.skip('native C test requires gcc; ARM audit runner can supply this fixture')
    path=Path(__file__).with_name('test_fleet.py')
    spec=importlib.util.spec_from_file_location('follow_firmware_fixture',path)
    mod=importlib.util.module_from_spec(spec);spec.loader.exec_module(mod)
    return mod


def start(boards, model, tmp_path, standalone=False):
    from h7_rs485_bridge.follow import FollowBridge
    from under_bridge.router import Router
    r=boards.Rig(model,tmp_path);r.run(5400)
    if standalone:
        r.peers.pop(1);r.run(3500)
    b=SimpleNamespace(under_gateway=SimpleNamespace(under=r.under,router=Router(r.under)),link=r.link,
                      p={'output_enabled':True},create_publisher=Mock(),create_subscription=Mock())
    f=FollowBridge(b);r.link.before_reply=f.before_reply
    assert f.snapshot(r.ms/1000)['ready']
    return r,f


def send(r,f,turn='RIGHT_90',duration=400,command_id=1):
    d=dict(version=1,op='execute',session=r.under.session,command_id=command_id,forward_ms=duration,
           forward_speed_percent=20,turn=turn,turn_speed_percent=15)
    f.receive(d,r.ms/1000)
    assert f.result['code']=='ACCEPTED', f.snapshot(r.ms/1000)
    return d


def step(r,f,duration=20,heartbeat=True):
    if heartbeat and f.executor.active:
        f.receive(dict(version=1,op='heartbeat',session=r.under.session,
                       command_id=f.executor.command.command_id,sequence=r.ms),r.ms/1000)
    r.run(duration)
    f.tick(r.ms/1000)


@pytest.mark.parametrize('model',[1,2])
@pytest.mark.parametrize('standalone',[False,True])
def test_forward_turn_complete_then_wait(boards,model,standalone,tmp_path):
    r,f=start(boards,model,tmp_path,standalone)
    d=send(r,f); yaw=0; phases=set();forward_seen=False
    for _ in range(450):
        if f.executor.phase=='TURNING' and r.ms % 100 == 0:
            yaw=max(-9000,yaw-500);r.peers[2].lib.Test_Imu(1,yaw)
        step(r,f)
        phases.add(f.executor.phase)
        forward_seen |= (r.under.feedback or {}).get('acknowledged_target',{}).get('direction')=='forward'
        if not f.executor.active:break
    assert f.executor.phase=='DONE',f.snapshot(r.ms/1000)
    assert forward_seen and {'FORWARD','TURNING','VERIFY_TURN'} <= phases
    assert f.executor.elapsed==400 and r.under.direction=='stop'
    f.receive(d,r.ms/1000);assert f.result['code']=='DUPLICATE'
    for _ in range(15):step(r,f)
    assert f.executor.phase=='DONE' and r.under.direction=='stop'
    send(r,f,turn='NONE',duration=100,command_id=2)
    assert abs(f.executor.heading+90)<.1
    for _ in range(100):
        step(r,f)
        if not f.executor.active:break
    assert f.executor.phase=='DONE'


def test_heartbeat_expiry_stops_and_repeated_command_cannot_restart(boards,tmp_path):
    r,f=start(boards,1,tmp_path);d=send(r,f,turn='NONE',duration=5000)
    for _ in range(65):step(r,f,heartbeat=False)
    assert f.executor.phase=='FAULT' and r.under.direction=='stop'
    f.receive(d,r.ms/1000)
    assert f.result['code']=='REJECTED'  # Stop changed the session.


def test_manual_takeover_and_invalid_packet(boards,tmp_path):
    r,f=start(boards,2,tmp_path);send(r,f,turn='NONE',duration=5000)
    for _ in range(10):step(r,f)
    router=f.b.under_gateway.router
    router.handle_batch([{'bad':'packet'}],r.ms/1000)
    assert f.executor.active and router.error
    router.handle(dict(control_session=r.under.session,direction='left',speed_percent=15),r.ms/1000)
    assert f.executor.phase=='CANCELLED' and r.under.direction=='stop'


def test_surface_corrections_do_not_change_under_target(boards,tmp_path):
    r,f=start(boards,1,tmp_path);send(r,f,turn='NONE',duration=1000)
    for direction in ('forward','left','right','stop'):
        r.surface.command(dict(control_session=r.surface.session,direction=direction,speed_percent=20),r.ms/1000)
        for _ in range(5):step(r,f)
        assert f.executor.active and f.executor.heading==0


def test_imu_loss_cancels_without_recovery(boards,tmp_path):
    r,f=start(boards,1,tmp_path);send(r,f,turn='NONE',duration=5000)
    for _ in range(10):step(r,f)
    r.peers[2].lib.Test_Imu(0,0)
    for _ in range(60):step(r,f)
    assert f.executor.phase=='FAULT' and r.under.direction=='stop'
    r.peers[2].lib.Test_Imu(1,0)
    for _ in range(60):step(r,f)
    assert f.executor.phase=='FAULT' and r.under.direction=='stop'


def test_rc_takeover_cancels_generic_follow(boards,tmp_path):
    r,f=start(boards,1,tmp_path);send(r,f,turn='NONE',duration=5000)
    for _ in range(20):step(r,f)
    for _ in range(30):
        r.peers[1].lib.Test_RC(1500,1500,1500,1950,r.ms)
        step(r,f)
    assert f.executor.phase=='FAULT'
    for _ in range(280):
        r.peers[1].lib.Test_RC(1500,1500,1500,1500,r.ms)
        step(r,f)
    assert f.executor.phase=='FAULT' and r.under.direction=='stop'


@pytest.mark.parametrize("model", [1, 2])
def test_paired_coverage_credits_and_oblique_turn_on_shared_bus(boards, model, tmp_path):
    import math
    from h7_surface_coverage.paired import PairedRun

    rig, bridge = start(boards, model, tmp_path)
    wire = []
    now = rig.ms/1000
    def send(packet):
        wire.append(packet["command"])
        bridge.dispatch(packet, rig.ms/1000)
    pair = PairedRun(bridge.snapshot(now), now, "paired-test", 0., send)
    pair.distance = .1
    turned = False
    yaw = 0
    for i in range(500):
        now = rig.ms/1000
        if i == 20:
            pair.distance = .34
        heading = 0. if i < 30 else math.radians(36.)
        if turned:
            heading = None
        permitted = pair.step(bridge.snapshot(now), now, heading)
        if heading and not any(c.get("turn") == "HEADING" for c in wire):
            assert not permitted
        if bridge.executor.phase == "TURNING" and i % 3 == 0:
            yaw = min(3600, yaw+300)
            rig.peers[2].lib.Test_Imu(1,yaw)
        if bridge.executor.command and bridge.executor.command.turn == "HEADING":
            assert pair.completed_ms == 3000
            if bridge.executor.phase == "DONE":
                turned = True
        if heading is None and permitted:
            break
        rig.run(20)
        bridge.tick(rig.ms/1000)
    assert turned and permitted and bridge.executor.phase == "DONE"
    assert any(c.get("op") == "heartbeat" and c.get("forward_ms") == 3000 for c in wire)
    assert bridge.under.direction == "stop" and abs(yaw-3600) <= 300

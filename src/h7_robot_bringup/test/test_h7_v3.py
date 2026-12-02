"""Shared bus migration: command ranges, authority and old-wire rejection."""
import pytest
from h7_robot_bringup.h7_control import ControlLease, Command
from h7_bus_bridge.protocol import Stream, DIRECTIONS, MODES
from h7_fixture import ready_session, event


def test_rc_takeover_revokes_lease_and_requires_new_nano_handshake():
    boat,now=ready_session();core=ControlLease(boat,True)
    token,_=core.acquire('cleaning',now);assert token
    old=boat.session
    boat.receive_status(event(epoch=2,source='RC'),now+.05)
    core.tick(now+.05,1_050_000_000)
    assert not core.token and not boat.ready and boat.build_command(now+.05).flags==0
    with pytest.raises(ValueError):
        boat.command(dict(control_session=old,direction='forward'),now+.06)
    boat.receive_status(event(epoch=3,armed=False),now+.1)
    for i in range(6):
        at=now+.15+i*.1;c=boat.build_command(at);boat.sent_command(c,at)
        boat.receive_status(event(c.sequence,epoch=3),at+.01)
    assert boat.ready and boat.direction=='stop' and not core.token


def test_all_percentages_directions_and_modes_encode_directly():
    boat,now=ready_session()
    for speed in range(101):
        for mode in MODES:
            for direction in DIRECTIONS:
                boat.command(dict(control_session=boat.session,direction=direction,
                                  drive_mode=mode,speed_percent=speed),now)
                c=boat.build_command(now)
                assert c.speed==(speed if direction!='stop' else 0)
                assert c.direction==(DIRECTIONS.index(direction) if speed else 0)
                assert c.mode==MODES.index(mode) and len(c.pack())==20


def test_old_protocol_frames_never_authorize_or_generate_replies():
    stream=Stream()
    assert stream.feed(b'CTRL,4,obsolete\r\n',.01)==[]


def test_manual_and_ros_integer_percentages():
    boat,now=ready_session();core=ControlLease(boat,True);token,_=core.acquire('test',now)
    for speed in range(101):
        assert core.accept(Command(token,speed,1_000_000_000,1_100_000_000,
                                   1,speed,1,False,0.,False,0.),now,1_000_000_000)
        assert boat.build_command(now).speed==speed

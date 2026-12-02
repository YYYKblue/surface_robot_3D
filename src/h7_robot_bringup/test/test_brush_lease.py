"""Paired brush intent and task deadlines preserved across the 0x41 migration."""
from h7_robot_bringup.h7_control import ControlLease, Command
from h7_fixture import ready_session, event


def test_zero_percent_brush_on_is_retained_as_local_intent():
    boat,now=ready_session(brush_supported=True)
    for percent in (-100,-30,0,30,100):
        boat.command(dict(control_session=boat.session,brush_on=True,brush_percent=percent),now)
        c=boat.build_command(now);boat.sent_command(c,now)
        boat.receive_status(event(c.sequence),now+.01)
        assert boat.ready and boat.brush_on and c.brush==percent
        assert boat.feedback['acknowledged_target']['brush_percent']==percent
        assert not boat.feedback['output_feedback_available']


def test_ros_brush_lease_expires_all_outputs():
    boat,now=ready_session(brush_supported=True)
    lease=ControlLease(boat,True);token,_=lease.acquire('brush-test',now)
    assert lease.accept(Command(token,0,1_000_000_000,1_100_000_000,
                                0,20,1,True,-30.,False,0.),now,1_000_000_000)
    assert boat.build_command(now).brush==-30
    lease.tick(now+.101,1_101_000_000)
    assert not lease.token and boat.build_command(now+.101).brush==0


def test_brush_on_zero_blocks_task_acquisition():
    boat,now=ready_session(brush_supported=True)
    boat.command(dict(control_session=boat.session,brush_on=True,brush_percent=0),now)
    assert not ControlLease(boat,True).acquire('task',now)[0]

"""Shared V3 status and neutral-handshake fixtures."""
from h7_robot_bringup.h7_session import H7Session


def event(ack=0, epoch=1, armed=True, source="NANO", result=None):
    return dict(boot_id=10, epoch=epoch, ack_seq=ack, source=source,
                armed=armed, motor_ready=True, rc_armed=source=="RC", flags=2 | (4 if armed else 0),
                result=result or ("RC" if source=="RC" else "OK" if armed else "WAIT_NEUTRAL"),
                protocol_version=0x41, stm32_ms=10000,
                output_feedback_available=False)


def ready_session(brush_supported=False, low_speed=20):
    b = H7Session(brush_supported, low_speed)
    b.open(10.)
    b.receive_status(event(armed=False),10.)
    for i in range(9):
        now=10.+i*.1
        c=b.build_command(now)
        b.sent_command(c,now)
        b.receive_status(event(c.sequence,armed=i>=3),now+.01)
    assert b.ready,b.error
    return b,now+.01

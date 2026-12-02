"""Exercise Nano against both production C schedulers, arbiters and motor implementations."""
import ctypes
import shutil
import struct
import subprocess
import sys
from pathlib import Path
import pytest
from h7_bus_bridge.protocol import Frame, Stream, decode, encode, status, telemetry
from h7_bus_bridge.transport import SerialLink
from h7_robot_bringup.h7_session import H7Session
from h7_robot_bringup.h7_control import ControlLease, Command as TaskCommand
from under_bridge.under import Under
from v3_fixture import V3_SRC

sys.path.insert(0, str(V3_SRC / 'H7_boat_nano_bradge'))
from nano_bridge.f1 import F1


class Peer:
    def __init__(self, node, directory):
        board = V3_SRC/('H7_boat' if node == 1 else 'H7_under')
        out = directory/f'peer{node}.so'
        (directory/'stm32h7xx_hal.h').write_text('#include <stdint.h>\ntypedef struct {int unused;} UART_HandleTypeDef;\n')
        subprocess.run(['gcc', '-shared', '-fPIC', '-std=c99', '-O1', '-Wall', '-Wextra',
                        '-Wno-misleading-indentation', f'-DBUS_NODE={node}', f'-I{directory}',
                        *[f'-I{board/d}' for d in ('Communication/Inc','Motor/Inc','Sensors/Inc')],
                        *[str(board/'Communication/Src'/f'{n}.c') for n in
                          ('bus_protocol','bus_app','host_control','remote_control','rc_input','sbus_protocol')],
                        *([str(board/'Motor/Src/heading_hold.c')] if node == 2 else []),
                        str(board/'Sensors/Src/imu.c'), str(board/'Motor/Src/motor.c'), str(Path(__file__).with_name('native_port.c')),
                        '-o', str(out)], check=True)
        self.lib = ctypes.CDLL(str(out))
        self.lib.Test_Init()
        self.boot = node

    def advance(self, ms):
        self.lib.Test_Advance(ms)
        buf = ctypes.create_string_buffer(512)
        n = self.lib.Test_Read(buf)
        return buf.raw[:n]

    def inject(self, wire, ms):
        self.lib.Test_Inject(wire, len(wire), ms)


class Wire:
    out_waiting = 0
    def __init__(self):
        self.rx = bytearray()
        self.sent = []
    def read(self, n):
        data = bytes(self.rx[:n]); del self.rx[:n]; return data
    def write(self, data):
        self.sent.append(bytes(data)); return len(data)
    def reset_input_buffer(self):
        self.rx.clear()
    def reset_output_buffer(self):
        pass
    def close(self):
        pass


class Rig:
    def __init__(self, directory, model=H7Session):
        self.surface, self.under = Peer(1,directory), Peer(2,directory)
        self.time = 0
        self.wire = Wire()
        self.boat, self.robot = model(), Under()
        self.link = SerialLink(dict(port='/nonexistent-test-port', baud=115200), self.boat,
                               lambda **kw: self.wire, under=self.robot, clock=lambda:self.time/1000)
        self.link.open(0)
        self.events = []
        self.rc = None
        self.drop_under = False
        self.drop_surface = False
        self.replies = []

    def run(self, duration):
        for ms in range(self.time+1,self.time+duration+1):
            self.time = ms
            if self.rc and ms % 20 == 0:
                self.surface.lib.Test_RC(*self.rc,ms)
            due = [e for e in self.events if e[0] <= ms]
            self.events = [e for e in self.events if e[0] > ms]
            for _,dst,wire in due:
                if dst == 3:
                    self.wire.rx.extend(wire)
                else:
                    if not (dst == 1 and self.drop_surface):
                        (self.surface if dst==1 else self.under).inject(wire,ms)
            for node,peer in ((1,self.surface),(2,self.under)):
                if node == 1 and self.drop_surface:
                    continue
                wire = peer.advance(ms)
                if wire:
                    f = decode(wire)
                    if self.drop_under and node==2:
                        continue
                    duration = (len(wire)*10*1000+115199)//115200
                    # One physical bus: every other station sees the frame,
                    # including underwater observing type 03 and surface type 05.
                    for dst in (1,2,3):
                        if dst != node:
                            self.events.append((ms+duration,dst,wire))
            self.link.step(ms/1000)
            for wire in self.wire.sent:
                f=decode(wire)
                assert (f.type,f.src,f.dst,len(wire)) in ((4,3,1,66),(6,3,2,46))
                assert f.payload[-2:] == bytes(2)
                self.replies.append(f)
                duration = (len(wire)*10*1000+115199)//115200
                for dst in (1,2):
                    self.events.append((ms+duration,dst,wire))
            self.wire.sent.clear()


@pytest.fixture
def rig(request, tmp_path):
    if not shutil.which('gcc'):
        pytest.skip('gcc required for production C integration')
    yield Rig(tmp_path, model=getattr(request, "param", H7Session))


def command(model, direction, now):
    model.command(dict(target='h7' if model.bus_node==2 else 'f1',
                       control_session=model.session,direction=direction,speed_percent=40),now)


@pytest.mark.parametrize("rig", [H7Session, F1], indirect=True)
def test_handshake_motion_stop_and_no_sensor_dependency(rig):
    rig.run(4200)
    assert rig.boat.ready and rig.robot.ready
    assert rig.boat.stop_confirmed and rig.robot.stop_confirmed
    assert not any(k in rig.boat.feedback for k in ('yaw','imu','target_pwm'))
    command(rig.boat,'forward',4.2);command(rig.robot,'forward',4.2)
    rig.run(450)
    assert rig.surface.lib.Test_Output(0)!=1500
    assert rig.under.lib.Test_Output(0)>0
    assert rig.robot.feedback['acknowledged_target']['direction']=='forward'
    rig.boat.stop(4.65);rig.robot.stop(4.65)
    # A local stop starts a new 300 ms neutral handshake across poll boundaries.
    rig.run(600)
    assert rig.boat.stop_confirmed and rig.robot.stop_confirmed
    assert rig.surface.lib.Test_Output(0)==1500
    assert rig.under.lib.Test_Output(0)==0


def test_remote_takeover_and_return_never_restore_task(rig):
    rig.run(4200)
    lease=ControlLease(rig.boat,True)
    token,_=lease.acquire('cleaning',4.2)
    assert token
    # Remote left stick affects surface only; the underwater right stick stays centered.
    rig.rc=(1500,1500,1500,1500);rig.run(400)
    old=rig.boat.session
    rig.surface.lib.Test_RC(1500,1950,1500,1500,rig.time)
    # Directly set surface sticks only; raw underwater stick channels are centered below.
    rig.rc=None
    rig.run(160)
    assert rig.boat.source=='RC' and rig.boat.session!=old
    assert rig.robot.source=='NANO' and rig.robot.ready
    lease.tick(rig.time/1000,rig.time*1000000)
    assert not lease.token
    rig.boat.stop(rig.time/1000)
    rig.run(100)
    assert rig.boat.source=='RC'  # Ordinary stop never sends emergency flags.
    rig.rc=(1500,1500,1500,1500)
    rig.run(5700)
    assert rig.boat.ready and rig.boat.direction=='stop' and not lease.token
    with pytest.raises(ValueError):
        rig.boat.command(dict(control_session=old,direction='forward',speed_percent=20),rig.time/1000)


def test_underwater_timeout_independent_of_surface(rig):
    rig.run(4200)
    command(rig.robot,'forward',4.2)
    rig.run(200)
    rig.drop_under=True
    rig.run(500)
    assert rig.boat.ready
    assert not rig.robot.ready and rig.robot.direction=='stop'
    rig.drop_under=False
    rig.run(900)
    assert rig.robot.ready and rig.robot.direction=='stop'


def test_stream_crc_resync_and_partial_timeout():
    f=Frame(4,3,1,9,12,25,bytes(44));wire=encode(f)
    bad=bytearray(wire);bad[-1]^=1
    stream=Stream()
    assert stream.feed(b'garbage'+bad+wire[:15],0)==[]
    assert stream.feed(wire[15:],.001)==[f]
    assert stream.feed(wire[:15],.002)==[]
    assert stream.feed(wire[15:],.040)==[]
    assert stream.feed(wire,.041)==[f]


def test_no_unsolicited_or_backlogged_transmission():
    wire=Wire();now=[0.]
    model=H7Session();link=SerialLink(dict(port='/test',baud=115200),model,lambda **kw:wire,clock=lambda:now[0])
    link.open(0)
    for i in range(100):
        now[0]=i*.01;link.step(now[0])
    assert not wire.sent
    p=bytearray(52);struct.pack_into('<II',p,4,10,1);struct.pack_into('<H',p,24,2)
    # Buffered polls delivered together cannot establish a 500 ms fresh observation window.
    wire.rx.extend(b''.join(encode(Frame(3,1,3,10,i,i*100,bytes(p))) for i in range(10)))
    link.step(now[0]);assert not wire.sent


def test_under_remote_does_not_revoke_surface(rig):
    rig.run(4200)
    rig.rc=(1500,1500,1500,1500);rig.run(400)
    boat_token=rig.boat.session;under_token=rig.robot.session
    rig.rc=(1500,1500,1500,1950);rig.run(200)
    assert rig.robot.source=='RC' and not rig.robot.ready and rig.robot.session!=under_token
    assert rig.boat.source=='NANO' and rig.boat.ready and rig.boat.session==boat_token
    rig.robot.stop(rig.time/1000);rig.run(400)
    assert rig.under.lib.Test_Output(0)>0
    rig.rc=(1500,1500,1500,1500);rig.run(5700)
    assert rig.robot.ready and rig.robot.direction=='stop'


def test_boat_groups_all_directions_and_signed_aux_preserved(rig):
    rig.run(4200)
    for mode,active in (('front_two_wheel',(0,1)),('rear_two_wheel',(2,3)),('four_thruster',(0,1,2,3))):
        for direction,offsets in (('forward',(-200,200,-200,200)),('reverse',(200,-200,200,-200)),
                                  ('left',(200,200,200,200)),('right',(-200,-200,-200,-200))):
            rig.boat.command(dict(control_session=rig.boat.session,direction=direction,drive_mode=mode,speed_percent=40),rig.time/1000)
            rig.run(450)
            assert [rig.surface.lib.Test_Output(i) for i in range(4)]==[1500+(offsets[i] if i in active else 0) for i in range(4)]
    rig.boat.stop(rig.time/1000);rig.run(500)
    rig.boat.command(dict(control_session=rig.boat.session,brush_on=True,brush_percent=35),rig.time/1000)
    rig.boat.command(dict(control_session=rig.boat.session,thrust_percent=-30),rig.time/1000)
    rig.run(450)
    assert rig.surface.lib.Test_Brush()==35 and rig.surface.lib.Test_Output(4)==1380
    rig.boat.command(dict(control_session=rig.boat.session,brush_on=True,brush_percent=-35),rig.time/1000)
    rig.run(400);assert rig.surface.lib.Test_Brush()==0
    rig.run(1100);assert rig.surface.lib.Test_Brush()==35


def test_lease_checked_after_status_and_before_current_reply(rig):
    rig.run(4200)
    lease=ControlLease(rig.boat,True);token,_=lease.acquire('cleaning',4.2)
    rig.link.before_reply=lambda now:lease.tick(now,int(now*1e9))
    assert lease.accept(TaskCommand(token,0,4_200_000_000,4_350_000_000,
                                    1,40,1,True,35.,True,-30.),4.2,4_200_000_000)
    rig.run(300)
    assert not lease.token and rig.boat.direction=='stop'
    assert rig.boat.brush_requested==rig.boat.thrust_requested==0
    rig.run(300)
    assert rig.surface.lib.Test_Output(0)==1500 and rig.surface.lib.Test_Brush()==0


def test_duplicate_poll_and_partial_write_never_replay_motion():
    from h7_bus_bridge.protocol import Command
    wire=Wire();now=[0.]
    model=F1();link=SerialLink(dict(port='/test',baud=115200),model,lambda **kw:wire,clock=lambda:now[0]);link.open(0)
    p=bytearray(52);struct.pack_into('<II',p,4,10,1);struct.pack_into('<H',p,24,2)
    for i in range(7):
        now[0]=i*.1;last=encode(Frame(3,1,3,10,i,round(now[0]*1000),bytes(p)))
        wire.rx.extend(last);link.step(now[0])
    assert wire.sent
    count=len(wire.sent);wire.rx.extend(last);link.step(now[0]);assert len(wire.sent)==count
    model.ready=True;model.direction='forward';model.speed=40
    wire.write=lambda data:3
    now[0]=.7;wire.rx.extend(encode(Frame(3,1,3,10,7,700,bytes(p))));link.step(.7)
    assert link.port is None and not model.ready and model.direction=='stop'

def test_loss_of_imu_during_forward_requires_new_operator_command(rig):
    rig.run(4200)
    command(rig.robot, 'forward', 4.2)
    rig.run(200)
    assert rig.under.lib.Test_Output(0) > 0
    token = rig.robot.session
    rig.under.lib.Test_Imu(0, 0)
    for _ in range(7):
        if rig.robot.ready and rig.robot.session == token:
            command(rig.robot, 'forward', rig.time/1000)
        rig.run(100)
    assert rig.under.lib.Test_Output(0) == 0
    assert rig.robot.session != token and rig.robot.direction == 'stop'
    assert rig.boat.ready
    rig.under.lib.Test_Imu(1, 0)
    rig.run(750)
    assert rig.robot.stop_confirmed and rig.under.lib.Test_Output(0) == 0


def test_surface_task_holds_output_through_bus_silence_and_receives_latest_command(rig, monkeypatch):
    rig.run(4200)
    lease = ControlLease(rig.boat, True)
    token, _ = lease.acquire("cleaning", 4.2)
    sequence = 0

    def drive(direction, intervals):
        nonlocal sequence
        for _ in range(intervals):
            now_ns = rig.time * 1_000_000
            cmd = TaskCommand(token, sequence, now_ns, now_ns + 150_000_000,
                              direction, 40 if direction else 0, 1, False, 0, False, 0)
            assert lease.accept(cmd, rig.time / 1000, now_ns)
            sequence += 1
            rig.run(50)

    drive(1, 10)
    moving = rig.surface.lib.Test_Output(0)
    assert moving != 1500
    original_read = rig.wire.read

    def discard(n):
        original_read(n)
        return b""

    with monkeypatch.context() as patch:
        patch.setattr(rig.wire, "read", discard)
        drive(0, 18)
        assert not rig.boat.snapshot(rig.time / 1000)["serial_connected"]
        assert rig.surface.lib.Test_Output(0) == moving

    drive(0, 20)
    assert lease.token == token and rig.boat.stop_confirmed
    assert rig.surface.lib.Test_Output(0) == 1500

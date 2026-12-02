"""Run each delivered firmware's production bus, arbiter and motor code against Nano."""
import ctypes
from pathlib import Path
import subprocess

import pytest

from h7_rs485_bridge.bridge import FleetLink, Surface
from h7_rs485_bridge.selection import Underwater
from h7_rs485_bridge.protocol import decode

FIRMWARE = Path(__file__).resolve().parents[5] / 'firmware'
COMMON_IO = Path(__file__).resolve().parents[1] / 'rs485/test/native_port.c'


class Board:
    def __init__(self, model, directory):
        firmware = ('surface/H7_boat', 'underwater/black/H7_under',
                    'underwater/blue/H7_under_blue')
        fw = FIRMWARE / firmware[model]
        sources = [fw/'Communication/Src'/f'{name}.c' for name in
                   ('bus_protocol', 'bus_app', 'host_control', 'node_service', 'remote_control', 'rc_input', 'sbus_protocol')]
        sources += [fw/'Sensors/Src/imu.c', fw/'Motor/Src/motor.c', COMMON_IO]
        if model:
            sources.append(fw/'Motor/Src/heading_hold.c')
        (directory/'stm32h7xx_hal.h').write_text('#pragma once\n#include <stdint.h>\ntypedef struct {int x;} UART_HandleTypeDef;\n')
        library = directory/f'board{model}.so'
        subprocess.run(['gcc', '-shared', '-fPIC', '-std=c99', '-Wl,-z,defs', '-O1',
                        f'-DBUS_NODE={2 if model else 1}', *(['-DFLEET_BLUE'] if model == 2 else []),
                        f'-I{directory}', *[f'-I{fw/d}' for d in ('Communication/Inc', 'Motor/Inc', 'Sensors/Inc')],
                        *sources, Path(__file__).with_name('sensor_port.c'), '-lm', '-o', library], check=True)
        self.lib = ctypes.CDLL(str(library))
        self.lib.Test_Init()

    def advance(self, ms):
        self.lib.Test_Advance(ms)
        buf = ctypes.create_string_buffer(512)
        size = self.lib.Test_Read(buf)
        return buf.raw[:size]


class Wire:
    in_waiting = out_waiting = 0

    def __init__(self):
        self.rx = bytearray()
        self.tx = []

    def read(self, count):
        data = bytes(self.rx[:count])
        del self.rx[:count]
        return data

    def write(self, data):
        self.tx.append(bytes(data))
        return len(data)

    def reset_input_buffer(self):
        self.rx.clear()


class Rig:
    def __init__(self, model, directory, selected='auto'):
        self.peers = {1: Board(0, directory), 2: Board(model, directory)}
        self.ms = 0
        self.pending = []
        self.wire = Wire()
        self.surface = Surface()
        self.under = Underwater(selected)
        self.link = FleetLink(dict(port='/unused-fleet-test', baud=115200), self.surface, lambda **_: self.wire,
                              under=self.under, clock=lambda: self.ms / 1000)
        self.link.open(0)

    def broadcast(self, source, data):
        due = self.ms + (len(data)*10000+115199)//115200
        self.pending.append((due, source, data))

    def run(self, duration):
        for _ in range(duration):
            self.ms += 1
            for due, source, data in self.pending[:]:
                if due > self.ms:
                    continue
                self.pending.remove((due, source, data))
                for addr, peer in self.peers.items():
                    if addr != source:
                        peer.lib.Test_Inject(data, len(data), self.ms)
                if source != 3:
                    self.wire.rx.extend(data)
            for addr, peer in self.peers.items():
                data = peer.advance(self.ms)
                if data:
                    self.broadcast(addr, data)
            self.link.step(self.ms/1000)
            for data in self.wire.tx:
                frame = decode(data)
                assert (frame.type, len(frame.payload)) in ((4, 68), (6, 48))
                assert frame.payload[-24:] == bytes(24)
                self.broadcast(3, data)
            self.wire.tx.clear()

    def move(self, device):
        device.command(dict(control_session=device.session, direction='forward', speed_percent=20), self.ms/1000)


@pytest.mark.parametrize('model', [1, 2])
def test_shared_and_standalone(model, tmp_path):
    rig = Rig(model, tmp_path)
    rig.run(5400)
    assert rig.link.master == 1 and rig.surface.ready and rig.under.ready
    assert rig.under.feedback['model_id'] == model
    rig.move(rig.surface)
    rig.move(rig.under)
    rig.run(490)
    assert rig.surface.feedback['acknowledged_target']['direction'] == 'forward'
    assert rig.under.feedback['acknowledged_target']['speed_percent'] == 20
    assert rig.peers[1].lib.Test_Output(0) != 1500
    assert rig.peers[2].lib.Test_Output(0) == (1600 if model == 2 else 20)
    if model == 2:
        assert rig.peers[2].lib.Test_Output(1) == 1400
    token = rig.under.session
    surface = rig.peers.pop(1)
    rig.run(3200)
    assert rig.link.master == 2 and rig.under.ready and not rig.surface.ready
    assert token != rig.under.session and rig.under.direction == 'stop'
    assert rig.under.feedback['acknowledged_target']['direction'] == 'stop'
    rig.move(rig.under)
    rig.run(500)
    assert rig.under.feedback['acknowledged_target']['direction'] == 'forward'
    rig.peers[1] = surface
    rig.run(5000)
    assert rig.link.master == 1 and rig.surface.ready and rig.under.ready
    assert rig.under.feedback['acknowledged_target']['direction'] == 'stop'


def test_replace_underwater_model_with_same_boot(tmp_path):
    rig = Rig(1, tmp_path)
    rig.run(5000)
    old = rig.under.session
    boot = rig.under.bus_boot
    surface_session = rig.surface.session
    rig.peers[2] = Board(2, tmp_path)
    rig.run(1800)
    assert rig.under.ready and rig.under.bus_boot == boot
    assert rig.under.snapshot(rig.ms/1000)['motor_profile'] == 'blue_esc'
    assert old != rig.under.session and surface_session == rig.surface.session
    with pytest.raises(ValueError, match='stale'):
        rig.under.command(dict(control_session=old, direction='forward', speed_percent=20), rig.ms/1000)
    assert rig.peers[2].lib.Test_Output(0) == 1500


def test_report_integrity_and_protocol_isolation():
    from h7_bus_bridge import protocol as v3
    from h7_rs485_bridge import protocol as v4

    old = v3.encode(v3.Frame(5, 2, 3, 1, 1, 20, bytes(24)))
    header = bytearray(40)
    header[:8] = bytes((1, 0, 0, 0, 1, 0, 0, 0))
    header[24] = 7
    header[28] = 2
    frame = v3.Frame(5, 2, 3, 1, 2, 21, bytes(header))
    wire = v4.encode(frame)
    corrupt = bytearray(wire)
    corrupt[-1] ^= 1
    stream = v4.Stream()
    assert stream.feed(old + corrupt + wire[:13], 0) == []
    assert stream.feed(wire[13:], .005) == [frame]
    assert v4.telemetry(frame)[1]['model'] == 'under_blue'
    for kind, src, dst, size in ((2, 2, 1, 44), (5, 2, 3, 40)):
        assert v4.layout(kind, src, dst, size)
        assert not v4.layout(kind, src, dst, size + 192)
    header[28] = 3
    with pytest.raises(ValueError, match='identity'):
        v4.report(header)
    header[28] = 1
    header[29] = 1
    with pytest.raises(ValueError, match='capabilities'):
        v4.report(header)


def test_selected_bridge_rejects_other_robot_and_recovers(tmp_path):
    rig = Rig(1, tmp_path, selected='blue')
    rig.run(5200)
    assert rig.surface.ready and not rig.under.ready and rig.under.feedback is None
    assert rig.under.snapshot(rig.ms/1000)['motor_profile'] == 'unknown'
    with pytest.raises(ValueError):
        rig.move(rig.under)
    loopback = rig.peers.pop(1)
    rig.run(2700)
    assert rig.link.master == 2 and not rig.under.ready
    rig.peers[1] = loopback
    rig.peers[2] = Board(2, tmp_path)
    rig.run(5500)
    assert rig.surface.ready and rig.under.ready
    assert rig.under.snapshot(rig.ms/1000)['motor_profile'] == 'blue_esc'

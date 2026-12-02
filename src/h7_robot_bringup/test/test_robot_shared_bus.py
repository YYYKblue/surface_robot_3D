"""Source startup: one real PTY, both production C boards, both existing UI endpoints."""
import json
import os
from pathlib import Path
import pty
import signal
import socket
import subprocess
import threading
import time
import pytest
import yaml
import websocket
from h7_rs485_bridge.protocol import Stream, decode, encode


@pytest.mark.parametrize('model', [1, 2], ids=['black', 'blue'])
def test_source_startup_controls_both_boards_on_one_bus(monkeypatch, tmp_path, model):
    src=Path(__file__).resolve().parents[2]
    fixture_dir = src/'h7_rs485_bridge/surface/H7_boat_nano_bradge/test'
    monkeypatch.syspath_prepend(str(fixture_dir))
    from test_fleet import Board
    surface,under=Board(0,tmp_path),Board(model,tmp_path)
    master,slave=pty.openpty();path=os.ttyname(slave);os.close(slave);os.set_blocking(master,False)
    quit_peer=threading.Event();errors=[];started=time.monotonic()
    def run_peer():
        parser=Stream();events=[];last=0
        try:
            while not quit_peer.is_set():
                now=round((time.monotonic()-started)*1000)
                try:wire=os.read(master,4096)
                except (BlockingIOError,OSError):wire=b''
                for f in parser.feed(wire,now/1000):
                    assert (f.type,f.src,f.dst) in ((4,3,1),(6,3,2))
                    data=encode(f);duration=(len(data)*10000+115199)//115200
                    events.append((now+duration,3,data))
                for ms in range(last+1,now+1):
                    due=[e for e in events if e[0]<=ms];events=[e for e in events if e[0]>ms]
                    for _,dst,data in due:
                        # dst here identifies the sender on the shared wire.
                        if dst != 1:surface.lib.Test_Inject(data,len(data),ms)
                        if dst != 2:under.lib.Test_Inject(data,len(data),ms)
                        # Host sees every frame on the shared half-duplex bus.
                        if data[4]!=3:
                            try:os.write(master,data)
                            except OSError:pass
                    for node,peer in ((1,surface),(2,under)):
                        data=peer.advance(ms)
                        if data:
                            f=decode(data);duration=(len(data)*10000+115199)//115200
                            events.append((ms+duration,node,data))
                last=now;time.sleep(.001)
        except BaseException as error:errors.append(error)
    reserved=[];ports=[]
    for _ in range(2):
        sock=socket.socket();sock.bind(('127.0.0.1',0));reserved.append(sock);ports.append(sock.getsockname()[1])
    for sock in reserved:sock.close()
    boat_config=tmp_path/'boat.yaml'
    boat_config.write_text(yaml.safe_dump({'pool_h7_bridge':{'ros__parameters':dict(
        serial_port=path, baud=115200)}}))
    under_config=tmp_path/'under.json'
    under_config.write_text(json.dumps(dict(network=dict(enabled=True,bind='127.0.0.1', port=ports[1]),
        h7=dict(enabled=False,port='',baud=115200), client_timeout_sec=2.0)))
    before=under_config.read_bytes()
    env=dict(os.environ,ROS_DOMAIN_ID='184',ROS_LOCALHOST_ONLY='1',ROS_LOG_DIR=str(tmp_path/'ros_logs'))
    sockets = []
    thread=threading.Thread(target=run_peer,daemon=True);thread.start()
    process=None;latest=[None,None]
    with (tmp_path/'startup.log').open('w+') as log:
        try:
            process=subprocess.Popen(['bash',str(src/'h7_robot_bringup/scripts/start_robot.sh'),
                'start_lidar:=false', 'ui_bind:=127.0.0.1', f'ui_port:={ports[0]}',
                f'under_ui_port:={ports[1]}', f'bridge_config:={boat_config}', f'under_config:={under_config}'],
                env=env,stdout=log,stderr=log,start_new_session=True)
            deadline = time.monotonic()+15
            for index, port in enumerate(ports):
                while True:
                    try:
                        peer = websocket.create_connection(f'ws://127.0.0.1:{port}', timeout=.3)
                        break
                    except OSError:
                        assert process.poll() is None and time.monotonic() < deadline, Path(log.name).read_text()
                        time.sleep(.05)
                sockets.append(peer)
                envelope = dict(protocol='under-operator-v1', device='h7_under_original_v6') if index else {}
                peer.send(json.dumps(dict(op='hello', version=1, **envelope)))
                hello = json.loads(peer.recv())
                assert 'h7_rs485' in hello['capabilities']
            under_fields = dict(protocol='under-operator-v1', device='h7_under_rs485')
            seq = 0
            def wait_for(predicate, moving=False):
                nonlocal seq
                until = time.monotonic()+12
                while time.monotonic() < until:
                    for i, sock in enumerate(sockets):
                        data=json.loads(sock.recv())
                        if data['type']=='telemetry':
                            latest[i]=data['state']
                    if all(latest):
                        if predicate():
                            return
                        if moving:
                            seq += 1
                            sockets[0].send(json.dumps(dict(op='manual_input', seq=seq, direction='STOP',
                                mode='BOTH', speed_percent=20, brush_enabled=True, brush_percent=-30,
                                thrust_enabled=False, thrust_percent=0, connection_id=latest[0]['connection_id'])))
                            sockets[1].send(json.dumps(dict(op='manual_input', seq=seq, direction='FORWARD',
                                speed_percent=20, control_generation=latest[1]['control_generation'], **under_fields)))
                    if errors:
                        raise errors[0]
                raise AssertionError(str(latest)+'\n'+Path(log.name).read_text())
            wait_for(lambda: all(s.get('available') for s in latest))
            assert all(s['firmware_protocol_version']==0x42 for s in latest)
            sessions = [s['connection_id'] for s in latest]
            neutral_output = under.lib.Test_Output(0)
            wait_for(lambda: surface.lib.Test_Brush() == 30 and under.lib.Test_Output(0) != neutral_output
                     and latest[1]['direction'] == 'FORWARD' and latest[1]['speed_percent'] == 20, moving=True)
            sockets[0].send(json.dumps(dict(op='manual_stop')))
            sockets[1].send(json.dumps(dict(op='manual_stop', **under_fields)))
            wait_for(lambda: all(s['available'] and s['connection_id']!=old for s,old in zip(latest,sessions)))
            assert surface.lib.Test_Brush()==0 and under.lib.Test_Output(0)==neutral_output
            assert under_config.read_bytes()==before
        finally:
            if process is not None and process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:process.wait(timeout=6)
                except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait()
            quit_peer.set();thread.join(2);os.close(master)
            for sock in sockets:sock.close()

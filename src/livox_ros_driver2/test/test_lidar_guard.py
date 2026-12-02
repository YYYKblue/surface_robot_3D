"""Actual child lifecycle and local bind checks, without physical devices."""
import json
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time

import pytest
from livox_ros_driver2.lidar_guard import host_addresses, missing_addresses, supervise


def config(path, address):
    path.write_text(json.dumps({'Mid360s': {'host_net_info': [{'host_ip': address}]}}))


def wait_for(predicate, timeout=4):
    deadline = time.monotonic()+timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(.03)
    assert predicate()


def test_config_schemas_only_require_host_addresses(tmp_path):
    path = tmp_path/'lidar.json'
    config(path, '127.0.0.1')
    assert host_addresses(path) == ['127.0.0.1']
    path.write_text(json.dumps({'MID360': {'host_net_info': {
        'cmd_data_ip': '127.0.0.1', 'imu_data_ip': '127.0.0.2', 'log_data_ip': ''}},
        'lidar_configs': [{'ip': '192.0.2.153'}]}))
    assert host_addresses(path) == ['127.0.0.1', '127.0.0.2']
    assert missing_addresses(['127.0.0.1']) == []
    assert missing_addresses(['192.0.2.254']) == ['192.0.2.254']
    config(path, 'wrong-address')
    with pytest.raises(ValueError):
        host_addresses(path)


def test_late_address_then_failed_child_retries_without_overlap(tmp_path):
    path, events = tmp_path/'lidar.json', tmp_path/'events'
    config(path, '192.0.2.254')
    code = ('import pathlib,time,sys; p=pathlib.Path(sys.argv[1]); '
            'f=p.open("a"); f.write("start\\n"); f.flush(); time.sleep(.12); '
            'f.write("exit\\n"); f.close(); sys.exit(7)')
    stop = threading.Event()
    worker = threading.Thread(target=supervise,
        args=(path, [sys.executable, '-c', code, str(events)], stop),
        kwargs={'retry': .2, 'poll': .05})
    worker.start()
    try:
        time.sleep(.2)
        assert not events.exists()
        config(path, '127.0.0.1')
        wait_for(lambda: events.exists() and events.read_text().count('exit') >= 2)
    finally:
        stop.set()
        worker.join(3)
    assert not worker.is_alive()
    lines = events.read_text().splitlines()
    assert lines[:4] == ['start', 'exit', 'start', 'exit']


@pytest.mark.parametrize('address', ['192.0.2.254', '127.0.0.1'])
def test_signal_stops_waiter_or_driver_without_respawning(tmp_path, address):
    path, marker = tmp_path/'lidar.json', tmp_path/'stopped'
    config(path, address)
    code = ('import signal,time,pathlib,sys; '
            'signal.signal(signal.SIGINT, lambda *a: (pathlib.Path(sys.argv[1]).write_text("stopped"),sys.exit(0))); '
            'print("CHILD_READY",flush=True); time.sleep(60)')
    log = tmp_path/'guard.log'
    with log.open('w') as out:
        process = subprocess.Popen([sys.executable, '-m', 'livox_ros_driver2.lidar_guard',
            '--config', str(path), '--', sys.executable, '-c', code, str(marker)], stdout=out, stderr=out)
        try:
            wait_for(lambda: ('CHILD_READY' if address == '127.0.0.1' else 'waiting for local') in log.read_text())
            process.send_signal(signal.SIGINT)
            assert process.wait(6) == 0
        finally:
            if process.poll() is None:
                process.kill()
                process.wait()
    assert marker.exists() == (address == '127.0.0.1')
    assert 'retry in' not in log.read_text()

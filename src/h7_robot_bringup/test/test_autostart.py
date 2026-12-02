"""Boot service stays neutral and base startup supplies the UI gateway."""
import importlib.util
import json
import os
from pathlib import Path
import shutil
import signal
import socket
import subprocess
import time
import pytest
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch_ros.actions import Node
from h7_robot_bringup import bringup

spec = importlib.util.spec_from_file_location('install_autostart', Path(__file__).resolve().parents[1]/'scripts/install_autostart.py')
installer = importlib.util.module_from_spec(spec)
spec.loader.exec_module(installer)


def test_unit_is_unprivileged_neutral_and_escaped():
    unit = installer.service_text(Path('/home/nvidia/My workspace%/$x'), 'nvidia', 19)
    assert 'User=nvidia' in unit
    assert 'KillSignal=SIGINT' in unit and 'KillMode=control-group' in unit
    assert 'ROS_DOMAIN_ID=19' in unit
    assert 'WantedBy=multi-user.target' in unit
    assert 'My workspace%%/$$x/src/h7_robot_bringup/scripts/start_robot.sh"' in unit
    assert 'seeking.launch' not in unit and 'pool_controller' not in unit
    for user, domain in [('root\nExecStart=bad', 0), ('nvidia', 233)]:
        with pytest.raises(ValueError):
            installer.service_text(Path('/tmp/work'), user, domain)


def test_gateway_is_default_and_optional():
    def actions(enabled):
        context = LaunchContext()
        context.launch_configurations.update(start_lidar='false', start_ui=enabled)
        for entry in bringup.robot_launch_description().entities:
            if isinstance(entry, DeclareLaunchArgument):
                entry.execute(context)
        return [a for a in bringup.robot_nodes(context) if isinstance(a, ExecuteProcess) and not isinstance(a, Node)]
    assert len(actions('true')) == 1
    assert actions('false') == []


def test_reset_permission_allows_only_one_fixed_service_command():
    rule = installer.reset_permission('nvidia')
    assert rule == 'nvidia ALL=(root) NOPASSWD: /usr/bin/systemctl --no-block restart surface189-paired.service\n'
    assert 'GUANGZHI_ROBOT_SERVICE=surface189-paired.service' in installer.service_text(Path('/tmp/ws'), 'nvidia', 0)
    for user in ('root', 'nvidia\nALL=ALL', 'nvidia *'):
        with pytest.raises(ValueError):
            installer.reset_permission(user)


@pytest.mark.parametrize('overrides, expected', [
    ([], 'true'),
    (['serial_enabled:=false', 'output_enabled:=false'], 'false'),
])
def test_boot_hardware_settings_match_integrated_ros_launch(tmp_path, overrides, expected):
    # Capture the actual wrapper arguments without opening serial or starting ROS.
    package = tmp_path/'src/h7_robot_bringup'
    (package/'scripts').mkdir(parents=True)
    (package/'config').mkdir()
    (package/'config/h7_bridge.yaml').write_text(
        'pool_h7_bridge:\n  ros__parameters:\n    serial_enabled: false\n    output_enabled: false\n')
    script = package/'scripts/start_robot.sh'
    shutil.copyfile(Path(__file__).resolve().parents[1]/'scripts/start_robot.sh', script)
    shim = tmp_path/'bin'
    shim.mkdir()
    ros2 = shim/'ros2'
    ros2.write_text('#!/usr/bin/python3\nimport json, sys\nprint(json.dumps(sys.argv[1:]))\n')
    ros2.chmod(0o755)
    (tmp_path/'install').mkdir()
    (tmp_path/'install/local_setup.bash').write_text('export PATH="$ROBOT_TEST_BIN:$PATH"\n')
    result = subprocess.run(['bash', str(script), *overrides], check=True,
        capture_output=True, text=True, env=dict(os.environ, ROBOT_TEST_BIN=str(shim)), timeout=10)
    args = json.loads(result.stdout)
    assert args[:2] == ['launch', str(package/'launch/robot_bringup.launch.py')]
    context = LaunchContext()
    context.launch_configurations.update(arg.split(':=', 1) for arg in args[2:])
    for entry in bringup.robot_launch_description().entities:
        if isinstance(entry, DeclareLaunchArgument):
            entry.execute(context)
    assert context.launch_configurations['serial_enabled'] == expected
    assert context.launch_configurations['output_enabled'] == expected


@pytest.mark.parametrize('wait_for_lidar', [False, True])
def test_source_base_starts_gateway_and_maps_without_motion(tmp_path, wait_for_lidar):
    import websocket
    workspace = Path(__file__).resolve().parents[3]
    with socket.socket() as reservation:
        reservation.bind(('127.0.0.1', 0))
        port = reservation.getsockname()[1]
    env = dict(os.environ, ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID='190', ROS_LOG_DIR=str(tmp_path/'ros_logs'))
    log = tmp_path/'base.log'
    config = tmp_path/'lidar.json'
    config.write_text(json.dumps({'Mid360s': {'host_net_info': [{'host_ip': '192.0.2.254'}]}}))
    with log.open('w') as output:
        process = subprocess.Popen(['bash', str(workspace/'src/h7_robot_bringup/scripts/start_robot.sh'),
            'start_lidar:='+str(wait_for_lidar).lower(), 'lidar_config:='+str(config),
            'start_under:=false', 'serial_enabled:=false', 'output_enabled:=false',
            'ui_bind:=127.0.0.1', f'ui_port:={port}'], env=env,
            stdout=output, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            until = time.monotonic()+12
            while True:
                try:
                    peer = websocket.create_connection(f'ws://127.0.0.1:{port}', timeout=1)
                    break
                except OSError:
                    assert time.monotonic() < until and process.poll() is None, log.read_text()
                    time.sleep(.1)
            from contextlib import closing
            with closing(peer):
                peer.send(json.dumps(dict(op='hello', version=1)))
                hello = json.loads(peer.recv())
                assert hello['protocol'] == 'f1-operator-v1'
                peer.send(json.dumps(dict(op='mapping', action='list', request_id='list-test')))
                received = {}
                while time.monotonic() < until and len(received) != 2:
                    packet = json.loads(peer.recv())
                    if packet.get('request_id') == 'list-test' or packet['type'] == 'telemetry':
                        received[packet['type']] = packet
                assert isinstance(received['reply']['maps'], list)
                telemetry = received['telemetry']
                assert not telemetry['drive_output']['available']
                assert telemetry['runtime']['mode'] == 'idle' and not telemetry['task_busy']
                if wait_for_lidar:
                    assert 'waiting for local lidar address: 192.0.2.254' in log.read_text()
                    assert 'Livox Ros Driver2 Version' not in log.read_text()
                    assert not telemetry['runtime']['scan_fresh']
        finally:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(10)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(3)
        assert 'process has died' not in log.read_text(), log.read_text()

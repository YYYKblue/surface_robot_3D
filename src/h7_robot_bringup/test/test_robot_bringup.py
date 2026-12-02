"""Persistent device launch and bridge control, without opening real hardware."""
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import time

import pytest
import rclpy
import yaml
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
from std_msgs.msg import String
from interfaces.msg import ControlState

from h7_robot_bringup import bringup


@pytest.fixture(autouse=True)
def writable_ros_logs(monkeypatch, tmp_path):
    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path/"ros_logs"))


def robot_context(**overrides):
    context = LaunchContext()
    context.launch_configurations.update(overrides)
    for entity in bringup.robot_launch_description().entities:
        if isinstance(entity, DeclareLaunchArgument):
            entity.execute(context)
    return context


def test_device_launch_requires_no_map_and_defaults_to_real_devices(monkeypatch):
    monkeypatch.setattr(bringup, "read_geometry", lambda *a, **k: pytest.fail("devices must not read a map"))
    context = robot_context()
    actions = bringup.robot_nodes(context)
    executables = [n.node_executable for n in actions if isinstance(n, Node)]
    assert sorted(executables) == ["fleet_bridge", "livox_ros_driver2_node", "static_transform_publisher"]
    assert "map_name" not in context.launch_configurations
    assert context.launch_configurations["serial_enabled"] == "true"
    assert context.launch_configurations["output_enabled"] == "true"
    assert context.launch_configurations["start_under"] == "false"
    assert context.launch_configurations["brush_supported"] == "true"


def test_underwater_launch_is_optional_and_shares_serial_owner(tmp_path):
    bringup.robot_nodes(robot_context(start_lidar="false"))
    installed = Path(bringup.get_package_share_directory("h7_robot_bringup")) / "config.json"
    custom_path = tmp_path / "custom.json"
    custom_path.write_text('{}')
    for custom in (False, True):
        path = custom_path if custom else installed
        context = robot_context(start_lidar="false", start_under="true",
                                under_config=str(path) if custom else "")
        actions = bringup.robot_nodes(context)
        nodes = [n for n in actions if isinstance(n, Node)]
        assert sorted(n.node_executable for n in nodes) == [
            "fleet_bridge", "static_transform_publisher"]
        under = next(n for n in nodes if n.node_executable == "fleet_bridge")
        under._perform_substitutions(context)
        assert under.expanded_node_namespace in ("/", "<node_namespace_unspecified>")
        parameters = {}
        for filename, is_file in under._Node__expanded_parameter_arguments:
            if is_file:
                for node_params in yaml.safe_load(Path(filename).read_text()).values():
                    parameters.update(node_params["ros__parameters"])
        assert parameters["under_config"] == str(path)
        assert parameters["start_under"] is True


def test_missing_underwater_config_fails_before_starting_devices(tmp_path):
    with pytest.raises(ValueError, match="underwater bridge configuration not found"):
        bringup.robot_nodes(robot_context(start_lidar="false", start_under="true",
                                         under_config=str(tmp_path/"missing.json")))


def test_device_launch_rejects_simulated_time_with_serial():
    with pytest.raises(ValueError, match="simulated time"):
        bringup.robot_nodes(robot_context(use_sim_time="true"))


def test_manual_intent_respects_task_and_expires_without_a_client():
    from h7_robot_bringup.operator_gateway.manual import ManualDrive
    from h7_fixture import ready_session

    board, now = ready_session()
    drive = ManualDrive(board)
    data = dict(op='manual_input', received=now, client='operator', session=board.session,
                direction='FORWARD', mode='FRONT', speed_percent=20, brush_enabled=False,
                brush_percent=0, thrust_enabled=False, thrust_percent=0)
    drive.input(data, now, 'task owns board')
    assert board.direction == 'stop'
    drive.input(data, now, '')
    assert board.direction == 'forward'
    drive.input(dict(data, client='another', op='manual_stop'), now, '')
    assert board.direction == 'forward'
    drive.tick(now+.251, '')
    assert board.direction == 'stop' and drive.owner is None
    drive.input(data, now+.3, '')
    assert board.direction == 'stop'


def stop_launch(process):
    if process.poll() is None:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=8.)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait(timeout=3.)


@pytest.mark.parametrize("entry", ["installed", "source"])
def test_combined_launch_publishes_both_states_and_monitors_shared_owner_exit(monkeypatch, tmp_path, entry):
    monkeypatch.setenv("ROS_DOMAIN_ID", "183")
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    # No physical serial devices or network listeners are opened in this test.
    config = tmp_path/"under.json"
    config.write_text(json.dumps({
        "network": {"enabled": False, "bind": "127.0.0.1",
                    "port": 8766},
        "h7": {"enabled": False, "port": "", "baud": 115200},
        "client_timeout_sec": 2.0}))
    rclpy.init()
    peer = rclpy.create_node("combined_devices_test")
    boat, under = [], []
    peer.create_subscription(ControlState, "/pool_cleaning/hardware/control_state", boat.append, 10)
    peer.create_subscription(String, "/under/status", lambda m: under.append(json.loads(m.data)), 10)
    log = tmp_path/"combined.log"
    with log.open("w") as output:
        command = (["ros2", "launch", "h7_robot_bringup", "robot_bringup.launch.py"]
                   if entry == "installed" else
                   ["bash", str(Path(__file__).resolve().parents[1]/"scripts/start_robot.sh")])
        env = dict(os.environ)
        if entry == "source":
            # The caller only sourced install/setup.bash; our launcher must
            # inject the synchronized source paths itself.
            env['PYTHONPATH'] = os.pathsep.join(p for p in env.get('PYTHONPATH','').split(os.pathsep)
                                               if '/src/' not in str(Path(p).resolve()))
        process = subprocess.Popen(command + [
            "start_lidar:=false", "serial_enabled:=false", "output_enabled:=false", "start_ui:=false",
            "start_under:=true", f"under_config:={config}",
        ], env=env, stdout=output, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            deadline = time.monotonic()+12
            while time.monotonic() < deadline:
                rclpy.spin_once(peer, timeout_sec=.05)
                assert process.poll() is None, log.read_text()
                if boat and under:
                    break
            assert boat and under, log.read_text()
            assert not boat[-1].motion_authorized
            assert not under[-1]["h7_control"]["ready"]
            assert not under[-1]["h7_configured"]
            assert under[-1]["h7_control"]["motor_profile"] == "unknown"
            assert boat[-1].brush_supported
            # DDS graph discovery can lag behind the first status messages.
            discovery_deadline = time.monotonic()+5.
            names = peer.get_node_names()
            while "pool_h7_bridge" not in names and time.monotonic() < discovery_deadline:
                rclpy.spin_once(peer, timeout_sec=.05)
                assert process.poll() is None, log.read_text()
                names = peer.get_node_names()
            assert names.count("pool_h7_bridge") == 1
            assert names.count("under_h7_bridge") == 0
            pid = int(re.search(r"\[fleet_bridge-\d+\]: process started with pid \[(\d+)\]",
                                log.read_text()).group(1))
            os.kill(pid, signal.SIGTERM)
            process.wait(timeout=10)
            assert "Robot device exited" in log.read_text()
        finally:
            stop_launch(process)
            peer.destroy_node()
            rclpy.shutdown()

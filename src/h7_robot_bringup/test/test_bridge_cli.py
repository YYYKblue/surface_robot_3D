import os
from pathlib import Path
import subprocess
import time

import rclpy
from interfaces.msg import ControlState


def test_bridge_status_script_loads_message_types_in_a_new_shell(monkeypatch):
    monkeypatch.setenv("ROS_DOMAIN_ID", "178")
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    rclpy.init()
    node = rclpy.create_node("bridge_cli_fixture")
    pub = node.create_publisher(ControlState, "/pool_cleaning/hardware/control_state", 5)
    script = Path(__file__).resolve().parents[1] / "scripts/pool_nano"
    env = dict(os.environ)
    env["ROS_DOMAIN_ID"] = "178"
    env["ROS_LOCALHOST_ONLY"] = "1"
    for name in ("PYTHONPATH", "AMENT_PREFIX_PATH", "CMAKE_PREFIX_PATH",
                 "COLCON_PREFIX_PATH", "LD_LIBRARY_PATH"):
        env.pop(name, None)
    process = subprocess.Popen(["bash", str(script), "bridge-status"],
                               env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                               text=True)
    try:
        deadline = time.monotonic() + 8
        while process.poll() is None and time.monotonic() < deadline:
            pub.publish(ControlState(state="READY", source="NANO"))
            rclpy.spin_once(node, timeout_sec=.05)
        output, _ = process.communicate(timeout=1.)
        assert process.returncode == 0, output
        assert "state: READY" in output and "source: NANO" in output
    finally:
        if process.poll() is None:
            process.terminate()
            process.communicate(timeout=3.)
        node.destroy_node()
        rclpy.shutdown()

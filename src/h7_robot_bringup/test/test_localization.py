import math
from dataclasses import replace
from pathlib import Path

import yaml
import pytest

from geometry_msgs.msg import PoseWithCovarianceStamped

from fastlio_localization.readiness import (
    LocalizationConfig,
    LocalizationGate,
    PoseSample,
    ScanQuality,
    occupied_map_overlap,
    json_status,
    validate_initial_pose,
)


def pose(frame="map", stamp=1_000_000_000, x=-.2, y=.1, yaw=0.):
    message = PoseWithCovarianceStamped()
    message.header.frame_id = frame
    message.header.stamp.sec = stamp // 1_000_000_000
    message.header.stamp.nanosec = stamp % 1_000_000_000
    message.pose.pose.position.x = x
    message.pose.pose.position.y = y
    message.pose.pose.orientation.z = math.sin(yaw / 2.)
    message.pose.pose.orientation.w = math.cos(yaw / 2.)
    return message


def test_initial_pose_validation_requires_map_frame_and_planar_finite_quaternion():
    message = pose(frame="odom")
    assert not validate_initial_pose(message, "map")[0]
    message = pose()
    message.pose.pose.orientation.w = 0.
    assert not validate_initial_pose(message, "map")[0]
    message = pose()
    message.pose.pose.position.z = .3
    assert not validate_initial_pose(message, "map")[0]
    assert validate_initial_pose(pose(yaw=.7), "map")[0]


def test_gate_requires_continuous_trajectory_pose_scan_and_overlap_evidence():
    config = LocalizationConfig(stable_sec=.20)
    gate = LocalizationGate(config)
    assert not gate.update(1_000_000_000, False, None, None)
    gate.accept_initial_pose(1_000_000_000)
    current_pose = PoseSample(1_000_000_000, -.2, .1, 0.)
    current_scan = ScanQuality(1_000_000_000, .4, .4)
    assert not gate.update(1_000_000_000, True, current_pose, current_scan)
    assert not gate.update(1_150_000_000, True, current_pose, current_scan)
    assert gate.update(1_250_000_000, True, current_pose, current_scan)
    assert gate.state == "LOCALIZATION_READY"


def test_shipped_scan_freshness_covers_measured_jetson_wall_latency():
    path = Path(__file__).resolve().parents[2] / "fastlio_localization/config/localization.yaml"
    params = yaml.safe_load(path.read_text())["pool_localization_manager"]["ros__parameters"]
    config = LocalizationConfig(**params)
    for settings, should_be_ready in ((replace(config, scan_max_age_sec=.25), False),
                                     (config, True)):
        gate = LocalizationGate(settings)
        gate.accept_initial_pose(1_000_000_000)
        # 10 Hz scans arrive 180 ms after their source stamp. The sample is
        # still current when it reaches age 270 ms before the next arrival.
        for i in range(151):
            now = 1_000_000_000 + i * 10_000_000
            p = PoseSample(now - 50_000_000, -.2, .1, 0.)
            s = ScanQuality(820_000_000 + (i // 10) * 100_000_000, .97, .93)
            gate.update(now, True, p, s)
        assert gate.ready is should_be_ready
        # A missing next scan still loses readiness; timestamps are not renewed.
        later = now + round(config.scan_max_age_sec * 1e9) + 10_000_000
        assert not gate.update(later, True, replace(p, stamp_ns=later), s)
        assert "scan is stale" in gate.reason


def test_ready_gate_latches_jump_pause_until_relocalization():
    gate = LocalizationGate(LocalizationConfig(stable_sec=.01))
    gate.accept_initial_pose(1_000_000_000)
    p = PoseSample(1_000_000_000, -.2, .1, 0.)
    s = ScanQuality(1_000_000_000, .4, .4)
    gate.update(1_000_000_000, True, p, s)
    gate.update(1_020_000_000, True, p, s)
    assert gate.ready
    jumped = PoseSample(1_030_000_000, .3, .1, 0.)
    assert not gate.update(1_030_000_000, True, jumped, s)
    assert gate.state == "PAUSED"
    assert not gate.update(2_000_000_000, True, jumped, s)
    gate.reset()
    assert gate.state == "LOCALIZATION_CHECK" and not gate.ready


def test_boundary_wait_does_not_accumulate_rotation_into_pose_jump():
    from types import SimpleNamespace
    gate = LocalizationGate(LocalizationConfig(stable_sec=.01),
                            boundary=SimpleNamespace(contains_pose=lambda p, margin: p.x <= 0))
    gate.accept_initial_pose(1_000_000_000)
    for i in range(25):
        at = 1_000_000_000 + i*100_000_000
        p = PoseSample(at, .01 if 2 <= i < 22 else 0., 0., math.radians(i*2))
        gate.update(at, True, p, ScanQuality(at, .9, .9))
        assert gate.last_pose_jump is None
    assert gate.ready


def test_fresh_pose_after_input_gap_restarts_jump_baseline():
    gate = LocalizationGate(LocalizationConfig(stable_sec=.01))
    gate.accept_initial_pose(1_000_000_000)
    gate.update(1_000_000_000, True, PoseSample(1_000_000_000, -.2, .1, 0.),
                ScanQuality(1_000_000_000, .9, .9))
    at = 9_000_000_000
    gate.update(at, True, PoseSample(at, -.2, .1, math.radians(54)), ScanQuality(at, .9, .9))
    assert gate.last_pose_jump is None


def test_startup_jump_is_cleared_after_localization_stabilizes():
    gate = LocalizationGate(LocalizationConfig(stable_sec=.1))
    gate.accept_initial_pose(1_000_000_000)
    for i, angle in enumerate([0., 40., 40., 40., 40.]):
        at = 1_000_000_000 + i*100_000_000
        gate.update(at, True, PoseSample(at, -.2, .1, math.radians(angle)), ScanQuality(at, .9, .9))
        if i == 1:
            assert gate.last_pose_jump
    assert gate.ready and gate.last_pose_jump is None


def test_invalid_replacement_pose_is_not_allowed_to_reuse_old_ready_pose():
    gate = LocalizationGate(LocalizationConfig(stable_sec=.01))
    gate.accept_initial_pose(1_000_000_000)
    p = PoseSample(1_000_000_000, -.2, .1, 0.)
    s = ScanQuality(1_000_000_000, .4, .4)
    gate.update(1_000_000_000, True, p, s)
    gate.update(1_020_000_000, True, p, s)
    assert gate.ready
    gate.mark_paused("invalid replacement initial pose")
    assert not gate.update(2_000_000_000, True, p, s)
    assert gate.state == "PAUSED"


def test_gate_reports_scan_unknown_and_stale_evidence_without_nan_json():
    gate = LocalizationGate()
    gate.accept_initial_pose(1_000_000_000)
    p = PoseSample(1_000_000_000, -.2, .1, 0.)
    gate.update(1_000_000_000, True, p, ScanQuality(1_000_000_000, .4, None))
    assert "unknown" in gate.reason
    status = json_status(gate.as_dict(1_000_000_000))
    assert "NaN" not in status


def test_scan_overlap_uses_occupied_cells_instead_of_rectangle_boundary():
    width = height = 10
    data = [0] * (width * height)
    data[5 * width + 8] = 100
    assert occupied_map_overlap(
        [(0.85, 0.55)], .1, width, height, data,
        0., 0., 0., radius_m=.04) == 1.
    assert occupied_map_overlap(
        [(0.15, 0.15)], .1, width, height, data,
        0., 0., 0., radius_m=.04) == 0.


@pytest.fixture
def manager(monkeypatch, tmp_path):
    import rclpy
    from PIL import Image
    from rclpy.parameter import Parameter
    from h7_robot_bringup.localization_node import LocalizationManager
    monkeypatch.setenv("ROS_DOMAIN_ID", "184")
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path / "ros_logs"))
    Image.new("L", (80, 60), 254).save(tmp_path / "map.pgm")
    (tmp_path / "map.yaml").write_text(yaml.safe_dump(dict(
        image="map.pgm", resolution=.05, origin=[0., 0., 0.])))
    (tmp_path / "pool_geometry.yaml").write_text(yaml.safe_dump(dict(
        map_name=tmp_path.name, boundary_xy=[[0., 2.], [3., 2.], [3., 0.], [0., 0.]])))
    rclpy.init()
    node = None
    try:
        node = LocalizationManager(parameter_overrides=[
            Parameter("map_dir", value=str(tmp_path)),
            Parameter("geometry_file", value=str(tmp_path / "pool_geometry.yaml"))])
        node.timer.cancel()
        yield node
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


@pytest.mark.parametrize("fault,reason", [
    ("frame", "expected 'map'"), ("child", "child_frame_id is empty"),
    ("zero", "timestamp is zero"), ("stale", "timestamp age"),
    ("future", "timestamp age"), ("duplicate", "did not advance"),
    ("tf", "mounting TF"), ("quaternion", "invalid odometry"),
])
def test_odometry_rejection_reports_raw_input_without_renewing_valid_pose(manager, fault, reason):
    import time
    from types import SimpleNamespace
    from nav_msgs.msg import Odometry
    from h7_robot_bringup.ros_support import stamp
    node = manager
    outputs = []
    node.pose_pub = SimpleNamespace(publish=outputs.append)
    msg = Odometry()
    msg.header.frame_id, msg.child_frame_id = "map", "base_link"
    at = node.get_clock().now().nanoseconds-100_000_000
    msg.header.stamp = stamp(at)
    msg.pose.pose.orientation.w = 1.
    node._odom(msg)
    assert len(outputs) == 1
    accepted = node.pose_received
    msg.header.stamp = stamp(at+1)
    if fault == "frame":
        msg.header.frame_id = "odom"
    elif fault == "child":
        msg.child_frame_id = ""
    elif fault == "zero":
        msg.header.stamp = stamp(0)
    elif fault == "stale":
        msg.header.stamp = stamp(at-1_000_000_000)
    elif fault == "future":
        msg.header.stamp = stamp(at+1_000_000_000)
    elif fault == "duplicate":
        msg.header.stamp = stamp(at)
    elif fault == "tf":
        msg.child_frame_id = "missing_lidar_frame"
    else:
        msg.pose.pose.orientation.w = 0.
    node._odom(msg)
    status = node._pose_input_status(node.get_clock().now().nanoseconds, time.monotonic())
    assert reason in status["error"]
    assert status["messages_received"] == 2 and status["messages_rejected"] == 1
    assert status["raw_receive_age_sec"] < .1
    assert len(outputs) == 1 and node.pose_received == accepted and node.pose.stamp_ns == at
    # A subsequent valid sample clears the current rejection without hiding the count.
    msg.header.frame_id, msg.child_frame_id = "map", "base_link"
    msg.pose.pose.orientation.w = 1.
    msg.header.stamp = stamp(at+2)
    node._odom(msg)
    assert len(outputs) == 2 and not node.odom_rejection_reason
    assert node.odom_rejected == 1


def test_odometry_diagnostics_distinguish_no_input_and_stopped_input(manager):
    import time
    from nav_msgs.msg import Odometry
    from h7_robot_bringup.ros_support import stamp
    node = manager
    at, mono = node.get_clock().now().nanoseconds, time.monotonic()
    assert "no odometry received on /lidar_localization" in node._pose_input_status(at, mono)["error"]
    msg = Odometry()
    msg.header.frame_id, msg.child_frame_id = "map", "base_link"
    msg.header.stamp, msg.pose.pose.orientation.w = stamp(at), 1.
    node._odom(msg)
    status = node._pose_input_status(at+1_000_000_000, node.odom_received+1.)
    assert "receive stream stopped" in status["error"]
    assert status["messages_received"] == 1 and status["messages_rejected"] == 0
    assert status["raw_stamp_age_sec"] == pytest.approx(1.)


def test_recheck_reply_and_status_share_reset_stamp_and_reject_old_data(manager):
    import json
    from types import SimpleNamespace
    from nav_msgs.msg import Odometry
    from std_srvs.srv import Trigger
    from h7_robot_bringup.ros_support import stamp
    node = manager
    statuses, poses = [], []
    node.status_pub = SimpleNamespace(publish=lambda m: statuses.append(json.loads(m.data)))
    node.pose_pub = SimpleNamespace(publish=poses.append)
    node.gate.mark_paused("pose jump")
    reply = node._recheck(None, Trigger.Response())
    reset = json.loads(reply.message)["reset_stamp_ns"]
    assert reply.success and statuses[-1]["reset_stamp_ns"] == reset
    assert not node.gate.ready and node.gate.state != "PAUSED"
    msg = Odometry()
    msg.header.frame_id, msg.child_frame_id = "map", "base_link"
    msg.header.stamp, msg.pose.pose.orientation.w = stamp(reset-1), 1.
    node._odom(msg)
    assert not poses
    msg.header.stamp = stamp(node.get_clock().now().nanoseconds)
    node._odom(msg)
    assert len(poses) == 1 and node.pose.stamp_ns > reset


def test_rotated_grid_bounds_without_boundary_or_trajectory(tmp_path):
    from PIL import Image
    from h7_robot_bringup.map_config import load_task_map
    Image.new("L", (6, 3), 254).save(tmp_path / "map.pgm")
    (tmp_path / "map.yaml").write_text(yaml.safe_dump(dict(
        resolution=.5, origin=[10., -4., math.pi/2])))
    files = set(tmp_path.iterdir())
    _, _, config, cells, boundary = load_task_map(tmp_path)
    gate = LocalizationGate(LocalizationConfig(**config), boundary=boundary)
    assert cells.shape == (3, 6)
    assert gate._boundary_ok(PoseSample(1, 9., -2., 0.))
    assert not gate._boundary_ok(PoseSample(1, 11., -2., 0.))
    assert set(tmp_path.iterdir()) == files


def test_localization_accepts_open_and_concave_survey_boundaries():
    from h7_robot_bringup.geometry import MapBoundary
    polygon = [(0, 0), (3, 0), (3, 1), (1, 1), (1, 3), (0, 3)]
    for vertices in (polygon, list(reversed(polygon))):
        boundary = MapBoundary(vertices, closed=True)
        assert boundary.contains_pose(PoseSample(1, .5, 2., 0.))
        assert not boundary.contains_pose(PoseSample(1, 2., 2., 0.))
    bank = MapBoundary([(0, 0), (2, 0)], closed=False)
    assert bank.contains_pose(PoseSample(1, 1., .5, 0.))
    assert not bank.contains_pose(PoseSample(1, 3., 0., 0.))
    with pytest.raises(ValueError, match='self-intersects'):
        MapBoundary([(0, 0), (2, 2), (0, 2), (2, 0)], closed=True)

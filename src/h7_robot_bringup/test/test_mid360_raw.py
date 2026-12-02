"""Actual ROS serialization and DDS delivery through the raw Livox receiver."""
import math
import struct
import time
from types import SimpleNamespace

import numpy as np
import pytest
import rclpy
from geometry_msgs.msg import TransformStamped
from interfaces.msg import CustomMsg, CustomPoint
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import serialize_message, deserialize_message
from sensor_msgs.msg import LaserScan

from h7_robot_bringup.livox_cdr import decode_custom_msg
from h7_robot_bringup.mid360 import project_points, rotation_matrix
from h7_robot_bringup.mid360_node import Mid360Scan
from h7_robot_bringup.ros_support import stamp


NOW = 10_000_000_000


def cloud(frame="livox_frame", count=5, age=110_000_000):
    m = CustomMsg()
    m.header.stamp = stamp(NOW - age)
    m.header.frame_id = frame
    m.timebase = NOW - age
    m.point_num = count
    m.lidar_id = 192
    m.points = [CustomPoint(offset_time=i * 100_000_000 // max(1, count - 1),
                           x=float(i % 7) * .1 + .5, y=.34,
                           z=0., reflectivity=i % 256,
                           tag=(0, 0x10, 0x20, 0x30, 0x01)[i % 5], line=i % 4)
                for i in range(count)]
    return m


@pytest.mark.parametrize("frame", ["a", "abcd", "livox_frame", "12345678", "墙"])
@pytest.mark.parametrize("count", [1, 2, 13, 20064])
def test_decode_matches_ros_serialization_for_alignment_and_large_packets(frame, count):
    m = cloud(frame, count)
    raw = serialize_message(m)
    p = decode_custom_msg(raw)
    assert p.frame_id == frame and p.stamp_ns == m.timebase
    assert len(p.points) == count
    np.testing.assert_array_equal(p.points["offset_time"], [v.offset_time for v in m.points])
    np.testing.assert_allclose(p.points["xyz"], [(v.x, v.y, v.z) for v in m.points], rtol=1e-6)
    for field in ("reflectivity", "tag", "line"):
        np.testing.assert_array_equal(p.points[field], [getattr(v, field) for v in m.points])
    assert not p.points.flags.writeable


def test_big_endian_cdr_matches_ros_deserializer():
    # Independent CDR writer: exercise endian handling against ROS itself.
    m = cloud("frame123", 3)
    frame = m.header.frame_id.encode() + b"\x00"
    payload = bytearray(struct.pack(">iII", m.header.stamp.sec, m.header.stamp.nanosec, len(frame)))
    payload.extend(frame)
    payload.extend(b"\x00" * (-len(payload) % 8))
    payload.extend(struct.pack(">QIB3sI", m.timebase, m.point_num, m.lidar_id, b"\x00" * 3, len(m.points)))
    for point in m.points:
        payload.extend(b"\x00" * (-len(payload) % 4))
        payload.extend(struct.pack(">IfffBBB", point.offset_time, point.x, point.y,
                                   point.z, point.reflectivity, point.tag, point.line))
    raw = b"\x00\x00\x00\x00" + payload
    reference = deserialize_message(raw, CustomMsg)
    packet = decode_custom_msg(raw)
    assert packet.frame_id == reference.header.frame_id
    np.testing.assert_array_equal(packet.points["offset_time"], [v.offset_time for v in reference.points])
    np.testing.assert_allclose(packet.points["xyz"], [(v.x, v.y, v.z) for v in reference.points])


@pytest.mark.parametrize("fault", ["encoding", "truncated_header", "frame_length", "terminator",
                                  "timestamp", "count", "truncated_point", "extra_data", "empty"])
def test_bad_packets_are_rejected(fault):
    m = cloud(count=0 if fault == "empty" else 5)
    if fault == "count":
        m.point_num += 1
    raw = bytearray(serialize_message(m))
    if fault == "encoding":
        raw[1] = 7
    elif fault == "truncated_header":
        raw = raw[:15]
    elif fault == "frame_length":
        struct.pack_into("<I", raw, 12, 0xffffffff)
    elif fault == "terminator":
        raw[16 + len(m.header.frame_id)] = 1
    elif fault == "timestamp":
        struct.pack_into("<I", raw, 8, 1_000_000_000)
    elif fault == "truncated_point":
        raw = raw[:-8]
    elif fault == "extra_data":
        raw.extend(b"\x00" * 8)
    with pytest.raises(ValueError):
        decode_custom_msg(raw)


@pytest.fixture
def receiver(monkeypatch, tmp_path):
    monkeypatch.setenv("ROS_DOMAIN_ID", "180")
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path / "logs"))
    rclpy.init()
    node = Mid360Scan()
    # Hold packet time fixed to test freshness without host clock jumps.
    monkeypatch.setattr(node, "get_clock", lambda: SimpleNamespace(
        now=lambda: SimpleNamespace(nanoseconds=NOW)))
    transform = TransformStamped()
    transform.header.frame_id = "base_link"
    transform.child_frame_id = "livox_frame"
    transform.transform.translation.x = .19
    transform.transform.rotation.z = math.sin(.1)
    transform.transform.rotation.w = math.cos(.1)
    node.buffer.set_transform_static(transform, "test")
    yield node, transform
    node.destroy_node()
    rclpy.shutdown()


def test_raw_projection_matches_original_algorithm_and_keeps_source_time(receiver):
    node, transform = receiver
    messages = []
    node.publisher = SimpleNamespace(publish=messages.append)
    m = cloud(count=20064)
    # Include geometry/self filters and an invalid coordinate.
    m.points[0].z = 3.
    m.points[1].x = float("nan")
    m.points[4].x, m.points[4].y = -.19, 0.
    node._cloud(serialize_message(m))
    assert len(messages) == 1
    scan = messages[0]
    assert scan.header.stamp == m.header.stamp and scan.header.frame_id == "base_link"
    assert scan.scan_time == pytest.approx(.1)
    q = transform.transform.rotation
    xyz = [(p.x, p.y, p.z) for p in m.points if (p.tag & 0x30) in (0, 0x10)]
    expected = project_points(xyz, rotation_matrix((q.x, q.y, q.z, q.w)), [.19, 0., 0.], node.config)
    np.testing.assert_allclose(scan.ranges, expected, rtol=1e-6)
    node._cloud(serialize_message(m))
    assert len(messages) == 1  # A repeated packet cannot renew its timestamp.


@pytest.mark.parametrize('valid_wall', [False, True])
def test_lidar_blind_points_never_become_front_obstacles_after_translation(receiver, valid_wall):
    node, transform = receiver
    # Field capture: a 11.8 cm return becomes a 28.3 cm base_link scan point.
    transform.transform.translation.z = .12
    q = (-.016941414099160983, .1865278386894924, .0032169914849157033, .9822983278250724)
    for field, value in zip(('x', 'y', 'z', 'w'), q):
        setattr(transform.transform.rotation, field, value)
    node.buffer.set_transform_static(transform, 'test')
    scans = []
    node.publisher = SimpleNamespace(publish=scans.append)
    m = cloud(count=1)
    m.points = [CustomPoint(x=.093, y=.072, z=-.005, tag=0)]
    if valid_wall:
        # A real, in-range bow obstacle must remain visible in the scan.
        m.points.append(CustomPoint(x=.4, y=0., z=0., tag=0, offset_time=1))
    m.point_num = len(m.points)
    node._cloud(serialize_message(m))
    scan = scans[0]
    assert scan.header.stamp == m.header.stamp
    assert any(math.isfinite(r) for r in scan.ranges) == valid_wall


@pytest.mark.parametrize("fault", ["old", "future", "long_packet", "future_end", "missing_tf", "corrupt"])
def test_raw_receiver_retains_timing_and_tf_gates(receiver, fault):
    node, _ = receiver
    messages = []
    node.publisher = SimpleNamespace(publish=messages.append)
    m = cloud(age=500_000_000 if fault == "old" else -1 if fault == "future" else 110_000_000)
    if fault == "long_packet":
        m.header.stamp = stamp(NOW - 140_000_000)
        m.points[-1].offset_time = 126_000_000
    elif fault == "future_end":
        m.header.stamp = stamp(NOW - 90_000_000)
    elif fault == "missing_tf":
        m.header.frame_id = "unknown_lidar"
    raw = serialize_message(m)
    node._cloud(raw[:10] if fault == "corrupt" else raw)
    assert messages == []


def test_late_mounting_tf_recovers_on_next_fresh_packet_without_restart(receiver):
    node, transform = receiver
    messages = []
    node.publisher = SimpleNamespace(publish=messages.append)
    message = cloud(frame="late_livox_frame")
    node._cloud(serialize_message(message))
    assert not messages
    transform.child_frame_id = message.header.frame_id
    node.buffer.set_transform_static(transform, "test")
    message.header.stamp = stamp(NOW-109_000_000)
    node._cloud(serialize_message(message))
    assert len(messages) == 1 and messages[0].header.stamp == message.header.stamp


@pytest.mark.parametrize("duration", [111_000_000, 118_000_000, 125_000_000])
def test_normal_jittered_10hz_packets_within_125ms_are_accepted(receiver, duration):
    node, _ = receiver
    messages = []
    node.publisher = SimpleNamespace(publish=messages.append)
    m = cloud(age=130_000_000)
    m.points[-1].offset_time = duration
    node._cloud(serialize_message(m))
    assert len(messages) == 1


@pytest.mark.parametrize("age", [150_600_000, 158_000_000, 220_000_000, 400_000_000])
def test_jetson_delayed_packets_are_projected_with_original_timestamp(receiver, age):
    node, _ = receiver
    messages = []
    node.publisher = SimpleNamespace(publish=messages.append)
    m = cloud(age=age)
    node._cloud(serialize_message(m))
    assert len(messages) == 1
    assert messages[0].header.stamp == m.header.stamp


def test_raw_subscription_receives_real_dds_custommsg(receiver):
    node, _ = receiver
    peer = rclpy.create_node("raw_livox_test_peer")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(peer)
    received = []
    pub = peer.create_publisher(CustomMsg, "/livox/lidar", qos_profile_sensor_data)
    sub = peer.create_subscription(LaserScan, "/pool_cleaning/scan", received.append, qos_profile_sensor_data)
    m = cloud(count=20064)
    try:
        until = time.monotonic() + 3.
        next_publish = 0.
        while not received and time.monotonic() < until:
            if time.monotonic() >= next_publish:
                pub.publish(m)
                next_publish = time.monotonic() + .1
            executor.spin_once(timeout_sec=.01)
        assert received, "raw subscription did not publish a scan over DDS"
        assert received[0].header.stamp == m.header.stamp
        assert any(math.isfinite(r) for r in received[0].ranges)
    finally:
        executor.shutdown()
        peer.destroy_node()

"""FASTLIO odometry readiness and portable /map publishing. No trajectory RPCs."""
from collections import deque
from dataclasses import fields
import math
import time
import numpy as np

from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener, TransformBroadcaster

from .readiness import (LocalizationConfig, LocalizationGate, PoseSample, ScanQuality,
                        json_status, occupied_map_overlap, rotation_matrix, stamp_ns, yaw_from_quaternion)


def quaternion_product(a, b):
    x, y, z, w = a
    X, Y, Z, W = b
    return (w*X+x*W+y*Z-z*Y, w*Y-x*Z+y*W+z*X,
            w*Z+x*Y-y*X+z*W, w*W-x*X-y*Y-z*Z)


class LocalizationManager(Node):
    def __init__(self, load_task_map, **kwargs):
        super().__init__("pool_localization_manager", **kwargs)
        for name, default in (("map_dir", ""), ("geometry_file", ""),
                              ("map_slice_min_height", -.10), ("map_slice_max_height", .20),
                              ("map_roi_margin", 2.0),
                              ("odom_topic", "/lidar_localization"),
                              ("scan_topic", "/pool_cleaning/scan"),
                              ("publish_base_tf", False)):
            self.declare_parameter(name, default)
        self.map_name, self.metadata, geometry, self.cells, boundary = load_task_map(
            self.get_parameter("map_dir").value, self.get_parameter("geometry_file").value,
            min_height=self.get_parameter("map_slice_min_height").value,
            max_height=self.get_parameter("map_slice_max_height").value,
            roi_margin=self.get_parameter("map_roi_margin").value)
        for f in fields(LocalizationConfig()):
            self.declare_parameter(f.name, geometry.get(f.name, getattr(LocalizationConfig(), f.name)))
        self.config = LocalizationConfig(**{f.name: self.get_parameter(f.name).value
                                             for f in fields(LocalizationConfig())}).validate()
        self.gate = LocalizationGate(self.config, boundary=boundary)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.broadcaster = TransformBroadcaster(self)
        self.pose = self.scan = None
        self.history = deque(maxlen=40)
        self.pending_scans = deque(maxlen=10)
        self.last_scan_stamp_ns = 0
        self.pose_received = self.scan_received = 0.
        self.odom_received = self.odom_stamp_ns = None
        self.odom_frame_id = self.odom_child_frame_id = ""
        self.odom_messages = self.odom_rejected = 0
        self.odom_rejection_reason = ""
        self.started_at = time.monotonic()
        self.reset_ns = 0
        self.last_clock = 0
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        sensor = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.status_pub = self.create_publisher(String, "/pool_cleaning/localization_status", latched)
        self.ready_pub = self.create_publisher(Bool, "/pool_cleaning/localization_ready", latched)
        self.map_pub = self.create_publisher(OccupancyGrid, "/map", latched)
        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, "/pool_cleaning/map_pose", sensor)
        self.odom_sub = self.create_subscription(Odometry, self.get_parameter("odom_topic").value, self._odom, sensor)
        self.scan_sub = self.create_subscription(LaserScan, self.get_parameter("scan_topic").value, self._scan, sensor)
        self.recheck = self.create_service(Trigger, "/pool_cleaning/recheck_localization", self._recheck)
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(.05, self._tick, clock=steady)
        self._publish_map()

    def _publish_map(self):
        m = OccupancyGrid()
        m.header.frame_id = self.config.map_frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.info.map_load_time = m.header.stamp
        m.info.resolution = float(self.metadata["resolution"])
        m.info.height, m.info.width = self.cells.shape
        x, y, yaw = self.metadata["origin"]
        m.info.origin.position.x, m.info.origin.position.y = float(x), float(y)
        m.info.origin.orientation.z, m.info.origin.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
        m.data = self.cells.reshape(-1).tolist()
        self.map_pub.publish(m)

    def _odom(self, message):
        c, p = self.config, message.pose.pose
        at, now = stamp_ns(message.header.stamp), self.get_clock().now().nanoseconds
        self.odom_received, self.odom_stamp_ns = time.monotonic(), at
        self.odom_frame_id, self.odom_child_frame_id = message.header.frame_id, message.child_frame_id
        self.odom_messages += 1
        age = (now-at) / 1e9
        reason = ""
        if message.header.frame_id != c.map_frame:
            reason = f"odometry frame {message.header.frame_id!r}; expected {c.map_frame!r}"
        elif not message.child_frame_id:
            reason = "odometry child_frame_id is empty"
        elif at <= self.reset_ns:
            reason = "odometry timestamp is zero or predates localization recheck"
        elif not 0 <= age < c.pose_max_age_sec:
            reason = f"odometry timestamp age {age:.3f}s outside [0, {c.pose_max_age_sec:.3f})s"
        elif self.pose and at <= self.pose.stamp_ns:
            reason = "odometry timestamp did not advance"
        if reason:
            self._reject_odom(reason)
            return
        try:
            q = (p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w)
            r = rotation_matrix(q)
            position = np.array([p.position.x, p.position.y, p.position.z])
            if not np.isfinite(position).all():
                raise ValueError("nonfinite odometry")
            if message.child_frame_id != c.base_frame:
                mounting = self.buffer.lookup_transform(message.child_frame_id, c.base_frame, Time())
                t, b = mounting.transform.translation, mounting.transform.rotation
                rotation_matrix((b.x, b.y, b.z, b.w))
                offset = np.array([t.x, t.y, t.z])
                if not np.isfinite(offset).all():
                    raise ValueError("nonfinite mounting")
                position += r @ offset
                q = quaternion_product(q, (b.x, b.y, b.z, b.w))
        except TransformException as exc:
            self._reject_odom(f"mounting TF {message.child_frame_id} <- {c.base_frame} unavailable: {exc}")
            return
        except ValueError as exc:
            self._reject_odom(f"invalid odometry or mounting: {exc}")
            return
        output = PoseWithCovarianceStamped()
        output.header = message.header
        output.pose.pose.position.x, output.pose.pose.position.y, output.pose.pose.position.z = map(float, position)
        o = output.pose.pose.orientation
        o.x, o.y, o.z, o.w = map(float, q)
        # FASTLIO does not supply a valid covariance. Keep it unknown (zeros),
        # never fabricate confidence or copy a covariance in a different frame.
        self.pose = PoseSample(at, float(position[0]), float(position[1]), yaw_from_quaternion(o))
        self.history.append(self.pose)
        self.pose_received = time.monotonic()
        self._retry_scan_pairing(now)
        self.odom_rejection_reason = ""
        if not self.gate.initial_pose_received:
            self.gate.accept_initial_pose(at, "fastlio_odometry")
        self.pose_pub.publish(output)
        if self.get_parameter("publish_base_tf").value:
            tf = TransformStamped()
            tf.header = output.header
            tf.child_frame_id = c.base_frame
            tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = map(float, position)
            tf.transform.rotation = o
            self.broadcaster.sendTransform(tf)

    def _reject_odom(self, reason):
        # Raw reception must never renew the accepted-pose watchdog.
        self.odom_rejected += 1
        self.odom_rejection_reason = reason

    def _pose_input_status(self, now, mono):
        raw_age = None if self.odom_received is None else mono-self.odom_received
        accepted_age = None if self.pose is None else mono-self.pose_received
        source = self.get_parameter("odom_topic").value
        if raw_age is None:
            error = f"no odometry received on {source}"
        elif raw_age >= self.config.pose_max_age_sec:
            error = f"odometry receive stream stopped on {source}: {raw_age:.3f}s since last message"
        elif self.odom_rejection_reason:
            error = "odometry rejected: " + self.odom_rejection_reason
        else:
            error = ""
        return dict(error=error, messages_received=self.odom_messages,
                    messages_rejected=self.odom_rejected,
                    raw_receive_age_sec=raw_age,
                    raw_stamp_age_sec=None if self.odom_stamp_ns is None else (now-self.odom_stamp_ns)/1e9,
                    accepted_receive_age_sec=accepted_age,
                    frame_id=self.odom_frame_id, child_frame_id=self.odom_child_frame_id,
                    last_rejection_reason=self.odom_rejection_reason,
                    max_age_sec=self.config.pose_max_age_sec)

    def _scan(self, message):
        at, now = stamp_ns(message.header.stamp), self.get_clock().now().nanoseconds
        if (message.header.frame_id != self.config.base_frame or at <= self.reset_ns
                or not 0 <= now-at < self.config.scan_max_age_sec*1e9
                or at <= self.last_scan_stamp_ns):
            return
        if (not message.ranges or not math.isfinite(message.angle_min)
                or not math.isfinite(message.angle_increment) or message.angle_increment <= 0
                or not math.isfinite(message.range_min) or not math.isfinite(message.range_max)
                or not 0 <= message.range_min < message.range_max):
            return
        self.last_scan_stamp_ns = at
        self.scan_received = time.monotonic()
        self.pending_scans.append(message)
        self.scan = self._scan_quality(message)
        if self.scan.overlap_fraction is None:
            self._retry_scan_pairing(now)
        else:
            self.pending_scans.clear()

    def _scan_quality(self, message):
        at = stamp_ns(message.header.stamp)
        ranges = np.array(message.ranges)
        indices = np.flatnonzero(np.isfinite(ranges) & (ranges >= message.range_min) & (ranges <= message.range_max))
        overlap = None
        if self.history:
            p = min(self.history, key=lambda v: abs(v.stamp_ns-at))
            if abs(p.stamp_ns-at) <= 100_000_000 and len(indices):
                chosen = indices[::max(1, len(indices)//240)]
                angles = message.angle_min + chosen*message.angle_increment + p.yaw
                points = np.c_[p.x+ranges[chosen]*np.cos(angles), p.y+ranges[chosen]*np.sin(angles)]
                overlap = occupied_map_overlap(points.tolist(), self.metadata["resolution"],
                    self.cells.shape[1], self.cells.shape[0], self.cells.reshape(-1).tolist(),
                    *self.metadata["origin"], radius_m=self.config.scan_map_match_radius_m)
        return ScanQuality(at, len(indices)/len(ranges), overlap,
                           message.header.frame_id, pairing_pending=overlap is None)

    def _retry_scan_pairing(self, now):
        # Retry on odometry arrival, keeping older scans when odometry lags
        # more than one scan. Never renew their original timestamps.
        fresh = [m for m in self.pending_scans
                 if 0 <= now-stamp_ns(m.header.stamp) < self.config.scan_max_age_sec*1e9]
        for message in reversed(fresh):
            at = stamp_ns(message.header.stamp)
            if not any(abs(p.stamp_ns-at) <= 100_000_000 for p in self.history):
                continue
            quality = self._scan_quality(message)
            if quality.overlap_fraction is not None:
                self.scan = quality
                fresh = [m for m in fresh if stamp_ns(m.header.stamp) > quality.stamp_ns]
                break
        self.pending_scans = deque(fresh, maxlen=10)

    def _recheck(self, request, response):
        self.gate.reset("rechecking FASTLIO; this does not reset the FASTLIO estimator")
        self.pose = self.scan = None
        self.history.clear()
        self.pending_scans.clear()
        self.last_scan_stamp_ns = 0
        self.reset_ns = self.get_clock().now().nanoseconds
        self._tick()
        response.success = True
        response.message = json_status(dict(reset_stamp_ns=self.reset_ns,
            message="Readiness reset; waiting for new odometry and scans. Estimator unchanged."))
        return response

    def _tick(self):
        now, mono = self.get_clock().now().nanoseconds, time.monotonic()
        if now < self.last_clock:
            self.gate.mark_paused("clock moved backwards; restart or explicitly recheck localization")
        self.last_clock = now
        fresh = (mono-self.pose_received < self.config.pose_max_age_sec
                 and mono-self.scan_received < self.config.scan_max_age_sec)
        self.gate.update(now, fresh, self.pose, self.scan)
        status = self.gate.as_dict(now)
        pose_input = self._pose_input_status(now, mono)
        if pose_input["error"] and mono-self.started_at >= self.config.pose_max_age_sec:
            self.get_logger().warning(pose_input["error"], throttle_duration_sec=5.)
        status.update(backend="fastlio", map_name=self.map_name, reset_stamp_ns=self.reset_ns,
                      map_source=self.metadata.get("source", "map.pgm"),
                      map_fit_quality=self.metadata.get("fit_quality"),
                      pose_source=self.get_parameter("odom_topic").value,
                      pose_input=pose_input,
                      covariance_available=False, estimator_reset_supported=False)
        self.status_pub.publish(String(data=json_status(status)))
        self.ready_pub.publish(Bool(data=self.gate.ready))


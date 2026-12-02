from dataclasses import fields
import math
import numpy as np

from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from interfaces.msg import CustomMsg
from tf2_ros import Buffer, TransformException, TransformListener

from .mid360 import ProjectionConfig, project_points, rotation_matrix
from .livox_cdr import decode_custom_msg
from .ros_support import stamp


class Mid360Scan(Node):
    def __init__(self, **kwargs):
        super().__init__("pool_mid360", **kwargs)
        for name, default in (("cloud_topic", "/livox/lidar"),
                              ("scan_topic", "/pool_cleaning/scan"),
                              ("base_frame", "base_link"),
                              ("cloud_max_age_sec", .50)):
            self.declare_parameter(name, default)
        self.cloud_max_age_sec = self.get_parameter("cloud_max_age_sec").value
        if not math.isfinite(self.cloud_max_age_sec) or self.cloud_max_age_sec <= 0:
            raise ValueError("cloud_max_age_sec must be positive and finite")
        for f in fields(ProjectionConfig()):
            self.declare_parameter(f.name, getattr(ProjectionConfig(), f.name))
        self.config = ProjectionConfig(**{f.name: self.get_parameter(f.name).value
                                          for f in fields(ProjectionConfig())}).validate()
        self.base = self.get_parameter("base_frame").value
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.publisher = self.create_publisher(LaserScan, self.get_parameter("scan_topic").value, qos)
        self.subscription = self.create_subscription(
            CustomMsg, self.get_parameter("cloud_topic").value, self._cloud, qos, raw=True)
        self.last_stamp = 0

    def _reject(self, reason):
        self.get_logger().warning("MID360 scan dropped: " + reason, throttle_duration_sec=5.)

    def _cloud(self, raw):
        try:
            packet = decode_custom_msg(raw)
        except ValueError as error:
            self._reject(str(error))
            return
        at, now = packet.stamp_ns, self.get_clock().now().nanoseconds
        if at <= self.last_stamp or not 0 <= now-at < self.cloud_max_age_sec * 1e9:
            self._reject(f"old/repeated/future packet; age={(now-at)/1e6:.1f} ms "
                         f"(limit {self.cloud_max_age_sec * 1000:.0f} ms)")
            return
        self.last_stamp = at
        duration = int(packet.points["offset_time"].max())
        if duration > 125_000_000 or at+duration > now+5_000_000:
            self._reject(f"packet timing invalid; duration={duration/1e6:.1f} ms")
            return
        try:
            transform = self.buffer.lookup_transform(self.base, packet.frame_id, Time())
            t, q = transform.transform.translation, transform.transform.rotation
            rotation = rotation_matrix((q.x, q.y, q.z, q.w))
            if not all(math.isfinite(v) for v in (t.x, t.y, t.z)):
                self._reject("nonfinite mounting translation")
                return
        except (TransformException, ValueError) as error:
            self._reject(f"mounting TF {packet.frame_id} -> {self.base}: {error}")
            return  # No guessed extrinsic and no newly stamped copy of old data.
        # Match FASTLIO's Livox return-type filter; do not fill missing bins.
        returns = packet.points[(packet.points["tag"] & 0x30) <= 0x10]
        ranges = project_points(returns["xyz"], rotation, (t.x, t.y, t.z), self.config)
        scan = LaserScan()
        scan.header.stamp = stamp(at)  # Oldest sample, not callback time.
        scan.header.frame_id = self.base
        scan.angle_min = -math.pi
        scan.angle_increment = 2*math.pi/self.config.bins
        scan.angle_max = scan.angle_min + (self.config.bins-1)*scan.angle_increment
        scan.time_increment = 0.  # Livox points do not form an ordered angular sweep.
        scan.scan_time = duration/1e9
        scan.range_min, scan.range_max = self.config.range_min_m, self.config.range_max_m
        scan.ranges = ranges.astype(np.float32).tolist()
        self.publisher.publish(scan)


def main(args=None):
    from .runner import run
    run(Mid360Scan, args)

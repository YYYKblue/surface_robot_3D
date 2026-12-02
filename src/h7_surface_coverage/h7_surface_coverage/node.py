"""Publish a map route and patrol its longer side from the nearest waypoint."""
import json
import math
from pathlib import Path
import time
import uuid

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry, Path as PathMessage
from std_msgs.msg import String
from std_srvs.srv import Trigger
from interfaces.msg import ActuatorCommand, ControlState
from interfaces.srv import AcquireControl, ReleaseControl
from fastlio_localization.readiness import yaw_from_quaternion
from h7_robot_bringup.map_config import default_map_root
from h7_robot_bringup.ros_support import stamp, stamp_ns
from h7_robot_bringup.runner import run

from .planner import load_plan
from .route import Demand, Follower
from .paired import PairedRun, available
from h7_underwater_motion.protocol import COMMAND_TOPIC, STATUS_TOPIC


POSE_LIFETIME_NS = 500_000_000


class CoverageNode(Node):
    def __init__(self):
        super().__init__('bow_coverage')
        directory = self.declare_parameter('map_dir', '').value
        if not directory:
            raise ValueError('map_dir must select the localization map')
        self.directory = Path(directory).expanduser()
        if not self.directory.is_absolute():
            self.directory = default_map_root()/self.directory
        heading = self.declare_parameter('heading_deg', -1000.).value
        _, route, source = load_plan(
            self.directory, heading_deg=None if heading == -1000. else heading,
            boundary_file=self.declare_parameter('boundary_file', '').value)
        self.follower = Follower(route)
        self.pose = None
        self.owner = 'bow:' + uuid.uuid4().hex
        self.token = ''
        self.sequence = 0
        self.granted_ns = 0
        self.pending = None
        self.acquire_deadline = 0.
        self.run_id = ''
        self.logged_end = ''
        self.reason = ''
        self.live = self.declare_parameter('output_enabled', False).value
        if self.declare_parameter('use_fastlio_odom', False).value:
            self.pose_topic = '/lidar_localization'
            pose_type = Odometry
        else:
            self.pose_topic = '/pool_cleaning/map_pose'
            pose_type = PoseWithCovarianceStamped
        self.pose_sub = self.create_subscription(pose_type, self.pose_topic, self.on_pose, qos_profile_sensor_data)
        self.preview = self.create_publisher(ActuatorCommand, '/bow_coverage/command_preview', 2)
        self.status = self.create_publisher(String, '/bow_coverage/status', 2)
        latched = QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.path_pub = self.create_publisher(PathMessage, '/bow_coverage/path', latched)
        if self.live:
            prefix = '/pool_cleaning/hardware/'
            self.acquire = self.create_client(AcquireControl, prefix+'acquire_control')
            self.release = self.create_client(ReleaseControl, prefix+'release_control')
            self.hardware = self.create_publisher(ActuatorCommand, prefix+'actuator_command',
                QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT))
            self.state_sub = self.create_subscription(ControlState, prefix+'control_state', self.on_state, 1)
        self.service = self.create_service(Trigger, '/bow_coverage/start', self.start,
                                           callback_group=ReentrantCallbackGroup())
        self.paired = None
        self.under_status = {}
        self.under_pub = self.create_publisher(String, COMMAND_TOPIC, 10)
        self.create_subscription(String, STATUS_TOPIC, self.on_under_status, 1)
        self.create_service(Trigger, '/bow_coverage/start_paired', self.start_paired,
                            callback_group=ReentrantCallbackGroup())
        self.create_service(Trigger, '/bow_coverage/cancel', self.cancel)
        self.timer = self.create_timer(.02,self.tick)
        self.status_timer = self.create_timer(.25,self.publish_status)
        self.publish_path()
        self.get_logger().info(f'{self.directory.name}: {source}, '
                               f'{sum(s.kind=="work" for s in route)} work lines')

    def on_under_status(self, msg):
        try:
            state = json.loads(msg.data)
        except ValueError:
            return
        if isinstance(state, dict):
            self.under_status = state

    def send_under(self, data):
        self.under_pub.publish(String(data=json.dumps(data, allow_nan=False)))

    def publish_path(self):
        path = PathMessage()
        path.header.frame_id = 'map'
        path.header.stamp = self.get_clock().now().to_msg()
        route = self.follower.planned_route
        for xy, yaw in [(s.start,s.yaw) for s in route]+[(route[-1].end,route[-1].yaw)]:
            p = PoseStamped(header=path.header)
            p.pose.position.x, p.pose.position.y = xy
            p.pose.orientation.z = math.sin(yaw/2)
            p.pose.orientation.w = math.cos(yaw/2)
            path.poses.append(p)
        self.path_pub.publish(path)

    def on_pose(self, msg):
        if msg.header.frame_id != 'map' or (isinstance(msg, Odometry) and msg.child_frame_id != 'base_link'):
            return
        p = msg.pose.pose
        xy = p.position.x,p.position.y
        try:
            yaw = yaw_from_quaternion(p.orientation)
        except ValueError:
            return
        at = stamp_ns(msg.header.stamp)
        if all(map(math.isfinite,xy)) and (self.pose is None or at >= self.pose[2]):
            self.pose = xy,yaw,at

    def on_state(self, msg):
        if self.token and stamp_ns(msg.stamp)>self.granted_ns:
            if not msg.motion_authorized or msg.owner!=self.owner or msg.epoch!=self.epoch:
                self.end_pair()
                self.token = ''
                self.follower.phase = 'idle'
                self.reason = msg.reason or 'bridge lease ended'
                self.publish_status()

    def release_token(self, token):
        if self.release.service_is_ready():
            self.release.call_async(ReleaseControl.Request(token=token))

    def release_control(self):
        if self.token:
            self.release_token(self.token)
            self.token = ''

    def start_pose(self):
        if self.pose is None:
            raise ValueError('waiting for '+self.pose_topic)
        xy,yaw,at = self.pose
        if not 0 <= self.get_clock().now().nanoseconds-at < POSE_LIFETIME_NS:
            raise ValueError('waiting for a current '+self.pose_topic)
        return xy, yaw

    async def start_paired(self, request, response):
        return await self.start(request, response, paired=True)

    async def start(self, request, response, paired=False):
        if self.paired or self.pending or self.follower.phase in ('align','track'):
            response.message = 'task already active'
            return response
        attempt = uuid.uuid4().hex
        self.pending = attempt
        self.acquire_deadline = time.monotonic() + 4.
        try:
            xy,yaw = self.start_pose()
            if paired and (not self.live or not available(self.under_status, time.monotonic())):
                raise ValueError('双机巡游需要已启用的水面输出及就绪的水下跟随桥')
            if self.live:
                if not self.acquire.service_is_ready():
                    raise ValueError('hardware acquire service unavailable')
                grant = await self.acquire.call_async(AcquireControl.Request(owner=self.owner))
                if self.pending != attempt or time.monotonic() >= self.acquire_deadline:
                    if grant.success and grant.token:
                        self.release_token(grant.token)
                    response.message = '启动请求已结束'
                    if self.pending == attempt:
                        self.reason = '水面控制权请求超时'
                    return response
                if not grant.success or not grant.token:
                    raise ValueError(grant.message or 'hardware acquire refused')
                self.token,self.epoch = grant.token,grant.epoch
                self.sequence = 0
                self.granted_ns = self.get_clock().now().nanoseconds
                xy,yaw = self.start_pose()
            if paired:
                self.paired = PairedRun(self.under_status, time.monotonic(), attempt, yaw, self.send_under)
            self.run_id = attempt
            waypoint, reverse = self.follower.start(xy)
            self.reason = ''
            self.tick()
            if self.follower.phase == 'cancelled':
                raise ValueError(self.reason or '巡游启动已取消')
            if paired and not self.paired:
                raise ValueError(self.reason or '双机巡游未启动')
            response.success = True
            direction = '反向' if reverse else '正向'
            response.message = f'从规划点 {waypoint+1} {direction}巡游，共 {len(self.follower.route)} 段'
            self.get_logger().info(f'巡游启动 run={attempt} {response.message}')
        except (ValueError,RuntimeError) as exc:
            response.message = str(exc)
            if self.pending == attempt:
                self.release_control()
                self.reason = response.message
        finally:
            if self.pending == attempt:
                self.pending = None
            self.publish_status()
        return response

    def end_pair(self):
        if self.paired:
            self.paired.stop(time.monotonic())
            self.paired = None

    def stop(self):
        self.end_pair()
        self.pending = None
        self.follower.phase = 'cancelled'
        if self.token:
            now = self.get_clock().now().nanoseconds
            stop = ActuatorCommand(token=self.token, sequence=self.sequence, computed_at=stamp(now),
                                   valid_until=stamp(now+150_000_000))
            self.hardware.publish(stop)
            self.release_control()

    def cancel(self, request, response):
        self.stop()
        self.reason = '操作员取消任务'
        self.publish_status()
        response.success, response.message = True, self.reason
        return response

    def tick(self):
        if self.pending and time.monotonic() >= self.acquire_deadline:
            self.pending = None
            self.reason = '水面控制权请求超时'
        if (not self.paired and self.follower.phase not in ('align','track')) or self.pose is None:
            return
        xy,yaw,at = self.pose
        now = self.get_clock().now().nanoseconds
        # Apply the existing localization lifetime and bridge's 150 ms command TTL.
        deadline = min(now+150_000_000,at+POSE_LIFETIME_NS)
        if now < at or now >= deadline:
            if self.paired:
                self.stop()
                self.reason = '双机巡游定位过期'
            return
        complete = False
        demand = Demand()
        try:
            if self.paired:
                leg = self.follower.current if self.follower.phase != 'done' else None
                if leg:
                    self.paired.progress(leg, xy)
                advance = self.paired.step(self.under_status, time.monotonic(), leg.yaw if leg else None)
                if advance and leg:
                    demand = self.follower.update(xy,yaw)
                    if self.follower.phase != 'done' and self.follower.current is not leg:
                        self.paired.progress(self.follower.current, xy)
                self.paired.surface_forward = demand.direction == 1
                complete = advance and leg is None
            else:
                demand = self.follower.update(xy,yaw)
                complete = self.follower.phase == 'done'
        except ValueError as exc:
            self.stop()
            self.reason = str(exc)
            self.publish_status()
            return
        msg = ActuatorCommand(computed_at=stamp(now),valid_until=stamp(deadline),
            mode=ActuatorCommand.BACK if demand.direction in (3,4) else ActuatorCommand.FRONT,
            direction=demand.direction,speed_percent=demand.speed,
            thrust_enabled=bool(demand.fifth),thrust_percent=demand.fifth)
        self.preview.publish(msg)
        if self.token:
            msg.token,msg.sequence = self.token,self.sequence
            self.sequence += 1
            self.hardware.publish(msg)
        if complete:
            self.end_pair()
            self.release_control()
            self.publish_status()

    def publish_status(self):
        f = self.follower
        active = f.phase in ('align','track')
        status = dict(map=self.directory.name,phase='acquiring' if self.pending else f.phase,
                      segment=min(f.index+1,len(f.route)),segment_count=len(f.route),
                      kind=f.current.kind if active else '',output_enabled=self.live,
                      run_id=self.run_id, lease_held=bool(self.token),
                      reason=self.reason)
        status['under_ready'] = bool(available(self.under_status, time.monotonic()))
        status['paired'] = self.paired is not None
        if self.paired:
            if f.phase == 'done':
                status['phase'] = 'finishing'
            status['waiting_under'] = self.paired.waiting
            status['under_phase'] = self.under_status.get('phase')
            status['under_earned_ms'] = self.paired.earned_ms
        self.status.publish(String(data=json.dumps(status)))
        if (self.run_id and self.run_id != self.logged_end and not self.pending
                and not self.token and not self.paired and f.phase in ('done', 'idle', 'cancelled')):
            self.get_logger().info(f"巡游结束 run={self.run_id} phase={f.phase} "
                                   f"segment={status['segment']}/{len(f.route)} reason={self.reason or '正常完成'}")
            self.logged_end = self.run_id

    def destroy_node(self):
        if rclpy.ok():
            self.stop()
        return super().destroy_node()


def main(args=None):
    run(CoverageNode, args)

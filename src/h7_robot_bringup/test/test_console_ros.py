"""Opt-in isolated ROS integration: USV_TEST_ROS=1 ROS_LOCALHOST_ONLY=1.

Use a separate ROS_DOMAIN_ID and source Humble plus the workspace before running.
No hardware is opened and no bridge command is sent.
"""
import json
import os
from pathlib import Path
import sys
import tempfile
import time
import unittest
from unittest.mock import patch
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))


@unittest.skipUnless(os.environ.get('USV_TEST_ROS') == '1' and os.environ.get('ROS_LOCALHOST_ONLY') == '1',
                     'requires explicitly enabled, isolated ROS environment')
class RosIntegrationTests(unittest.TestCase):
    def test_large_occupancy_grid_reaches_gateway_as_metric_thumbnail(self):
        from array import array
        import math
        import struct
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import QoSProfile, DurabilityPolicy
        from nav_msgs.msg import OccupancyGrid
        from h7_robot_bringup.operator_gateway.gateway import Gateway
        from h7_robot_bringup.operator_gateway.grid_wire import MAX_GRID_CELLS
        import base64, zlib
        rclpy.init()
        node = rclpy.create_node('large_grid_gateway_test')
        fixture = rclpy.create_node('large_grid_fixture')
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        executor.add_node(fixture)
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        publisher = fixture.create_publisher(OccupancyGrid, '/map', retained)
        with tempfile.TemporaryDirectory() as temporary:
            gateway = Gateway(Path(temporary), Path(temporary)/'map', node)
            try:
                msg = OccupancyGrid()
                msg.header.frame_id = 'map'
                msg.info.width, msg.info.height, msg.info.resolution = 2001, 2003, .05
                msg.info.origin.position.x, msg.info.origin.position.y = -2., 3.
                msg.info.origin.orientation.z = math.sin(.2)
                msg.info.origin.orientation.w = math.cos(.2)
                msg.data = array('b', [-1])*(2001*2003)
                msg.data[0] = msg.data[-1] = 100
                publisher.publish(msg)
                deadline = time.monotonic()+6
                while not gateway.state.get('grid') and time.monotonic() < deadline:
                    executor.spin_once(timeout_sec=.02)
                    gateway.tick()
                data = gateway.state.get('grid')
                self.assertTrue(data, 'large grid was dropped')
                self.assertEqual((data['width'], data['height']), (1001, 1002))
                self.assertEqual(data['origin'][:2], [-2., 3.])
                self.assertAlmostEqual(data['origin'][2], .4)
                self.assertAlmostEqual(data['resolution'], msg.info.resolution*2)
                # OccupancyGrid serializes resolution as float32.
                wire_resolution = struct.unpack('f', struct.pack('f', msg.info.resolution))[0]
                self.assertEqual(data['extent'], [2001*wire_resolution, 2003*wire_resolution])
                self.assertEqual(data['cells'][0], 100)
                self.assertEqual(data['cells'][-1], 100)
                self.assertEqual(data['cells'][1], -1)
                self.assertLessEqual(len(data['cells']), MAX_GRID_CELLS)
                wire = gateway.state.items['grid']['wire']
                self.assertEqual(zlib.decompress(base64.b64decode(wire['data_zlib_base64'])),
                                 bytes(2 if v >= 65 else 1 if v >= 0 else 0 for v in data['cells']))
                self.assertEqual(len(msg.data), 2001*2003)
            finally:
                gateway.close()
                executor.shutdown()
                node.destroy_node()
                fixture.destroy_node()
                rclpy.shutdown()

    def test_mapping_preview_receives_live_scans_without_global_map(self):
        import struct
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from sensor_msgs.msg import PointCloud2, PointField
        from nav_msgs.msg import Odometry
        from h7_robot_bringup.operator_gateway.gateway import Gateway
        rclpy.init()
        node = rclpy.create_node('mapping_preview_test')
        fixture = rclpy.create_node('mapping_preview_fixture')
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        executor.add_node(fixture)
        with tempfile.TemporaryDirectory() as temporary:
            gateway = Gateway(Path(temporary), Path(temporary)/'map', node)
            publisher = fixture.create_publisher(PointCloud2, '/cloud_registered', 1)
            poses = fixture.create_publisher(Odometry, '/odom_fix', 1)
            msg = PointCloud2()
            msg.header.frame_id = 'map'
            points = [(i*.025, 1.02, j*.025-.15) for i in range(80) for j in range(16)]
            msg.width, msg.height, msg.point_step, msg.row_step = len(points), 1, 12, len(points)*12
            msg.fields = [PointField(name=name, offset=i*4, datatype=PointField.FLOAT32, count=1)
                          for i, name in enumerate(('x', 'y', 'z'))]
            msg.data = b''.join(struct.pack('<3f', *p) for p in points)
            try:
                with patch.object(gateway.processes, 'running', return_value=True):
                    until = time.monotonic()+5
                    while not gateway.state.get('cloud').get('tiles') and time.monotonic() < until:
                        msg.header.stamp = fixture.get_clock().now().to_msg()
                        pose = Odometry()
                        pose.header = msg.header
                        pose.child_frame_id = 'body'
                        pose.pose.pose.orientation.w = 1.
                        poses.publish(pose)
                        executor.spin_once(timeout_sec=.05)
                        publisher.publish(msg)
                        executor.spin_once(timeout_sec=.05)
                        gateway.tick()
                    self.assertTrue(gateway.state.get('cloud')['edges'])
                    self.assertTrue(gateway.state.get('cloud')['tiles'])
                    self.assertTrue(gateway.state.get('cloud')['scan_live'])
                    self.assertIn('实测边线', gateway.state.get('cloud')['name'])
                    # Once a scan expires, publishing it again must not turn
                    # cached geometry into apparently live telemetry.
                    deadline = time.monotonic()+2.3
                    while time.monotonic() < deadline:
                        executor.spin_once(timeout_sec=.05)
                        gateway.tick()
                    seq = gateway.state.items['cloud']['seq']
                    for _ in range(10):
                        publisher.publish(msg)
                        executor.spin_once(timeout_sec=.05)
                        gateway.tick()
                    self.assertEqual(gateway.state.items['cloud']['seq'], seq)
            finally:
                gateway.close()
                executor.shutdown()
                node.destroy_node()
                fixture.destroy_node()
                rclpy.shutdown()

    def test_driver_initialization_failure_exits_instead_of_remaining_alive(self):
        import subprocess
        from ament_index_python.packages import get_package_prefix, get_package_share_directory
        executable = Path(os.environ.get('LIVOX_TEST_EXECUTABLE') or
            str(Path(get_package_prefix('livox_ros_driver2'))/'lib/livox_ros_driver2/livox_ros_driver2_node'))
        config = Path(get_package_share_directory('livox_ros_driver2'))/'config/MID360s_config.json'
        # A documentation-only address: SDK binding fails before discovery starts.
        data = json.loads(config.read_text())
        for host in data['Mid360s']['host_net_info']:
            host['host_ip'] = '192.0.2.254'
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary)/'invalid_host.json'
            path.write_text(json.dumps(data))
            result = subprocess.run([str(executable), '--ros-args', '-p', 'user_config_path:='+str(path)],
                                    capture_output=True, text=True, timeout=10, cwd=temporary)
        self.assertEqual(result.returncode, 1)
        self.assertIn('Livox SDK initialization failed', result.stdout+result.stderr)

    def test_grid_subscriber_does_not_crash_fastlio_without_optional_pgm_converter(self):
        import signal
        import subprocess
        import rclpy
        from ament_index_python.packages import get_package_prefix, get_package_share_directory
        from nav_msgs.msg import OccupancyGrid
        from sensor_msgs.msg import PointCloud2
        executable = Path(get_package_prefix('fastlio_localization'))/'lib/fastlio_localization/fastlio_localization_ros2'
        config = Path(get_package_share_directory('fastlio_localization'))/'config/ros2_mid360_indoor.yaml'
        rclpy.init()
        node = rclpy.create_node('grid_subscription_regression')
        clouds = []
        node.create_subscription(OccupancyGrid, '/grid_map', lambda _: None, 1)
        node.create_subscription(PointCloud2, '/global_map', clouds.append, 1)
        try:
            with tempfile.TemporaryDirectory() as temporary:
                root = Path(temporary)
                def pcd(name, fields, points):
                    fields = fields.split()
                    header = ('VERSION .7\nFIELDS '+' '.join(fields)+'\nSIZE '+' '.join(['4']*len(fields))+
                              '\nTYPE '+' '.join(['F']*len(fields))+'\nCOUNT '+' '.join(['1']*len(fields))+
                              f'\nWIDTH {len(points)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(points)}\nDATA ascii\n')
                    (root/name).write_text(header+'\n'.join(' '.join(map(str, p)) for p in points)+'\n')
                pcd('globalmap.pcd', 'x y z intensity normal_x normal_y normal_z curvature',
                    [(x*.1, y*.1, z*.1, 1, 0, 0, 0, 0) for x in range(30) for y in range(20) for z in range(10)])
                pcd('trajectory.pcd', 'x y z intensity roll pitch yaw time',
                    [(i*.1, 0, 0, 1, 0, 0, 0, i) for i in range(12)])
                with (root/'localizer.log').open('w') as output:
                    process = subprocess.Popen([str(executable), '--ros-args', '--params-file', str(config),
                        '-p', 'map_path:='+str(root), '-p', 'map_name:=.',
                        '-p', 'lidar_topic:=/test/no_lidar', '-p', 'imu_topic:=/test/no_imu'],
                        stdout=output, stderr=subprocess.STDOUT, start_new_session=True)
                    try:
                        until = time.monotonic()+25
                        while len(clouds) < 3 and time.monotonic() < until:
                            rclpy.spin_once(node, timeout_sec=.1)
                            self.assertIsNone(process.poll(), (root/'localizer.log').read_text())
                        self.assertGreaterEqual(len(clouds), 3, (root/'localizer.log').read_text())
                    finally:
                        if process.poll() is None:
                            process.send_signal(signal.SIGINT)
                            try:
                                process.wait(5)
                            except subprocess.TimeoutExpired:
                                os.killpg(process.pid, signal.SIGKILL)
                                process.wait(3)
        finally:
            node.destroy_node()
            rclpy.shutdown()

    def test_retained_map_plan_pose_status_and_trigger_response(self):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import QoSProfile, DurabilityPolicy
        from nav_msgs.msg import OccupancyGrid, Odometry, Path as RosPath
        from geometry_msgs.msg import PoseStamped
        from interfaces.msg import CustomMsg, CustomPoint
        from sensor_msgs.msg import Imu
        from std_msgs.msg import String
        from std_srvs.srv import Trigger
        from h7_robot_bringup.operator_gateway.gateway import Gateway
        rclpy.init()
        fixture = rclpy.create_node('ui_test_fixture')
        node = rclpy.create_node('ui_gateway_test')
        executor = SingleThreadedExecutor()
        executor.add_node(fixture)
        executor.add_node(node)
        temp = tempfile.TemporaryDirectory()
        root = Path(temp.name)
        directory = root/'map'/'a'
        directory.mkdir(parents=True)
        (directory/'map.pgm').write_bytes(b'P5\n2 2\n255\n'+bytes([0, 255, 255, 0]))
        (directory/'map.yaml').write_text('image: /nano/map.pgm\nresolution: 0.1\norigin: [1, 2, 0]\n')
        for name in ('globalmap.pcd', 'trajectory.pcd'):
            (directory/name).write_bytes(b'fixture')
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        map_pub = fixture.create_publisher(OccupancyGrid, '/map', retained)
        path_pub = fixture.create_publisher(RosPath, '/bow_coverage/path', retained)
        local_pub = fixture.create_publisher(String, '/pool_cleaning/localization_status', retained)
        task_pub = fixture.create_publisher(String, '/bow_coverage/status', 5)
        pose_pub = fixture.create_publisher(Odometry, '/lidar_localization', 5)
        lidar_pub = fixture.create_publisher(CustomMsg, '/livox/lidar', 5)
        imu_pub = fixture.create_publisher(Imu, '/livox/imu', 5)
        calls = []
        def start(request, response):
            calls.append('start')
            response.success = True
            response.message = 'fixture accepted'
            return response
        service = fixture.create_service(Trigger, '/bow_coverage/start', start)
        grid = OccupancyGrid()
        grid.header.frame_id = 'map'
        grid.info.width = grid.info.height = 2
        grid.info.resolution = .1
        grid.info.origin.orientation.w = 1.
        grid.data = [0, 100, -1, 0]
        path = RosPath()
        path.header.frame_id = 'map'
        point = PoseStamped()
        point.pose.position.x = 1.
        path.poses = [point]
        map_pub.publish(grid)
        path_pub.publish(path)
        local_pub.publish(String(data=json.dumps({'map_name': 'a', 'state': 'LOCALIZATION_READY'})))
        gateway = Gateway(root, root/'map', node)
        gateway.active_map = 'a'
        def pump(predicate, publish=None, timeout=5):
            deadline = time.monotonic()+timeout
            while not predicate() and time.monotonic() < deadline:
                if publish:
                    publish()
                executor.spin_once(timeout_sec=.02)
                gateway.tick()
            self.assertTrue(predicate())
        try:
            pump(lambda: gateway.state.get('grid') and gateway.state.get('bow_plan') and gateway.state.get('localization'))
            self.assertEqual(list(gateway.state.get('grid')['cells']), [0, 100, -1, 0])
            self.assertEqual(gateway.state.get('bow_plan')['points'], [[1., 0.]])
            pose = Odometry()
            pose.header.frame_id = 'map'
            pose.child_frame_id = 'base_link'
            pose.pose.pose.position.x = 2.
            pose.pose.pose.orientation.w = 1.
            def publish():
                pose.header.stamp = fixture.get_clock().now().to_msg()
                pose_pub.publish(pose)
                lidar = CustomMsg()
                lidar.header.stamp = pose.header.stamp
                lidar.point_num = 1
                lidar.points = [CustomPoint(x=1.)]
                lidar_pub.publish(lidar)
                imu = Imu()
                imu.header.stamp = pose.header.stamp
                imu.linear_acceleration.z = 9.81
                imu_pub.publish(imu)
                task_pub.publish(String(data='{"phase":"idle","map":"a","output_enabled":true}'))
            pump(lambda: gateway.state.get('pose') and gateway.state.get('bow')
                 and gateway.clients['bow_start'].service_is_ready() and gateway.sensors.snapshot()['ready'], publish)
            self.assertEqual(gateway.state.get('pose')['pose'], [2., 0., 0.])
            with patch.object(gateway.processes, 'launch') as launch:
                gateway.command('bow_start', {'map_name': 'a'})
                pump(lambda: calls)
                pump(lambda: gateway.state.get('service_result').get('success'))
                launch.assert_not_called()
            self.assertTrue(gateway.state.get('service_result')['success'])
            gateway.preview('a')
            gateway.file_job.result(timeout=5)
            gateway.tick()
            self.assertEqual(list(gateway.state.get('preview')['cells']), [0, 100, 100, 0])
            self.assertEqual(gateway.state.get('preview')['width'], 2)
            old = gateway.state.items['pose']['seq']
            pose.child_frame_id = 'lidar'
            for _ in range(10):
                publish()
                executor.spin_once(timeout_sec=.02)
            self.assertEqual(gateway.state.items['pose']['seq'], old)
        finally:
            gateway.close()
            executor.shutdown()
            node.destroy_node(); fixture.destroy_node()
            rclpy.shutdown()
            temp.cleanup()


if __name__ == '__main__':
    unittest.main()

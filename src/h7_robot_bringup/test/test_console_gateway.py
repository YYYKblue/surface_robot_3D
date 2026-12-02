"""Gateway lifecycle and a real loopback ZMQ connection, without hardware."""
from concurrent.futures import Future, ThreadPoolExecutor
import os
from pathlib import Path
import sys
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from h7_robot_bringup.operator_gateway.gateway import Gateway, Processes, State, SensorHealth, map_directory, SERVICES
from h7_robot_bringup.operator_gateway.cloud_projection import CloudPreview
from h7_robot_bringup.operator_gateway.device_service import DeviceService
from h7_robot_bringup.operator_gateway.endpoint import Endpoint
from h7_robot_bringup.operator_gateway.map_preview import GridPreview, PreviewCache


def test_new_ack_and_loss_of_authority_bypass_telemetry_timer():
    endpoint = Endpoint('127.0.0.1', 0, 'surface', Mock())
    endpoint.hub = Mock()
    endpoint.hub.poll.return_value = []
    endpoint.hub.live_clients.return_value = {'ui'}
    endpoint.clients['ui'] = -1
    state = dict(connection_id='board', ack_sequence=9, available=True)
    with patch('h7_robot_bringup.operator_gateway.endpoint.time.monotonic',
               side_effect=[1., 1.001, 1.002, 1.003, 1.056]):
        endpoint.poll(state)
        endpoint.poll(state)
        endpoint.poll(dict(state, ack_sequence=10))
        endpoint.poll(dict(state, ack_sequence=10, available=False))
        endpoint.poll(dict(state, ack_sequence=10, available=False))
    packets = [call.args[1] for call in endpoint.hub.send.call_args_list]
    assert [(p['state']['ack_sequence'], p['drive_output']['available']) for p in packets] == [
        (9, True), (10, True), (10, False), (10, False)]


class GatewayTests(unittest.TestCase):
    def test_removed_task_requests_do_not_launch_or_send_controls(self):
        from h7_robot_bringup.operator_gateway.navigation import Navigation
        gateway = self.g
        navigation = Navigation(gateway)
        with patch.object(gateway.processes, 'launch') as launch:
            for action in ('preview', 'start', 'attach', 'follow', 'cancel'):
                with self.subTest(action=action), self.assertRaisesRegex(ValueError, '不支持'):
                    navigation.request(Mock(), 'ui', dict(op='task', request_id='old-client',
                                       map_name='a', task_type='h7_edge', action=action))
            launch.assert_not_called()
        for client in gateway.clients.values():
            client.call_async.assert_not_called()

    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        root = Path(self.temp.name)
        (root/'map'/'a').mkdir(parents=True)
        (root/'map'/'b').mkdir()
        self.g = Gateway.__new__(Gateway)
        self.g.state = State()
        self.g.sensors = SensorHealth()
        self.g.sensor_was_ready = False
        self.g.cloud_projection = CloudPreview()
        with patch.dict(os.environ, {'GUANGZHI_ROBOT_SERVICE': ''}):
            self.g.device_service = DeviceService()
        for kind in ('lidar', 'imu'):
            self.g.sensors.observe(kind, 100., 100.)
        self.g.workspace, self.g.root = root, root/'map'
        self.g.node = Mock()
        self.g.node.get_node_names.return_value = []
        self.g.processes = Processes(self.g.state, root, root/'map')
        self.g.clients = {key: Mock() for key in SERVICES}
        for client in self.g.clients.values():
            client.service_is_ready.return_value = False
        self.g.pending = {}
        self.g.automatic = None
        self.g.active_map = 'a'
        self.g.last_client = {}
        self.g.last_mapping_edge_ns = 0
        self.g.stop_request = None
        self.g.file_job = None
        self.g.preview_requested = ''
        self.g.preview_job_name = ''
        self.g.executor = ThreadPoolExecutor(max_workers=1)
        self.g.preview_cache = PreviewCache()
        self.g.grid_preview = GridPreview()
        self.g.trigger = SimpleNamespace(Request=lambda: object())

    def tearDown(self):
        self.g.cloud_projection.close()
        self.g.grid_preview.close()
        self.g.executor.shutdown()
        self.temp.cleanup()

    def test_reset_cancels_pending_start_and_rejects_new_work(self):
        self.g.device_service.available = True
        pending_start = Mock()
        self.g.pending['bow_start'] = (pending_start, time.monotonic())
        self.g.automatic = {'stage': 'waiting'}
        with patch.object(self.g.processes, 'launch') as launch:
            result = self.g.command('device_reset', {'confirmed': True})
            self.assertIn('重置', result)
            pending_start.cancel.assert_called_once()
            self.assertIsNone(self.g.automatic)
            for command in ('mapping_start', 'bow_start', 'localize', 'device_reset'):
                with self.assertRaisesRegex(ValueError, '正在重置'):
                    self.g.command(command, {'map_name': 'a', 'confirmed': True})
            launch.assert_not_called()

    def test_sensor_loss_pauses_once_and_recovery_does_not_start(self):
        self.g.sensor_was_ready = True
        self.g.state.put('bow', {'phase': 'track'})
        self.g.clients['bow_cancel'].service_is_ready.return_value = True
        self.g.clients['bow_cancel'].call_async.return_value.done.return_value = False
        self.g.sensors.received.clear()
        self.g.tick()
        self.g.clients['bow_cancel'].call_async.assert_called_once()
        self.g.tick()
        self.g.clients['bow_cancel'].call_async.assert_called_once()
        for kind in ('lidar', 'imu'):
            self.g.sensors.observe(kind, 100, 100)
        self.g.tick()
        self.g.clients['bow_start'].call_async.assert_not_called()

    def test_paths_cannot_escape_map_root(self):
        for name in ('../a', '/tmp/a', '..', '', None):
            with self.assertRaises(ValueError):
                map_directory(self.g.root, name)
        (self.g.root/'escape').symlink_to(self.g.workspace, target_is_directory=True)
        with self.assertRaises(ValueError):
            map_directory(self.g.root, 'escape')

    def test_missing_stale_or_invalid_sensors_block_start_but_allow_stop(self):
        self.g.sensors = SensorHealth()
        for kind in ('lidar', 'imu'):
            self.g.sensors.observe(kind, 90., 100.)  # Old timestamps are not live data.
        for command in ('mapping_start', 'localize', 'bow_start'):
            with patch.object(self.g, 'launch_fastlio') as launch:
                with self.assertRaisesRegex(ValueError, '未收到'):
                    self.g.command(command, {'map_name': 'a'})
                launch.assert_not_called()
        self.g.command('bow_cancel', {})
        self.g.sensors.observe('lidar', 100., 100.)
        self.g.sensors.observe('imu', 100., 100., valid=False)
        self.assertFalse(self.g.sensors.snapshot()['ready'])
        self.g.sensors.observe('imu', 100., 100.)
        self.assertTrue(self.g.sensors.snapshot()['ready'])
        self.g.sensors.received['lidar'] -= 3
        self.g.tick()
        self.assertFalse(self.g.state.get('sensors')['ready'])
        with self.assertRaisesRegex(ValueError, '雷达点云'):
            self.g.command('mapping_start', {})

    def test_cannot_map_over_external_localizer_or_controller(self):
        for node in ('fast_lio_sam', 'fastlio_localization', 'bow_coverage'):
            self.g.node.get_node_names.return_value = [node]
            with self.assertRaises(ValueError):
                self.g.command('mapping_start', {})

    def test_only_owned_process_groups_receive_sigint(self):
        child = Mock(pid=98765)
        child.poll.return_value = None
        self.g.processes.owned['mapping'] = child
        with patch('h7_robot_bringup.operator_gateway.gateway.os.killpg') as kill:
            self.g.processes.stop('unowned')
            kill.assert_not_called()
            self.g.processes.stop('mapping')
            self.g.processes.stop('mapping')
            kill.assert_called_once()

    def test_new_map_selection_supersedes_busy_preview(self):
        first, second = Future(), Future()
        with patch.object(self.g.executor, 'submit', side_effect=[first, second]) as submit:
            self.g.preview('a')
            self.g.preview('b')
            submit.assert_called_once()
            first.set_exception(ValueError('obsolete failed read'))
            self.g.tick()
            self.assertFalse(self.g.state.get('preview'))
            self.assertEqual(submit.call_args.args[2], 'b')
            second.set_result(({'map_name': 'b'}, {'map_name': 'b'}))
            self.g.tick()
            self.assertEqual(self.g.state.get('preview')['map_name'], 'b')
            self.assertFalse(self.g.state.get('preview_status')['loading'])

    def test_saved_map_requires_all_files_and_successful_exit(self):
        process = self.g.processes
        process.map_name = 'a'
        process.saving = True
        child = Mock()
        child.poll.return_value = 0
        process.owned['mapping'] = child
        process.tick()
        self.assertFalse(self.g.state.get('map_saved'))
        directory = self.g.root/'a'
        pcd = b'FIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH 1\nHEIGHT 1\nPOINTS 1\nDATA binary\n' + bytes(12)
        for name in ('globalmap.pcd', 'trajectory.pcd'):
            (directory/name).write_bytes(pcd)
        pgm = b'P5\n2 1\n255\n\x00\xfe'
        (directory/'map.pgm').write_bytes(pgm)
        metadata = 'image: map.pgm\nresolution: 0.05\norigin: [0, 0, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n'
        (directory/'map.yaml').write_text(metadata)
        for name, invalid in [('map.pgm', pgm[:-1]), ('globalmap.pcd', pcd[:-1]),
                              ('map.yaml', metadata.replace('map.pgm', 'other.pgm').encode())]:
            with self.subTest(name=name):
                original = (directory/name).read_bytes()
                (directory/name).write_bytes(invalid)
                process.saving = True
                process.stopping.add('mapping')
                process.owned['mapping'] = child
                failure, = process.tick()
                self.assertEqual(failure['code'], 0)
                self.assertIn(name, failure['message'])
                self.assertFalse(self.g.state.get('map_saved'))
                (directory/name).write_bytes(original)
        process.owned['mapping'] = child
        process.stopping.add('mapping')
        process.saving = True
        self.g.tick()
        self.assertEqual(self.g.state.get('map_saved')['name'], 'a')
        self.assertEqual([r['name'] for r in self.g.state.get('maps')], ['a'])

    def test_ch12_toggle_uses_live_process_and_discards_old_or_busy_edges(self):
        self.g.mapping_origins = []
        child = Mock(pid=9000)
        child.poll.return_value = None
        def launch(kind, name):
            (self.g.root/name).mkdir()
            self.g.processes.owned[kind] = child
        def edge():
            return SimpleNamespace(data=time.monotonic_ns())
        first = edge()
        with patch.object(self.g, 'launch_fastlio', side_effect=launch) as start, patch('h7_robot_bringup.operator_gateway.gateway.os.killpg') as stop:
            self.g.ch12_edge(SimpleNamespace(data=first.data-310_000_000))
            start.assert_not_called()
            self.g.ch12_edge(first)
            self.g.ch12_edge(first)
            start.assert_called_once()
            stop.assert_not_called()
            self.g.tick()
            self.assertEqual(self.g.state.get('processes')['mapping_source'], 'CH12')
            self.g.ch12_edge(edge())
            self.g.ch12_edge(edge())
            stop.assert_called_once()
            self.g.tick()
            self.assertTrue(self.g.state.get('processes')['saving'])

    def test_ch12_start_rejection_is_visible_and_not_replayed(self):
        self.g.sensors.received.clear()
        edge = SimpleNamespace(data=time.monotonic_ns())
        self.g.ch12_edge(edge)
        self.assertIn('雷达', self.g.state.get('mapping_rc_error')['message'])
        for kind in ('lidar', 'imu'):
            self.g.sensors.observe(kind, 100, 100)
        with patch.object(self.g, 'launch_fastlio') as launch:
            self.g.ch12_edge(edge)
            launch.assert_not_called()

    def test_failed_save_precheck_keeps_mapping_running_for_retry(self):
        process = self.g.processes
        process.map_name = 'a'
        child = Mock(pid=123)
        child.poll.return_value = None
        process.owned['mapping'] = child
        with patch('h7_robot_bringup.operator_gateway.gateway.os.killpg') as kill:
            for name in ('map.yaml', 'map.pgm'):
                path = self.g.root/'a'/name
                if name == 'map.yaml':
                    path.mkdir()
                else:
                    path.symlink_to('/dev/full')
                with self.assertRaisesRegex(ValueError, name):
                    self.g.command('mapping_save', {})
                self.assertFalse(process.saving)
                self.assertNotIn('mapping', process.stopping)
                kill.assert_not_called()
                if path.is_symlink():
                    path.unlink()
                else:
                    path.rmdir()
            self.g.command('mapping_save', {})
            self.g.command('mapping_save', {})
            self.assertTrue(process.saving)
            kill.assert_called_once()

    def test_save_wait_reports_written_files_without_claiming_process_exited(self):
        process = self.g.processes
        process.map_name = 'a'
        process.saving = True
        process.owned['mapping'] = Mock(pid=123)
        process.owned['mapping'].poll.return_value = None
        with patch('h7_robot_bringup.operator_gateway.gateway.os.killpg'):
            process.stop('mapping')
        process.save_started -= 45
        process.output('mapping', 999, 'Mapping saved; worker threads stopped cleanly.')
        self.assertFalse(process.save_written)
        process.output('mapping', 123, 'Mapping saved; worker threads stopped cleanly.')
        process.tick()
        status = self.g.state.get('processes')
        self.assertIn('等待退出并检查文件', status['save_message'])
        self.assertIn('等待过长', status['save_message'])
        self.assertGreaterEqual(status['save_elapsed'], 45)
        self.assertTrue(status['saving'])
        self.assertFalse(self.g.state.get('map_saved'))

    def test_mapping_save_abort_reports_error_even_with_files_present(self):
        for name in ('globalmap.pcd', 'trajectory.pcd', 'map.yaml', 'map.pgm'):
            (self.g.root/'a'/name).write_bytes(b'test')
        process = self.g.processes
        process.map_name = 'a'
        process.saving = True
        process.stopping.add('mapping')
        process.owned['mapping'] = Mock()
        process.owned['mapping'].poll.return_value = -6
        self.g.tick()
        self.assertFalse(self.g.state.get('map_saved'))
        failure = self.g.state.get('process_error')
        self.assertEqual(failure['kind'], 'mapping')
        self.assertIn('-6', failure['message'])

    def test_localization_uses_original_launch_and_calibration(self):
        with patch.object(self.g.processes, 'launch') as launch:
            self.g.launch_fastlio('localization', 'a')
        args = launch.call_args.args[1]
        self.assertIn('run_mid360_indoor.py', args)
        self.assertIn('start_rviz:=false', args)
        self.assertIn('map_path:='+str(self.g.root), args)

    def test_busy_preview_does_not_report_successful_localization_as_failed(self):
        for name in ('globalmap.pcd', 'trajectory.pcd'):
            (self.g.root/'a'/name).write_text('fixture')
        with patch.object(self.g, 'launch_fastlio') as launch, \
             patch.object(self.g, 'preview', side_effect=ValueError('busy')):
            self.g.command('localize', {'map_name': 'a'})
        launch.assert_called_once_with('localization', 'a')
        self.assertEqual(self.g.state.get('active_map'), {'name': 'a'})
        self.assertIsNone(self.g.automatic)

    def test_real_preview_failure_keeps_localization_and_pose_state(self):
        root = self.g.root/'a'
        for name in ('globalmap.pcd', 'trajectory.pcd'):
            (root/name).write_text('fixture')
        (root/'map.yaml').write_text('resolution: .05\norigin: [0, 0, 0]\n')
        (root/'map.pgm').write_bytes(b'P5\n59423 26912\n255\n')
        with patch.object(self.g, 'launch_fastlio') as launch:
            self.g.command('localize', {'map_name': 'a'})
            self.g.state.put('pose', dict(pose=[1, 2, 0], frame='map'))
            with self.assertRaises(ValueError):
                self.g.file_job.result(timeout=3)
            self.g.tick()
        launch.assert_called_once_with('localization', 'a')
        self.assertEqual(self.g.state.get('active_map')['name'], 'a')
        self.assertEqual(self.g.state.get('pose')['pose'], [1, 2, 0])
        failure = self.g.state.get('preview_status')['message']
        self.assertIn('预览加载失败', failure)
        self.assertIn('数据不完整', failure)
        self.assertNotIn('漂移', failure)
        self.assertFalse(self.g.state.get('process_error'))

    def test_cancel_without_controller_is_not_reported_as_pending(self):
        self.g.clients['safe_stop'].service_is_ready.return_value = True
        with patch.object(self.g.processes, 'stop') as stop:
            message = self.g.command('bow_cancel', {})
        self.assertIn('当前没有自动任务', message)
        self.assertNotIn('等待控制器', self.g.state.get('preparation')['message'])
        self.assertNotIn(('localization',), [call.args for call in stop.call_args_list])

    def test_cancel_preparation_never_stops_localization(self):
        self.g.automatic = {'stage': 'planning'}
        with patch.object(self.g.processes, 'stop') as stop:
            message = self.g.command('bow_cancel', {})
        self.assertIn('已撤销', message)
        self.assertIsNone(self.g.automatic)
        self.assertEqual([call.args[0] for call in stop.call_args_list], ['bow'])

    def test_start_waits_for_outstanding_stop_reply(self):
        self.g.pending['bow_cancel'] = (Future(), time.monotonic())
        with self.assertRaisesRegex(ValueError, '停止请求仍在处理'):
            self.g.command('bow_start', {'map_name': 'a'})
        self.g.clients['bow_start'].call_async.assert_not_called()

    def test_cancel_ack_survives_simultaneous_hardware_reply_and_timeout_is_reported(self):
        pause, hardware = Future(), Future()
        for key, future in [('bow_cancel', pause), ('safe_stop', hardware)]:
            self.g.clients[key].service_is_ready.return_value = True
            self.g.clients[key].call_async.return_value = future
        self.g.command('bow_cancel', {})
        pause.set_result(SimpleNamespace(success=True, message='paused'))
        hardware.set_result(SimpleNamespace(success=True, message='neutral requested'))
        self.g.tick()
        self.assertIn('控制器已确认取消', self.g.state.get('stop_result')['message'])
        waiting = Future()
        self.g.clients['bow_cancel'].call_async.return_value = waiting
        self.g.command('bow_cancel', {})
        self.g.pending['bow_cancel'] = (waiting, time.monotonic()-6)
        self.g.tick()
        self.assertFalse(self.g.state.get('stop_result')['success'])
        self.assertIn('5 秒', self.g.state.get('stop_result')['message'])
        self.assertTrue(waiting.cancelled())

    def test_launch_child_crash_is_reported_even_while_parent_lives(self):
        process = self.g.processes
        child = Mock(pid=98765)
        child.poll.return_value = None
        process.owned['localization'] = child
        process.output('localization', child.pid, '\x1b[31m[ERROR] [stdbuf-2]: process has died [pid 98766, exit code -11, cmd test].\x1b[0m')
        with patch('h7_robot_bringup.operator_gateway.gateway.os.killpg') as kill:
            self.g.tick()
        kill.assert_called_once()
        self.assertEqual(self.g.state.get('process_error')['code'], -11)
        self.assertIn('localization', process.stopping)
        self.assertNotIn('\x1b', self.g.state.logs[0]['message'])
        self.assertEqual(self.g.state.logs[0]['level'], 'ERROR')

    def test_map_delete_archives_exact_map_and_preserves_others(self):
        self.g.active_map = ''
        (self.g.root/'a/globalmap.pcd').write_bytes(b'original map')
        message = self.g.command('map_delete', {'map_name': 'a'})
        self.assertIn('回收目录', message)
        archive = next((self.g.root/'.trash').iterdir())
        self.assertEqual((archive/'map/globalmap.pcd').read_bytes(), b'original map')
        self.assertFalse((self.g.root/'a').exists())
        self.assertTrue((self.g.root/'b').is_dir())
        self.assertEqual(self.g.state.get('maps'), [])

    def test_map_delete_rejects_active_external_and_linked_maps(self):
        (self.g.root/'a/globalmap.pcd').write_text('map')
        with self.assertRaises(ValueError):
            self.g.delete_map('a')
        self.g.active_map = ''
        self.g.node.get_node_names.return_value = ['fastlio_localization']
        with self.assertRaises(ValueError):
            self.g.delete_map('a')
        self.g.node.get_node_names.return_value = []
        (self.g.root/'alias').symlink_to(self.g.root/'a')
        for name in ('alias', '../a', '.trash'):
            with self.assertRaises(ValueError):
                self.g.delete_map(name)
        self.assertTrue((self.g.root/'a/globalmap.pcd').is_file())

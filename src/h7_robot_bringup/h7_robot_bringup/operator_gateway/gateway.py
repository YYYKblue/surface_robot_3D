"""Nano-side ROS adapter and UI-owned process lifecycle. No Qt dependency."""
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
import json
import math
import os
from pathlib import Path
import queue
import re
import signal
import subprocess
import threading
import time
import uuid

from ..livox_cdr import decode_custom_msg
from .grid_wire import pack_grid
from .endpoint import Endpoint
from .navigation import Navigation
from .cloud_projection import CloudPreview
from .edge_projection import EdgeProjection, EdgeScan
from .device_service import DeviceService
from .map_preview import GridPreview, PreviewCache, check_save_destination, saved_map_errors

SERVICES = {'safe_stop': '/pool_cleaning/hardware/safe_stop',
            'bow_start': '/bow_coverage/start', 'bow_paired': '/bow_coverage/start_paired', 'bow_cancel': '/bow_coverage/cancel'}
ANSI = re.compile(r'\x1b\[[0-?]*[ -/]*[@-~]')
PROCESS_NAMES = {'localization': '定位程序', 'mapping': '建图程序', 'bow': '弓字形覆盖程序'}


class SensorHealth:
    """Raw input availability, independent of process existence and saved maps."""
    def __init__(self):
        self.received = {}

    def observe(self, kind, stamp, ros_now, valid=True):
        if valid and math.isfinite(stamp) and -.2 <= ros_now-stamp < 2:
            self.received[kind] = time.monotonic()

    def snapshot(self):
        now = time.monotonic()
        status = {kind: kind in self.received and now-self.received[kind] < 2
                  for kind in ('lidar', 'imu')}
        missing = [name for kind, name in (('lidar', '雷达点云'), ('imu', 'IMU')) if not status[kind]]
        return dict(status, ready=not missing, message=(
            '、'.join(missing)+'未收到有效的新数据，请检查雷达驱动和传感器时间' if missing else
            '雷达与 IMU 数据已到达'))


class State:
    def __init__(self):
        self.session = uuid.uuid4().hex
        self.items = {}
        self.seq = 0
        self.navigation_generation = 0
        self.lock = threading.RLock()
        self.logs = deque(maxlen=200)
        self.log_sequence = 0

    def put(self, kind, data, *, wire=None, observed=None):
        if wire is None:
            wire = pack_grid(data) if kind in ('grid', 'cloud', 'preview') else data
        with self.lock:
            self.seq += 1
            self.items[kind] = dict(seq=self.seq, at=time.monotonic() if observed is None else observed, data=data, wire=wire)

    def get(self, kind, max_age=None):
        with self.lock:
            item = self.items.get(kind)
            if item and (max_age is None or time.monotonic()-item['at'] <= max_age):
                return item['data']
        return {}

    def clear_navigation(self):
        with self.lock:
            self.navigation_generation += 1
            for kind in ('grid', 'pose', 'localization', 'preview', 'preparation', 'cloud',
                         'mapping_pose', 'preview_status', 'grid_status', 'bow', 'bow_plan', 'start_ack'):
                self.items.pop(kind, None)

    def log(self, source, message, level='INFO'):
        with self.lock:
            self.log_sequence += 1
            self.logs.append(dict(id=self.log_sequence, stamp=time.time(), source=source,
                                  message=ANSI.sub('', str(message))[-4000:], level=level))
            self.put('logs', list(self.logs))

def map_directory(root, name, exists=True):
    if not isinstance(name, str) or not name or Path(name).name != name or name in ('.', '..'):
        raise ValueError('无效地图名称')
    directory = (root / name).resolve()
    if directory.parent != root.resolve() or (exists and not directory.is_dir()):
        raise ValueError('地图目录不存在或超出地图根目录')
    return directory


class Processes:
    def __init__(self, state, workspace, map_root):
        self.state, self.workspace, self.root = state, workspace, map_root
        self.owned = {}
        self.map_name = ''
        self.mapping_source = ''
        self.save_source = ''
        self.mapping_changed_ns = 0
        self.saving = False
        self.save_started = None
        self.save_written = False
        self.stopping = set()
        self.failures = queue.SimpleQueue()

    def running(self, kind):
        return kind in self.owned and self.owned[kind].poll() is None

    def launch(self, kind, args):
        if self.running(kind):
            raise ValueError(kind+' 已在运行')
        child = subprocess.Popen(args, cwd=str(self.workspace), start_new_session=True,
                                 stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                 text=True, encoding='utf-8', errors='replace')
        self.owned[kind] = child
        if kind == 'mapping':
            self.save_started = None
            self.save_written = False
        def read():
            with child.stdout:
                for line in child.stdout:
                    if line.strip():
                        self.output(kind, child.pid, line)
        threading.Thread(target=read, daemon=True).start()
        self.state.log('启动流程', f'{kind} 已启动，PID {child.pid}')

    def output(self, kind, pid, line):
        line = ANSI.sub('', line).strip()
        upper = line.upper()
        level = 'ERROR' if '[ERROR]' in upper or '[FATAL]' in upper else 'WARN' if '[WARN]' in upper else 'INFO'
        self.state.log(kind, line, level)
        if (kind == 'mapping' and 'Mapping saved; worker threads stopped cleanly.' in line
                and self.owned.get(kind) is not None and self.owned[kind].pid == pid):
            self.save_written = True
        # ROS launch can outlive a dead child (e.g. its static TF node remains).
        match = re.search(r'process has died .*exit code (-?\d+)', line)
        if match and kind in PROCESS_NAMES:
            self.failures.put((kind, pid, int(match.group(1))))

    def stop(self, kind):
        if self.running(kind) and kind not in self.stopping:
            self.stopping.add(kind)
            if kind == 'mapping':
                self.save_started = time.monotonic()
            try:
                os.killpg(self.owned[kind].pid, signal.SIGINT)
            except ProcessLookupError:
                pass  # A child can finish between poll() and killpg().

    def tick(self):
        failures = []
        while not self.failures.empty():
            kind, pid, code = self.failures.get()
            child = self.owned.get(kind)
            if child is not None and child.pid == pid and kind not in self.stopping:
                failures.append(dict(kind=kind, code=code,
                    message=f'{PROCESS_NAMES[kind]}异常退出（{code}），请查看运行日志后重新启动。'))
                self.stop(kind)
        for kind, child in list(self.owned.items()):
            code = child.poll()
            if code is None:
                continue
            del self.owned[kind]
            expected = kind in self.stopping
            self.stopping.discard(kind)
            self.state.log('启动流程', f'{kind} 已退出（{code}）', 'INFO' if expected or code == 0 else 'ERROR')
            if not expected and kind in PROCESS_NAMES:
                failures.append(dict(kind=kind, code=code,
                    message=f'{PROCESS_NAMES[kind]}已退出（{code}），请查看运行日志后重新启动。'))
            if kind == 'mapping' and self.saving:
                self.saving = False
                directory = self.root / self.map_name
                errors = saved_map_errors(directory)
                if not errors and code == 0:
                    self.state.put('map_saved', {'name': self.map_name})
                    self.state.log('建图', '地图保存完成：'+self.map_name)
                else:
                    detail = '、'.join(errors) if errors else '四个文件的格式及长度检查通过，但建图进程异常退出'
                    message = f'地图 {self.map_name} 保存未确认（退出码 {code}）：{detail}'
                    self.state.log('建图', message, 'ERROR')
                    failures.append(dict(kind='mapping', code=code, message=message))
            if kind == 'mapping':
                self.mapping_changed_ns = time.monotonic_ns()
        elapsed = max(0, int(time.monotonic()-self.save_started)) if self.saving and self.save_started is not None else 0
        message = ''
        if self.saving:
            message = ('建图程序已报告保存，等待退出并检查文件' if self.save_written else '正在结束建图并保存地图')+f'（{elapsed} 秒）'
            if elapsed >= 30:
                message += '；退出等待过长，请检查建图日志，尚未确认正常结束'
        self.state.put('processes', dict(running=list(self.owned), stopping=list(self.stopping),
            mapping_source=self.mapping_source, save_source=self.save_source,
            map_name=self.map_name, saving=self.saving, save_elapsed=elapsed,
            save_written=self.save_written, save_message=message))
        return failures

    def close(self):
        # SIGINT lets FAST-LIO save its maps and controllers release ownership.
        for kind in tuple(self.owned):
            self.stop(kind)


class Gateway:
    def __init__(self, workspace, map_root, node):
        from std_srvs.srv import Trigger
        self.trigger = Trigger
        self.node = node
        self.state = State()
        self.sensors = SensorHealth()
        self.sensor_was_ready = False
        self.cloud_projection = CloudPreview(EdgeProjection)
        self.mapping_origins = deque(maxlen=40)
        self.mapping_scan_stamp = None
        self.edge_settings = []
        for name, default in (('edge_min_height_m', -.35), ('edge_max_height_m', .45), ('edge_radius_m', 12.)):
            node.declare_parameter(name, default)
            self.edge_settings.append(node.get_parameter(name).value)
        low, high, radius = self.edge_settings
        if not all(math.isfinite(v) for v in self.edge_settings) or not low < high or not 0 < radius <= 30:
            raise ValueError('无效的建图边线高度或范围配置')
        self.device_service = DeviceService()
        self.state.put('devices', self.device_service.snapshot())
        self.workspace = Path(workspace).resolve()
        self.root = Path(map_root).resolve()
        self.processes = Processes(self.state, self.workspace, self.root)
        self.clients = {k: node.create_client(Trigger, value) for k, value in SERVICES.items()}
        self.pending = {}
        self.executor = ThreadPoolExecutor(max_workers=1)
        self.preview_cache = PreviewCache()
        self.grid_preview = GridPreview()
        self.file_job = None
        self.preview_requested = ''
        self.preview_job_name = ''
        self.automatic = None
        self.active_map = ''
        self.last_client = {}
        self.last_mapping_edge_ns = 0
        self.stop_request = None
        self._subscribe()
        self.maps()

    def maps(self):
        records = []
        if self.root.is_dir():
            for directory in sorted(self.root.iterdir(), reverse=True):
                if not directory.name.startswith('.') and directory.is_dir() and not directory.is_symlink() and (directory/'globalmap.pcd').is_file():
                    records.append(dict(name=directory.name, modified=directory.stat().st_mtime,
                                        grid=(directory/'map.yaml').is_file(),
                                        ready=(directory/'trajectory.pcd').is_file()))
        self.state.put('maps', records)
        self.state.put('map_storage', {'root': str(self.root), 'trash': str(self.root/'.trash')})

    def delete_map(self, name):
        directory = map_directory(self.root, name)
        if (self.root/name).is_symlink() or name.startswith('.'):
            raise ValueError('不能删除链接或内部目录')
        if not (directory/'globalmap.pcd').is_file():
            raise ValueError('所选目录不是可管理的地图')
        # External launch ownership is unknown; do not guess which files it uses.
        if (self.processes.owned or self.automatic or self.active_map
                or any('fastlio' in n.lower() or 'fast_lio' in n.lower()
                       or n in ('pool_localization_manager', 'bow_coverage') for n in self.node.get_node_names())):
            raise ValueError('请先结束建图、定位及自动任务，再删除地图')
        if self.file_job is not None:
            if not self.file_job.done():
                raise ValueError('正在读取地图，请稍后再删除')
            self.file_job = None
        trash = self.root/'.trash'
        if trash.is_symlink():
            raise ValueError('回收目录不能是符号链接')
        trash.mkdir(exist_ok=True)
        archive = trash/(name+'_'+datetime.now().strftime('%Y%m%d_%H%M%S')+'_'+uuid.uuid4().hex[:8])
        archive.mkdir()
        (archive/'restore.json').write_text(json.dumps(dict(map_name=name,
            map_directory=str(directory)), ensure_ascii=False, indent=2))
        directory.rename(archive/'map')
        self.state.put('preview', {})
        if self.state.get('map_saved').get('name') == name:
            self.state.put('map_saved', {})
        self.maps()
        message = '地图已移入回收目录：'+str(archive)
        self.state.log('地图管理', message)
        return message

    def preview(self, name):
        directory = map_directory(self.root, name)
        self.preview_requested = name
        self.state.put('preview_status', dict(map_name=name, loading=True, message='正在读取地图：'+name))
        if self.file_job is None:
            self.preview_job_name = name
            self.file_job = self.executor.submit(self.preview_cache.read, directory, name)

    def service(self, key):
        if key in self.pending:
            raise ValueError('已有相同指令等待控制器确认')
        client = self.clients[key]
        if not client.service_is_ready():
            raise ValueError(SERVICES[key]+' 服务未连接')
        self.pending[key] = (client.call_async(self.trigger.Request()), time.monotonic())

    def navigation_busy(self):
        names = self.node.get_node_names()
        return (self.automatic is not None or self.processes.running('bow')
                or 'bow_coverage' in names or 'pool_localization_manager' in names)

    def active_task(self):
        if self.automatic:
            return 'bow'
        # The service reply can precede the first status after a start.
        ack = self.state.items.get('start_ack')
        if ack and self.state.items.get('bow', {}).get('seq', 0) < ack['seq']:
            return 'bow'
        bow = self.state.get('bow', 3)
        if self.pending.keys() & {'bow_start', 'bow_paired'} or bow.get('phase') in ('acquiring', 'align', 'track', 'finishing'):
            return 'bow'
        return ''

    def discard_starts(self):
        self.state.items.pop('start_ack', None)
        for key in ('bow_start', 'bow_paired'):
            pending = self.pending.pop(key, None)
            if pending:
                pending[0].cancel()

    def prepare_bow(self, selected, client):
        directory = map_directory(self.root, selected)
        if selected != self.active_map:
            raise ValueError('请先加载要规划的地图')
        status = self.state.get('bow', 3)
        if self.clients['bow_start'].service_is_ready() or 'bow_coverage' in self.node.get_node_names():
            if status.get('map') == selected and status.get('output_enabled') and self.state.get('bow_plan').get('map_name') == selected:
                message = '当前地图的弓字形规划已就绪'
                self.state.put('preparation', dict(stage='ready', message=message))
                return message
            raise ValueError('弓字形节点正在启动或配置不匹配，请检查地图和执行模式')
        self.state.items.pop('bow_plan', None)
        self.processes.launch('bow', ['ros2', 'run', 'h7_surface_coverage', 'coverage', '--ros-args',
                                      '-p', 'map_dir:='+str(directory), '-p', 'output_enabled:=true',
                                      '-p', 'use_fastlio_odom:=true'])
        self.automatic = dict(task='bow', stage='bow_preview', client=client, map_name=selected,
                              deadline=time.monotonic()+120)
        self.last_client[client] = time.monotonic()
        self.state.put('preparation', dict(stage='planning', message='正在生成弓字形规划'))
        return '正在生成弓字形规划'

    def ch12_edge(self, msg):
        # Both nodes run on Nano and share CLOCK_MONOTONIC. Never replay an edge
        # from before the latest UI action or one delivered after its RC lifetime.
        stamp = msg.data
        p = self.processes
        if (stamp <= max(self.last_mapping_edge_ns, p.mapping_changed_ns)
                or not 0 <= time.monotonic_ns() - stamp < 300_000_000):
            return
        self.last_mapping_edge_ns = stamp
        if p.saving:
            return
        action = 'mapping_save' if p.running('mapping') else 'mapping_start'
        try:
            self.command(action, {}, source='CH12')
        except Exception as exc:
            message = 'CH12 ' + ('保存' if action == 'mapping_save' else '开始建图') + '失败：' + str(exc)
            self.state.put('mapping_rc_error', {'message': message})
            self.state.log('遥控器', message, 'WARN')

    def command(self, name, args, client='', *, source='UI'):
        p = self.processes
        selected = args.get('map_name', '')
        if name == 'device_reset':
            if self.device_service.deadline is not None:
                raise ValueError('设备正在重置，请等待重新连接')
            message = self.device_service.request(args.get('confirmed'))
            self.state.put('reset_result', {})
            self.automatic = None
            self.discard_starts()
            if self.clients['bow_cancel'].service_is_ready() and 'bow_cancel' not in self.pending:
                self.service('bow_cancel')
            if self.clients['safe_stop'].service_is_ready() and 'safe_stop' not in self.pending:
                try:
                    self.service('safe_stop')
                except Exception as exc:
                    self.state.log('设备重置', str(exc), 'WARN')
            self.state.put('devices', self.device_service.snapshot())
            return message
        if self.device_service.deadline is not None and name not in ('bow_cancel', 'maps'):
            raise ValueError('设备正在重置，请等待重新连接')
        if name in ('mapping_start', 'localize', 'bow_start', 'bow_paired'):
            health = self.sensors.snapshot()
            if not health['ready']:
                raise ValueError(health['message'])
        if name == 'maps':
            self.maps()
        elif name == 'map_delete':
            return self.delete_map(selected)
        elif name == 'preview':
            self.preview(selected)
        elif name == 'mapping_start':
            names = self.node.get_node_names()
            if self.navigation_busy() or p.owned or any('fastlio' in n.lower() or 'fast_lio' in n.lower() for n in names):
                raise ValueError('请先结束建图、定位及自动任务进程；终端启动的进程需在原终端退出')
            selected = 'map_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f')
            directory = map_directory(self.root, selected, exists=False)
            if directory.exists():
                raise ValueError('地图目录已存在')
            p.map_name = selected
            self.active_map = ''
            self.state.clear_navigation()
            self.cloud_projection.reset()
            self.mapping_origins.clear()
            self.mapping_scan_stamp = None
            self.preview_requested = ''
            self.state.put('active_map', {'name': ''})
            self.launch_fastlio('mapping', selected)
            p.mapping_source = source
            p.save_source = ''
            p.mapping_changed_ns = time.monotonic_ns()
            self.state.put('map_saved', {})
            self.state.put('process_error', {})
            self.state.put('mapping_rc_error', {})
        elif name == 'mapping_save':
            if not p.running('mapping'):
                raise ValueError('没有本服务启动的建图进程')
            if not p.saving:
                try:
                    check_save_destination(self.root / p.map_name)
                except (OSError, ValueError) as exc:
                    raise ValueError(f'建图仍在运行，请处理后重试保存：{exc}') from exc
            p.saving = True
            p.save_source = source
            p.stop('mapping')
            p.mapping_changed_ns = time.monotonic_ns()
            self.state.put('mapping_rc_error', {})
        elif name == 'localize':
            directory = map_directory(self.root, selected)
            if not all((directory/f).is_file() for f in ('globalmap.pcd', 'trajectory.pcd')):
                raise ValueError('地图缺少 globalmap.pcd 或 trajectory.pcd')
            names = self.node.get_node_names()
            if self.navigation_busy() or p.owned or any('fastlio' in n.lower() or 'fast_lio' in n.lower() for n in names):
                raise ValueError('请先结束正在运行的建图／定位／任务进程')
            self.state.clear_navigation()
            self.launch_fastlio('localization', selected)
            self.state.put('process_error', {})
            p.map_name = self.active_map = selected
            self.state.put('active_map', {'name': selected})
            try:
                self.preview(selected)
            except ValueError as exc:
                # A pending preview must not report a successfully launched
                # localizer as failed. Live localization publishes its own map.
                self.state.log('地图预览', str(exc), 'WARN')
        elif name in ('bow_preview', 'bow_start', 'bow_paired'):
            map_directory(self.root, selected)
            if any(key in self.pending for key in ('bow_cancel', 'safe_stop')):
                raise ValueError('停止请求仍在处理，请等待确认后重新开始')
            if p.stopping:
                raise ValueError('正在结束上一任务，请等待进程退出')
            if self.active_task():
                raise ValueError('已有自动任务正在准备或运行')
            names = self.node.get_node_names()
            if p.running('mapping') or 'fast_lio_sam' in names:
                raise ValueError('建图期间不能启动自动清洗')
            localization = self.state.get('localization', 3)
            current = localization.get('map_name') or (self.active_map if p.running('localization') else '')
            preview = name == 'bow_preview'
            if current != selected or (not preview and not self.state.get('pose', 2)):
                raise ValueError('所选地图尚未定位；请先使用此地图定位并等待实时位姿')
            self.stop_request = None
            self.state.put('stop_result', {})
            self.state.put('process_error', {})
            self.state.put('service_result', {})
            if name == 'bow_preview':
                return self.prepare_bow(selected, client)
            bow = self.state.get('bow', 3)
            if (bow.get('map') != selected or not bow.get('output_enabled')
                    or self.state.get('bow_plan').get('map_name') != selected):
                raise ValueError('请先预览当前地图的弓字形路径')
            self.service(name)
            self.state.put('preparation', dict(stage='submitted', message='已提交弓字形启动请求'))
            return '等待弓字形控制器确认'
        elif name == 'bow_cancel':
            preparing = self.automatic is not None or bool(self.pending.keys() & {'bow_start', 'bow_paired'})
            self.automatic = None
            # In-flight starts must not be submitted after a later stop.
            self.discard_starts()
            self.stop_request = None
            self.state.put('stop_result', {})
            if self.clients[name].service_is_ready():
                if name not in self.pending:
                    self.service(name)
                self.stop_request = name
                message = '已请求取消，正在等待控制器确认（最多 5 秒）。'
            elif preparing:
                p.stop('bow')
                message = '已撤销尚未完成的自动启动；定位保持运行，可重新开始。'
            elif p.running('bow') or 'bow_coverage' in self.node.get_node_names():
                message = '弓字形控制器未响应，无法确认停车；请查看设备回传。'
            else:
                message = '当前没有自动任务可取消；定位保持运行。'
            if 'safe_stop' not in self.pending and self.clients['safe_stop'].service_is_ready():
                self.service('safe_stop')
            self.state.put('preparation', {'stage': 'idle', 'message': message})
            self.state.log('操作', message)
            return message
        elif name == 'navigation_stop':
            self.automatic = None
            self.discard_starts()
            for key in ('bow_cancel', 'safe_stop'):
                if self.clients[key].service_is_ready() and key not in self.pending:
                    self.service(key)
            for kind in ('bow', 'localization'):
                p.stop(kind)
            self.active_map = ''
            self.state.clear_navigation()
            self.state.put('active_map', {'name': ''})
            self.state.put('preparation', {'stage': 'idle', 'message': '正在结束定位和弓字形覆盖'})
        else:
            raise ValueError('不支持的指令')
        self.state.log('遥控器 CH12' if source == 'CH12' else '操作', name + (' · '+selected if selected else ''))
        return '请求已接收；完成情况以任务状态和日志为准'

    def launch_fastlio(self, kind, name):
        if kind == 'localization':
            source = self.workspace/'src/fastlio_localization/launch/run_mid360_indoor.py'
            launch = [str(source)] if source.is_file() else ['fastlio_localization', 'run_mid360_indoor.py']
            self.processes.launch(kind, ['ros2', 'launch', *launch,
                'map_name:='+name, 'map_path:='+str(self.root), 'start_rviz:=false'])
            return
        if kind == 'mapping':
            from fast_lio_sam.bringup import mapping_command
            self.processes.launch(kind, mapping_command(self.root, name))
            return
        raise ValueError(f'Unknown FAST-LIO process: {kind}')

    def tick(self):
        try:
            grid = self.grid_preview.poll(self.state.navigation_generation)
            if grid:
                data, wire = grid
                self.state.put('grid', data, wire=wire)
                self.state.put('grid_status', dict(map_name=data.get('map_name', ''), message=''))
        except (ValueError, TypeError, OSError, OverflowError) as exc:
            message = '实时地图显示失败：'+str(exc)+'；定位状态请查看位姿与运行日志'
            self.state.log('地图显示', message, 'WARN')
            self.state.put('grid_status', dict(map_name=self.active_map, message=message))
        try:
            preview = self.cloud_projection.poll()
            if preview and self.processes.running('mapping'):
                data, wire, observed = preview
                self.state.put('cloud', data, wire=wire, observed=observed)
        except (ValueError, TypeError, IndexError, OverflowError) as exc:
            self.state.log('建图显示', '点云解析失败：'+str(exc), 'WARN')
        failure = self.device_service.tick()
        if failure:
            self.state.log('设备重置', failure, 'ERROR')
            self.state.put('reset_result', {'ok': False, 'message': failure})
        self.state.put('devices', self.device_service.snapshot())
        health = self.sensors.snapshot()
        self.state.put('sensors', health)
        if self.sensor_was_ready and not health['ready']:
            active = self.active_task()
            if active:
                try:
                    self.command('bow_cancel', {})
                except Exception as exc:
                    self.state.log('传感器保护', str(exc), 'ERROR')
                self.state.log('传感器保护', '雷达或 IMU 数据中断，已请求取消弓字形覆盖；数据恢复后需重新点击开始', 'WARN')
        self.sensor_was_ready = health['ready']
        had_localizer = 'localization' in self.processes.owned
        was_saving = self.processes.saving
        failures = self.processes.tick()
        if was_saving and not self.processes.saving and self.state.get('map_saved').get('name') == self.processes.map_name:
            self.maps()
        for failure in failures:
            self.state.put('process_error', failure)
            self.state.log('启动流程', failure['message'], 'ERROR')
            kind = failure['kind']
            if kind in ('localization', 'bow'):
                self.state.items.pop('bow_plan', None)
                self.automatic = None
                self.discard_starts()
                self.processes.stop(kind)
                if kind == 'localization':
                    self.processes.stop('bow')
                self.state.put('preparation', {'stage': 'failed', 'message': failure['message']})
                for key in ('bow_cancel', 'safe_stop'):
                    if key not in self.pending and self.clients[key].service_is_ready():
                        self.service(key)
        if had_localizer and 'localization' not in self.processes.owned:
            self.active_map = ''
            self.state.clear_navigation()
            self.state.put('active_map', {'name': ''})
            self.automatic = None
            self.discard_starts()
            self.processes.stop('bow')
            for key in ('bow_cancel', 'safe_stop'):
                if key not in self.pending and self.clients[key].service_is_ready():
                    self.service(key)
        if self.file_job is not None and self.file_job.done():
            name = self.preview_job_name
            try:
                if name == self.preview_requested:
                    data, wire = self.file_job.result()
                    self.state.put('preview', data, wire=wire)
                    self.state.put('preview_status', dict(map_name=name, loading=False, message=''))
            except Exception as exc:
                message = '地图预览加载失败：'+str(exc)+'；定位状态请查看位姿与运行日志'
                self.state.log('地图预览', message, 'WARN')
                self.state.put('preview_status', dict(map_name=name, loading=False, message=message))
            self.file_job = None
            if self.preview_requested and name != self.preview_requested:
                self.preview(self.preview_requested)
        for key, (future, started) in list(self.pending.items()):
            if future.done():
                try:
                    response = future.result()
                    if key in ('bow_start', 'bow_paired') and response.success:
                        self.state.put('start_ack', dict(task='bow'))
                    self.state.log('任务 / '+key, response.message, 'INFO' if response.success else 'ERROR')
                    self.state.put('service_result', dict(command=key, success=response.success, message=response.message))
                    if key == self.stop_request:
                        message = ('控制器已确认取消请求；实际停车以设备回传为准。'
                                   if response.success else '控制器未接受停止请求：'+response.message)
                        self.state.put('stop_result', dict(command=key, success=response.success, message=message))
                        self.stop_request = None
                except Exception as exc:
                    self.state.log('任务 / '+key, str(exc), 'ERROR')
                    self.state.put('service_result', dict(command=key, success=False, message=str(exc)))
                    if key == self.stop_request:
                        self.state.put('stop_result', dict(command=key, success=False, message='停止响应异常，无法确认停车：'+str(exc)))
                        self.stop_request = None
                del self.pending[key]
            elif time.monotonic()-started > 5:
                future.cancel()
                del self.pending[key]
                self.state.log('任务 / '+key, '服务响应超时，执行结果未知；请查看任务状态', 'ERROR')
                self.state.put('service_result', dict(command=key, success=False,
                    message='服务响应超时，执行结果未知；请查看任务状态'))
                if key == self.stop_request:
                    self.state.put('stop_result', dict(command=key, success=False,
                        message='停止请求 5 秒内未获确认，无法确认停车；请检查设备回传或使用全部停止。'))
                    self.stop_request = None
        if self.automatic:
            job = self.automatic
            try:
                if time.monotonic() > job['deadline']:
                    raise ValueError('任务准备超时，请检查日志后重新启动')
                owner = job.get('client')
                if owner and time.monotonic()-self.last_client.get(owner, 0) > 3:
                    raise ValueError('界面连接中断，已取消尚未提交的自动启动')
                if not self.processes.running('bow'):
                    raise ValueError('弓字形程序已退出，请检查地图与日志')
                if (self.state.get('bow', 3).get('map') == job['map_name']
                        and self.state.get('bow_plan').get('map_name') == job['map_name']
                        and self.clients['bow_start'].service_is_ready()):
                    self.automatic = None
                    self.state.put('preparation', dict(stage='ready', message='弓字形规划已就绪'))
            except Exception as exc:
                self.automatic = None
                self.processes.stop('bow')
                self.state.put('preparation', {'stage': 'failed', 'message': str(exc)})
                self.state.log('自动任务', str(exc), 'ERROR')
        self.state.put('services', {key: client.service_is_ready() for key, client in self.clients.items()})

    def _subscribe(self):
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
        from nav_msgs.msg import OccupancyGrid, Odometry, Path as RosPath
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from sensor_msgs.msg import PointCloud2, Imu
        from interfaces.msg import CustomMsg
        from std_msgs.msg import String, UInt64
        from rcl_interfaces.msg import Log
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.subscriptions = []
        last = {}
        def throttle(kind, interval):
            now = time.monotonic()
            if now-last.get(kind, 0) < interval:
                return False
            last[kind] = now
            return True
        def subscribe(typ, topic, callback, profile=qos, *, raw=False):
            self.subscriptions.append(self.node.create_subscription(typ, topic, callback, profile, raw=raw))
        def lidar(raw):
            if not throttle('sensor_lidar', .1):
                return
            # Sensor health only needs the source stamp and a valid, nonempty
            # point array. Materializing every CustomPoint stalls board telemetry.
            try:
                packet = decode_custom_msg(raw, require_frame=False)
            except ValueError:
                return
            self.sensors.observe('lidar', packet.stamp_ns/1e9, self.node.get_clock().now().nanoseconds/1e9)
        def imu(msg):
            if not throttle('sensor_imu', .1):
                return
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec/1e9
            valid = all(math.isfinite(v) for vector in (msg.angular_velocity, msg.linear_acceleration)
                        for v in (vector.x, vector.y, vector.z))
            self.sensors.observe('imu', stamp, self.node.get_clock().now().nanoseconds/1e9, valid)
        def status(msg, kind):
            try:
                data = json.loads(msg.data)
                if isinstance(data, dict) and throttle(kind, .15):
                    if kind == 'localization' and data.get('map_name'):
                        name = data['map_name']
                        previous = self.state.get('localization').get('map_name')
                        if previous and name != previous:
                            self.state.clear_navigation()
                            self.state.put('active_map', {'name': name})
                    self.state.put(kind, data)
            except (ValueError, TypeError):
                pass
        def pose(msg, kind):
            if kind == 'pose' and isinstance(msg, Odometry) and msg.child_frame_id != 'base_link':
                return  # Never draw the lidar origin as the boat centre.
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec/1e9
            age = self.node.get_clock().now().nanoseconds/1e9 - stamp
            if kind == 'mapping_pose' and 0 <= age < 2:
                position = msg.pose.pose.position
                xyz = (position.x, position.y, position.z)
                if all(math.isfinite(v) for v in xyz):
                    self.mapping_origins.append((stamp, msg.header.frame_id, xyz))
            if not 0 <= age < 2 or not throttle(kind, .08):
                return
            point, q = msg.pose.pose.position, msg.pose.pose.orientation
            yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            values = [point.x, point.y, yaw]
            if all(math.isfinite(v) for v in values):
                self.state.put(kind, dict(pose=values, frame=msg.header.frame_id))
        def grid(msg):
            if not throttle('grid', 1):
                return
            p, q = msg.info.origin.position, msg.info.origin.orientation
            self.grid_preview.submit(dict(width=msg.info.width, height=msg.info.height,
                resolution=msg.info.resolution, origin=[p.x, p.y, math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))],
                cells=msg.data, frame=msg.header.frame_id, name='实时定位地图',
                map_name=self.active_map or self.state.get('localization').get('map_name', '')),
                self.state.navigation_generation)
        def path(msg, kind):
            points = [[p.pose.position.x, p.pose.position.y] for p in msg.poses]
            if msg.header.frame_id == 'map' and all(math.isfinite(v) for xy in points for v in xy):
                data = dict(frame_id='map', map_name=self.active_map, points=points)
                if data != self.state.get(kind):
                    self.state.put(kind, data)
        def cloud(msg, source='global'):
            if not self.processes.running('mapping'):
                return
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec/1e9
            age = self.node.get_clock().now().nanoseconds/1e9-stamp
            if not -.2 <= age < 2:
                return
            identity = (msg.header.frame_id, stamp)
            if source == 'scan' and self.mapping_scan_stamp and identity[0] == self.mapping_scan_stamp[0] and stamp <= self.mapping_scan_stamp[1]:
                return
            if not throttle('cloud_'+source, self.cloud_projection.interval if source == 'scan' else 1):
                return
            if source == 'scan':
                self.mapping_scan_stamp = identity
            matches = [p for p in self.mapping_origins if p[1] == msg.header.frame_id and abs(p[0]-stamp) <= .20]
            origin = min(matches, key=lambda p: abs(p[0]-stamp))[2] if matches else None
            self.cloud_projection.submit(EdgeScan(msg, origin, *self.edge_settings), source, time.monotonic()-age)
        subscribe(OccupancyGrid, '/grid_map', grid)
        subscribe(OccupancyGrid, '/map', grid, retained)
        subscribe(Odometry, '/lidar_localization', lambda m: pose(m, 'pose'))
        subscribe(PoseWithCovarianceStamped, '/pool_cleaning/map_pose', lambda m: pose(m, 'pose'))
        subscribe(Odometry, '/odom_fix', lambda m: pose(m, 'mapping_pose'))
        subscribe(UInt64, '/pool_cleaning/hardware/ch12_mapping_edge', self.ch12_edge, QoSProfile(depth=1))
        subscribe(RosPath, '/bow_coverage/path', lambda m: path(m, 'bow_plan'), retained)
        subscribe(String, '/bow_coverage/status', lambda m: status(m, 'bow'))
        subscribe(String, '/pool_cleaning/localization_status', lambda m: status(m, 'localization'), retained)
        subscribe(PointCloud2, '/map_global', cloud)
        subscribe(PointCloud2, '/cloud_registered', lambda m: cloud(m, 'scan'))
        subscribe(CustomMsg, '/livox/lidar', lidar, raw=True)
        subscribe(Imu, '/livox/imu', imu)
        subscribe(Log, '/rosout', lambda m: self.state.log(m.name, m.msg,
                  'ERROR' if m.level >= 40 else 'WARN' if m.level >= 30 else 'INFO'))

    def close(self):
        self.automatic = None
        self.processes.close()
        self.cloud_projection.close()
        self.grid_preview.close()
        self.executor.shutdown(wait=True)
        # Give UI-owned nodes a bounded opportunity to finish SIGINT cleanup.
        deadline = time.monotonic()+15
        for child in tuple(self.processes.owned.values()):
            try:
                child.wait(timeout=max(.01, deadline-time.monotonic()))
            except subprocess.TimeoutExpired:
                print(f'进程 {child.pid} 仍在结束／保存；未强制终止，请检查终端。', flush=True)


def serve(workspace, map_root, bind, port, under_port):
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from std_msgs.msg import String

    rclpy.init()
    node = rclpy.create_node('h7_ui_gateway')
    gateway = Gateway(workspace, map_root, node)
    output = node.create_publisher(String, '/operator/manual_input', 10)
    board = {}

    def update(msg):
        board.update(json.loads(msg.data))

    def submit(device, packet):
        output.publish(String(data=json.dumps(dict(packet, device=device), allow_nan=False)))

    node.create_subscription(String, '/operator/board_state', update, 1)
    endpoints = {'surface': Endpoint(bind, port, 'surface', lambda pkt: submit('surface', pkt), Navigation(gateway))}
    if under_port is not None:
        endpoints['underwater'] = Endpoint(bind, under_port, 'underwater', lambda pkt: submit('underwater', pkt))
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        for endpoint in endpoints.values():
            endpoint.hub.start()
        last_tick = 0.
        while rclpy.ok():
            executor.spin_once(timeout_sec=.01)
            now = time.monotonic()
            if now-last_tick > .2:
                gateway.tick()
                last_tick = now
            age = now-board.get('at', 0.)
            for device, endpoint in endpoints.items():
                state = dict(board.get('devices', {}).get(device, {}))
                if 0 <= age < .25:
                    for key in ('ctrl_age_sec', 'ack_age_sec', 'report_age_sec'):
                        if state.get(key) is not None:
                            state[key] += age
                else:
                    state.update(available=False, connected=False, control_fresh=False, reason='控制桥状态过期')
                endpoint.poll(state)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        for endpoint in endpoints.values():
            endpoint.hub.close()
        gateway.close()
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

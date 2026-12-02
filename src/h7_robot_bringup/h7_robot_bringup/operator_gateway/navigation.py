"""Expose the H7 FAST-LIO map lifecycle and bow coverage over v1 operations."""
import math
import time


class Navigation:
    def __init__(self, gateway):
        self.gateway = gateway
        self.track = []
        self.track_size = self.track_revision = 0
        self.track_session = self.track_run = None
        self.track_kind = ''
        self.last_pose_at = self.next_track_at = 0.
        self.sent_log = {}
        self.sent_track = {}
        self.sent_map = {}
        self.previews = {}
        self.catalog_seq = {}

    def disconnect(self, client):
        self.sent_log.pop(client, None)
        self.sent_track.pop(client, None)
        self.sent_map.pop(client, None)
        self.previews.pop(client, None)
        self.catalog_seq.pop(client, None)
        self.gateway.last_client.pop(client, None)

    def catalog(self):
        return [dict(entry, valid=entry['ready'], path=str(self.gateway.root/entry['name']))
                for entry in self.gateway.state.get('maps')]

    def request(self, endpoint, client, packet):
        g = self.gateway
        op, action = packet['op'], packet.get('action')
        request_id = packet.get('request_id')
        if not isinstance(request_id, str) or not 0 < len(request_id) <= 128:
            raise ValueError('缺少有效的请求编号')
        reply = dict(op=op, request_id=request_id, success=True)
        if op == 'device_reset':
            reply['message'] = g.command('device_reset', dict(confirmed=packet.get('confirm')), client)
        elif op == 'mapping':
            name = packet.get('name', '')
            if action == 'delete' and packet.get('confirm') is not True:
                raise ValueError('删除地图需要确认')
            commands = dict(start='mapping_start', save_end='mapping_save', load='localize',
                            unload='navigation_stop', delete='map_delete', list='maps', preview='preview')
            if action not in commands:
                raise ValueError('FAST-LIO 不支持此地图操作')
            if action in ('delete', 'load', 'preview') and not isinstance(name, str):
                raise ValueError('地图名称必须是文本')
            if action == 'preview' and self.previews:
                raise ValueError('正在读取地图预览，请稍后重试')
            reply['message'] = g.command(commands[action], dict(map_name=name), client)
            if action == 'list':
                reply['maps'] = self.catalog()
            elif action == 'delete':
                reply['deleted'] = True
            elif action == 'preview':
                self.previews[client] = (request_id, name, time.monotonic())
                return
        else:
            commands = dict(preview='bow_preview', start='bow_start', start_paired='bow_paired', cancel='bow_cancel')
            if packet.get('task_type') != 'h7_bow':
                raise ValueError('不支持的 H7 任务')
            if action not in commands:
                raise ValueError('不支持的 H7 任务')
            if 'map_name' in packet and packet['map_name'] != g.active_map:
                raise ValueError('地图已切换，请等待新地图后重试')
            reply['message'] = g.command(commands[action], dict(map_name=g.active_map), client)
        endpoint.send(client, 'reply', **reply)

    def update_track(self, runtime_id, task, pose, observed):
        run = task.get('start_request_id')
        if runtime_id != self.track_session or (run and run != self.track_run):
            self.track_session, self.track_run = runtime_id, run
            self.track = []
            self.track_size = 0
            self.last_pose_at = 0.
            self.track_revision += 1
        if not pose or not run or not task.get('lease_held') or observed <= self.last_pose_at:
            return
        point = pose[:2]
        gap = observed - self.last_pose_at
        self.last_pose_at = observed
        if not self.track or gap > .6 or math.dist(point, self.track[-1][-1]) > .35:
            self.track.append([])
        elif math.dist(point, self.track[-1][-1]) < .03:
            return
        self.track[-1].append(point)
        self.track_size += 1
        if self.track_size > 2000:
            self.track[0].pop(0)
            if not self.track[0]:
                self.track.pop(0)
            self.track_size -= 1
        self.track_revision += 1

    def telemetry(self, endpoint, now):
        g, state = self.gateway, self.gateway.state
        p = g.processes
        mapping = p.running('mapping')
        mode = 'mapping' if mapping else 'localization' if g.active_map else 'idle'
        runtime_id = f'{state.session}/{state.navigation_generation}/{mode}/{p.map_name}'
        runtime = dict(session_id=runtime_id, mode=mode, phase='SAVING' if p.saving else mode.upper(),
                       scan_fresh=g.sensors.snapshot()['ready'], current_map=g.active_map,
                       maps_directory=str(g.root), busy=bool(p.saving or p.stopping), message='')
        saved = state.get('map_saved')
        if saved:
            runtime['last_saved'] = dict(name=saved['name'], paths=[str(g.root/saved['name'])])
        item = state.items.get('cloud' if mapping else 'grid') if mode != 'idle' else None
        if not item and mode == 'localization':
            preview = state.items.get('preview')
            if preview and preview['data'].get('map_name') == g.active_map:
                item = preview
        pose_data = state.get('mapping_pose' if mapping else 'pose', 2)
        coords = pose_data.get('pose') if item and item['wire'].get('frame_id') == pose_data.get('frame') else None
        runtime.update(map_available=bool(item), pose_fresh=bool(coords))
        bow = state.get('bow', 3)
        active = g.active_task()
        if runtime_id != self.track_session:
            self.track_kind = ''
        if bow.get('lease_held') and bow.get('map') == g.active_map:
            self.track_kind = 'bow'
        record = dict(start_request_id=bow.get('run_id'), lease_held=bow.get('lease_held')
                      and bow.get('map') == g.active_map)
        self.update_track(runtime_id, record, coords, state.items.get('pose', {}).get('at', 0.))
        entry = state.items.get('bow_plan')
        plans = {}
        if entry and g.active_map and entry['data'].get('map_name') == bow.get('map') == g.active_map:
            plans['bow'] = entry['data']
        track_version = (runtime_id, self.track_revision, self.track_kind, entry['seq'] if plans else 0)
        send_tracks = now >= self.next_track_at
        if send_tracks:
            self.next_track_at = now + .5
        for client in endpoint.clients:
            if state.logs and self.sent_log.get(client) != state.logs[-1]['id']:
                cursor = self.sent_log.get(client, 0)
                events = [dict(id=log['id'], time_unix=log['stamp'], reason=log['message'],
                               source=log['source'], details=dict(level=log['level'], source=log['source']))
                          for log in state.logs if log['id'] > cursor]
                endpoint.send(client, 'diagnostics', diagnostics=dict(session=state.session, events=events))
                self.sent_log[client] = state.logs[-1]['id']
            if send_tracks and self.sent_track.get(client) != track_version:
                endpoint.send(client, 'tracks', session_id=endpoint.session, runtime_session_id=runtime_id, map_name=g.active_map,
                              survey=[list(segment) for segment in self.track], h7_track_kind=self.track_kind,
                              h7_track_run=self.track_run,
                              h7_plans=plans)
                self.sent_track[client] = track_version
            if g.automatic and g.automatic.get('client') == client:
                g.last_client[client] = now
            revision = item['seq'] if item else 0
            if self.sent_map.get(client) != (runtime_id, revision):
                endpoint.send(client, 'map', runtime_session_id=runtime_id,
                              map=dict(item['wire'], revision=revision) if item else None)
                self.sent_map[client] = (runtime_id, revision)
            maps = state.items.get('maps', {})
            if self.catalog_seq.get(client) != maps.get('seq'):
                endpoint.send(client, 'reply', op='mapping', success=True, maps=self.catalog())
                self.catalog_seq[client] = maps.get('seq')
            if client in self.previews:
                request_id, name, started = self.previews[client]
                status = state.get('preview_status')
                result = state.items.get('preview', {})
                if status.get('map_name') == name and not status.get('loading'):
                    ok = not status.get('message') and result.get('data', {}).get('map_name') == name
                    endpoint.send(client, 'reply', op='mapping', request_id=request_id, name=name,
                                  success=bool(ok), preview=result['wire'] if ok else None,
                                  message=status.get('message') or '')
                    del self.previews[client]
                elif now-started > 10:
                    endpoint.send(client, 'reply', op='mapping', request_id=request_id, success=False,
                                  message='预览已被替换或超时，请重试')
                    del self.previews[client]
        return dict(runtime=runtime, devices=state.get('devices'), pose=dict(zip(('x', 'y', 'yaw'), coords)) if coords else None,
                    task_busy=bool(active), h7_active=active, h7_bow=bow,
                    h7_track_count=self.track_size, h7_service_result=state.get('service_result'),
                    h7_stop_result=state.get('stop_result'), preparation=state.get('preparation'), h7_error=state.get('process_error'),
                    h7_localized=bool(g.active_map and state.get('pose', 2)))

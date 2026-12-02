"""One v1 operator endpoint. ROS state and socket lifetimes advance on the caller's thread."""
import json
import time
import uuid

from .manual import TTL
from .websocket_hub import WebSocketHub

SURFACE = 'f1-operator-v1'
UNDER = 'under-operator-v1'
UNDER_DEVICE = 'h7_under_original_v6'


class Endpoint:
    def __init__(self, bind, port, device, submit, navigation=None, firmware=0x42):
        self.hub = WebSocketHub(bind, port, None)
        self.under = device == 'underwater'
        self.submit = submit
        self.navigation = navigation
        self.session = uuid.uuid4().hex
        self.clients = {}
        self.sequence = self.generation = 0
        self.identity = None
        self.next_state = 0.
        self.last_board_update = None
        self.firmware = firmware
        self.envelope = dict(protocol=UNDER, device='h7_under_rs485') if self.under else dict(protocol=SURFACE)
        self.capabilities = ['h7_rs485', 'under_manual_v1' if self.under else 'continuous_drive_percent_v1']
        if navigation:
            self.capabilities.extend(['h7_navigation', 'h7_task_plans_v1', 'diagnostic_history',
                                      'mapping', 'map_catalog', 'map_delete', 'map_unload'])

    def send(self, client, kind, **fields):
        self.hub.send(client, dict(type=kind, **self.envelope, **fields))

    def manual(self, client, packet, received):
        # Session and client are supplied by the endpoint, never by the remote.
        self.submit(dict(packet, session=self.identity, received=received, client=client))

    def poll(self, state):
        now = time.monotonic()
        identity = state.get('connection_id')
        if identity != self.identity:
            self.identity = identity
            self.generation += 1
        output = dict(min=0, max=100, step=1, firmware_protocol_version=self.firmware,
                      available=state.get('available') is True, reason=state.get('reason'))
        events = self.hub.poll()
        live = self.hub.live_clients()
        # A full receive queue can discard a lifecycle notification. Reconcile with
        # the actual sockets so disconnected owners and map preparations expire.
        for client in self.clients.keys() - live:
            self.manual(client, dict(op='manual_stop'), now)
            self.clients.pop(client)
            if self.navigation:
                self.navigation.disconnect(client)
        for event in events:
            kind, client = event[:2]
            if kind != 'packet' or client not in live:
                continue
            packet = {}
            try:
                packet = json.loads(event[2])
                if not isinstance(packet, dict):
                    raise ValueError('消息必须是 JSON 对象')
                handshake_probe = packet.get('op') == 'hello' and packet.get('device') == UNDER_DEVICE
                if self.under and (packet.get('protocol') != UNDER or
                        (not handshake_probe and packet.get('device') != self.envelope['device'])):
                    raise ValueError('水下协议或目标设备不匹配')
                op = packet.get('op')
                if op == 'hello':
                    if packet.get('version') != 1 or client in self.clients:
                        raise ValueError('握手版本或状态无效')
                    self.clients[client] = -1
                    self.send(client, 'hello', session_id=self.session, client_id=client,
                              capabilities=self.capabilities, drive_output=output)
                elif client not in self.clients:
                    raise ValueError('需要先完成 v1 握手')
                elif op == 'manual_input':
                    seq = packet.get('seq')
                    if type(seq) is not int or seq <= self.clients[client]:
                        continue
                    self.clients[client] = seq
                    if (now-event[3] >= TTL or not output['available'] or
                            (not self.under and packet.get('connection_id') != self.identity) or
                            (self.under and packet.get('control_generation') != self.generation)):
                        continue
                    self.manual(client, packet, event[3])
                elif op == 'manual_stop':
                    self.manual(client, dict(op=op), now)
                elif self.navigation and op in ('mapping', 'task', 'device_reset'):
                    if state.get('owner') not in (None, client):
                        raise ValueError('其他操作端正在控制')
                    self.navigation.request(self, client, packet)
                else:
                    raise ValueError('此设备不支持该操作')
            except (ValueError, TypeError, KeyError, OSError, RecursionError) as error:
                fields = packet if isinstance(packet, dict) else {}
                self.send(client, 'reply', op=fields.get('op'), request_id=fields.get('request_id'),
                          success=False, message=str(error))
        # Forward a new ACK or availability transition without waiting for the
        # periodic telemetry tick. A repeated ACK still ages on its source clock.
        board_update = (identity, state.get('ack_sequence'), output['available'])
        if ((now < self.next_state and board_update == self.last_board_update)
                or (not self.clients and not self.navigation)):
            return
        self.last_board_update = board_update
        self.next_state = now + .05
        self.sequence += 1
        state = dict(state, control_generation=self.generation)
        extra = self.navigation.telemetry(self, now) if self.navigation else {}
        for client in self.clients:
            if self.under:
                self.send(client, 'telemetry', session_id=self.session, sequence=self.sequence, state=state)
            else:
                self.send(client, 'telemetry', stream=dict(session=self.session, sequence=self.sequence,
                          generated_monotonic=now), state=state, drive_output=output,
                          control_fresh=state.get('control_fresh', False), active_client=state.get('owner'), **extra)

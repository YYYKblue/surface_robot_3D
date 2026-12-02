"""Fixed, path-independent follow command contract. Units: ms, percent, degrees."""
from dataclasses import dataclass

VERSION = 1
COMMAND_TOPIC = '/under/follow/command'
STATUS_TOPIC = '/under/follow/status'
HEARTBEAT_TIMEOUT = 1.0
TURNS = {'NONE': 0, 'LEFT_90': 90, 'RIGHT_90': -90}


def integer(value, low, high, name):
    if type(value) is not int or not low <= value <= high:
        raise ValueError(f'{name} must be an integer in {low}..{high}')
    return value


@dataclass(frozen=True)
class Command:
    session: str
    command_id: int
    forward_ms: int
    forward_speed_percent: int
    turn: str
    turn_speed_percent: int
    target_yaw_deg: float | None = None


def parse(data):
    if not isinstance(data, dict) or type(data.get('version')) is not int or data['version'] != VERSION:
        raise ValueError('follow protocol version must be 1')
    op = data.get('op')
    common = {'version', 'op', 'session', 'command_id'}
    extra = {'execute': {'forward_ms', 'forward_speed_percent', 'turn', 'turn_speed_percent'},
             'heartbeat': {'sequence'}, 'stop': set()}
    if op == 'execute' and data.get('turn') == 'HEADING':
        extra['execute'].add('target_yaw_deg')
        target = data.get('target_yaw_deg')
        if type(target) not in (int, float) or not -180 <= target <= 180:
            raise ValueError('target_yaw_deg must be within -180..180')
    if op == 'heartbeat' and 'forward_ms' in data:
        extra['heartbeat'].add('forward_ms')
        integer(data['forward_ms'], 1, 3600000, 'forward_ms')
    if not isinstance(op, str) or op not in extra or set(data) != common | extra[op]:
        raise ValueError('unknown operation, missing or extra fields')
    if not isinstance(data['session'], str) or not 1 <= len(data['session']) <= 128:
        raise ValueError('invalid session')
    integer(data['command_id'], 1, 0xffffffff, 'command_id')
    if op == 'execute':
        integer(data['forward_ms'], 0, 3600000, 'forward_ms')
        integer(data['forward_speed_percent'], 1, 100, 'forward_speed_percent')
        integer(data['turn_speed_percent'], 1, 100, 'turn_speed_percent')
        if not isinstance(data['turn'], str) or data['turn'] not in (*TURNS, 'HEADING'):
            raise ValueError('invalid turn')
        if data['forward_ms'] == 0 and data['turn'] == 'NONE':
            raise ValueError('empty action; use stop')
        return op, Command(**{k: data[k] for k in common | extra[op] if k not in ('version', 'op')})
    if op == 'heartbeat':
        integer(data['sequence'], 1, 0xffffffff, 'sequence')
    return op, data

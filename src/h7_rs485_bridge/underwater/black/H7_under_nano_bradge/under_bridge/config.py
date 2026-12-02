"""Strict configuration; never guess a device from USB enumeration order."""
import json
from pathlib import Path
from h7_bus_bridge.validation import integer, number
from .under import MOTOR_PROFILE

DEFAULT_PATH = Path(__file__).resolve().parents[1] / 'config.json'

def default_path():
    if DEFAULT_PATH.is_file():
        return DEFAULT_PATH
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('h7_robot_bringup')) / 'config.json'


def load(path):
    config = json.loads(Path(path).read_text(encoding='utf-8-sig'))
    if not isinstance(config, dict) or set(config) != {'network', 'h7', 'client_timeout_sec'}:
        raise ValueError('expected network, h7 and client_timeout_sec')
    net, device = config['network'], config['h7']
    if not isinstance(net, dict):
        raise ValueError('network requires enabled, bind and WebSocket port')
    # Migrate installed configurations in memory, keeping the serial path and bind address.
    if set(net) == {'enabled', 'bind', 'status_port', 'control_port'}:
        net = config['network'] = dict(enabled=net['enabled'], bind=net['bind'], port=8766)
    if (set(net) != {'enabled', 'bind', 'port'} or type(net['enabled']) is not bool
            or not isinstance(net['bind'], str) or not net['bind']):
        raise ValueError('invalid WebSocket configuration')
    integer(net['port'], 1, 65535)
    if isinstance(device, dict) and 'ramp_ms' in device:
        raise ValueError('remove h7.ramp_ms: underwater firmware owns the ramp')
    # This package targets the original-motor firmware. Upgrade the old config
    # schema in memory so rsync can preserve the Nano's port/enabled settings.
    # Never overwrite an explicit profile or guess a serial device.
    if isinstance(device, dict) and set(device) == {'enabled', 'port', 'baud'}:
        device['motor_profile'] = MOTOR_PROFILE
    if not isinstance(device, dict) or set(device) != {'enabled', 'port', 'baud', 'motor_profile'}:
        raise ValueError('h7 requires enabled, port, baud and motor_profile=original_bldc')
    if device['motor_profile'] != MOTOR_PROFILE:
        raise ValueError('h7.motor_profile must be original_bldc for the original-motor firmware')
    if type(device['enabled']) is not bool or type(device['baud']) is not int or device['baud'] != 115200:
        raise ValueError('h7 requires boolean enabled and 115200 baud')
    port = device['port']
    if not isinstance(port, str) or (port and not port.startswith('/dev/')):
        raise ValueError('configure the shared bus Linux /dev/serial/by-path device')
    if device['enabled'] and not port:
        raise ValueError('h7.port is required when enabled; select the shared bus adapter when running this gateway alone')
    number(config['client_timeout_sec'], .5, 5)
    return config

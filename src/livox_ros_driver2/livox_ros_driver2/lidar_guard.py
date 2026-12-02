"""Wait for configured local addresses and supervise one Livox child process.

Runs as the ROS launch node's prefix, so all parameters and remappings remain
owned by the original Node action. No ROS, network changes or motion commands.
"""
import argparse
import ipaddress
import json
from pathlib import Path
import signal
import socket
import subprocess
import threading
import time


def host_addresses(path):
    config = json.loads(Path(path).read_text())
    addresses = set()
    for section in config.values():
        if not isinstance(section, dict) or 'host_net_info' not in section:
            continue
        hosts = section['host_net_info']
        for host in hosts if isinstance(hosts, list) else [hosts]:
            for key in ('host_ip', 'cmd_data_ip', 'push_msg_ip', 'point_data_ip', 'imu_data_ip', 'log_data_ip'):
                value = host.get(key)
                if not value:
                    continue
                address = ipaddress.IPv4Address(value)
                if not address.is_unspecified and not address.is_multicast:
                    addresses.add(str(address))
    if not addresses:
        raise ValueError('Livox config has no explicit local host IPv4 address')
    return sorted(addresses)


def missing_addresses(addresses):
    missing = []
    for address in addresses:
        try:
            # Port zero checks local address availability without taking any
            # SDK port, sending traffic or depending on Internet access.
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
                probe.bind((address, 0))
        except OSError:
            missing.append(address)
    return missing


def supervise(config, command, stop, retry=5., poll=.5):
    child = None
    next_notice = 0.
    try:
        while not stop.is_set():
            try:
                missing = missing_addresses(host_addresses(config))
                reason = 'waiting for local lidar address: '+', '.join(missing) if missing else ''
            except (OSError, ValueError, TypeError, AttributeError) as exc:
                reason = 'invalid/unavailable lidar config: '+str(exc)
            if reason:
                if time.monotonic() >= next_notice:
                    print('[lidar_guard] '+reason+'; UI and bridges remain available', flush=True)
                    next_notice = time.monotonic()+10
                stop.wait(poll)
                continue
            if stop.is_set():
                break
            print('[lidar_guard] local addresses ready; starting Livox driver', flush=True)
            try:
                child = subprocess.Popen(command, start_new_session=True)
                while child.poll() is None and not stop.wait(.1):
                    pass
                if stop.is_set():
                    break
                print(f'[lidar_guard] driver exited ({child.returncode}); retry in {retry:g}s', flush=True)
                child = None
            except OSError as exc:
                print(f'[lidar_guard] driver start failed: {exc}; retry in {retry:g}s', flush=True)
            stop.wait(retry)
    finally:
        if child is not None and child.poll() is None:
            # Own process group only. Bound shutdown even with old SDK cleanup
            # bugs; never leave a driver that can compete with the next launch.
            import os
            for sig, timeout in ((signal.SIGINT, 4), (signal.SIGTERM, 2), (signal.SIGKILL, 2)):
                try:
                    os.killpg(child.pid, sig)
                except ProcessLookupError:
                    break
                try:
                    child.wait(timeout=timeout)
                    break
                except subprocess.TimeoutExpired:
                    continue


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', required=True)
    parser.add_argument('command', nargs=argparse.REMAINDER)
    args = parser.parse_args()
    command = args.command[1:] if args.command[:1] == ['--'] else args.command
    if not command:
        parser.error('missing driver command')
    stop = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())
    supervise(args.config, command, stop)


if __name__ == '__main__':
    main()

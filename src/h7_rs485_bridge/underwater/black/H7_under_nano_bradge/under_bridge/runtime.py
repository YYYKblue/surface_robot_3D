"""Underwater endpoints; shared owner in dual mode, bus owner when run alone."""
import argparse
import json
import logging
import signal
import time
from .config import load, default_path
from .under import Under
from .router import Router
from .transport import SerialLink


def decode_control(wire):
    if len(wire) > 4096:
        raise ValueError('command too large')
    def invalid(value):
        raise ValueError('non-finite JSON number: ' + value)
    return json.loads(wire.decode('utf-8'), parse_constant=invalid)


class Gateway:
    def __init__(self, config, shared=False, model=None):
        self.config = config
        self.under = Under() if model is None else model
        self.router = Router(self.under, config['client_timeout_sec'])
        self.link = None
        self.closed = False
        try:
            if shared:
                self.under.error = "waiting for shared surface bus"
            elif config['h7']['enabled']:
                import serial
                self.link = SerialLink(config['h7'], self.under, serial.Serial)
                self.link.before_reply = self.router.tick
            else:
                self.under.error = 'underwater serial disabled; configure h7.port and h7.enabled'
        except BaseException:
            self.close()
            raise

    def snapshot(self, now):
        state = self.under.snapshot(now)
        return dict(type='status',
                    capabilities={self.under.bus_capability: True, 'heartbeat': True, 'under_control_v6': True,
                                  'under_lift_follows_drive': True,
                                  'under_original_motor': state['motor_profile'] == 'original_bldc'},
                    h7_control=state, h7_configured=self.config['h7']['enabled'],
                    serial_open=self.under.opened, serial_connected=state['feedback_fresh'],
                    manual_controls_locked=not state['ready'], control_error=self.under.error,
                    control_owner=self.router.owner or '',
                    control_link_ready=(self.router.last_client is not None and
                                        now-self.router.last_client <= self.router.lease),
                    command_error=self.router.error,
                    bad_serial_lines=self.under.bad_lines)

    def step(self, now):
        self.router.tick(now)
        if self.link:
            self.link.step(now)

    def close(self):
        if self.closed:
            return
        self.closed = True
        now = time.monotonic()
        self.router.stop(now, 'gateway shutdown')
        deadline = now + .8
        # Do not reopen a disconnected device during shutdown. While RC owns
        # the motors, Nano can only poll; it cannot stop handheld motion.
        while (self.link and self.link.port and self.under.source != 'RC'
               and not self.under.stop_confirmed and time.monotonic() < deadline):
            self.link.step(time.monotonic())
            time.sleep(.005)
        if self.link:
            self.link.close('gateway shutdown')


def serve(config):
    stopping = False
    def stop_signal(*_):
        nonlocal stopping
        stopping = True
    signal.signal(signal.SIGINT, stop_signal)
    signal.signal(signal.SIGTERM, stop_signal)
    gateway = Gateway(config)
    from h7_robot_bringup.operator_gateway.endpoint import Endpoint
    from h7_robot_bringup.operator_gateway.manual import ManualDrive
    drive = ManualDrive(gateway.under, underwater=True)
    net = config['network']
    endpoint = Endpoint(net['bind'], net['port'], 'underwater',
                        lambda data: drive.input(data, time.monotonic(), ''), firmware=gateway.under.protocol_version)
    try:
        if net['enabled']:
            endpoint.hub.start()
        while not stopping:
            started = time.monotonic()
            drive.tick(started, '')
            gateway.step(started)
            if net['enabled']:
                endpoint.poll(drive.state(started, ''))
            time.sleep(max(0, .005 - (time.monotonic() - started)))
    finally:
        endpoint.hub.close()
        gateway.close()


def main():
    parser = argparse.ArgumentParser(description='H7 underwater 0x41 shared RS485 gateway')
    parser.add_argument('--config', default=str(default_path()))
    parser.add_argument('--check', action='store_true', help='validate config without opening devices')
    args = parser.parse_args()
    config = load(args.config)
    if args.check:
        print('Underwater configuration valid; serial ' +
              ('enabled' if config['h7']['enabled'] else 'disabled') + '; no devices opened.')
        return
    logging.basicConfig(level=logging.INFO, format='%(asctime)s %(levelname)s %(message)s')
    serve(config)

"""Route shared address 2 to one underwater bridge without changing the ROS endpoints."""
from h7_black_bridge.bridge import BlackUnderwater
from h7_blue_bridge.bridge import BlueUnderwater


BRIDGES = {bridge.model_id: bridge for bridge in (BlackUnderwater, BlueUnderwater)}
MODEL_NAMES = {'auto': None, 'black': BlackUnderwater.model_id, 'blue': BlueUnderwater.model_id}


class Underwater:
    def __init__(self, model='auto'):
        expected = MODEL_NAMES[model]
        self.bridges = {key: bridge() for key, bridge in BRIDGES.items() if expected in (None, key)}
        self.active = self.bridges[expected or BlackUnderwater.model_id]

    def receive_status(self, event, now, age=0.):
        model = event['model_id']
        if model not in self.bridges:
            self.active.unavailable('unexpected underwater model')
            return
        if model != self.active.model_id:
            if not self.active.opened:
                return
            self.active.disconnect('underwater model changed')
            self.active = self.bridges[model]
            self.active.open(now)
        self.active.receive_status(event, now, age)

    def receive_sensors(self, frame, now, backlog_ms):
        if self.active.feedback:
            self.active.receive_sensors(frame, now, backlog_ms)

    def sent_command(self, command, now):
        # Keep the accepted-command ledger in the currently selected V4 session.
        self.active.sent_command(command, now)

    def __getattr__(self, name):
        return getattr(self.active, name)

    def __setattr__(self, name, value):
        # The gateway sets the startup error; follow writes these three motion fields.
        if name in ('error', 'direction', 'speed', 'thrust_requested', 'manual_active'):
            setattr(self.active, name, value)
        else:
            super().__setattr__(name, value)

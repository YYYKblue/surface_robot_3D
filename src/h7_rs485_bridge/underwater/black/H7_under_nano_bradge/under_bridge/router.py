"""Single underwater owner; UI and ROS handover invalidate queued commands."""

class Router:
    def __init__(self, under, lease=2.0):
        self.under, self.lease = under, lease
        self.last_client = None
        self.owner = None
        self.error = ''

    def stop(self, now, reason):
        self.under.stop(now, reason)
        self.owner = self.last_client = None

    @staticmethod
    def is_stop(data):
        return (isinstance(data, dict) and (data.get('safe_stop') is True or
                (data.get('target', 'h7') == 'h7' and data.get('command') == 'stop')))

    def handle(self, data, now, source='operator'):
        if not isinstance(data, dict):
            raise ValueError('command must be an object')
        if data.get('command_source', source) != source:
            raise ValueError('command_source does not match transport')
        if data.get('target', 'h7') != 'h7':
            raise ValueError('underwater bridge accepts only target h7')
        if self.is_stop(data):
            self.stop(now, source + ' stop')
        elif data.get('heartbeat') is True:
            # UI heartbeats do not extend a ROS control lease.
            if self.owner not in (None, source):
                return
        else:
            # Validate before switching ownership; malformed packets never stop
            # or steal another owner's valid motion.
            self.under.command(data, now)
            if self.owner not in (None, source):
                self.stop(now, source + ' takeover; new neutral handshake required')
                return
            self.owner = source
        self.last_client, self.error = now, ''

    def handle_batch(self, batch, now, source='operator'):
        if any(self.is_stop(data) and data.get('command_source', source) == source
               and data.get('target', 'h7') == 'h7' for data in batch):
            self.handle({'target': 'h7', 'command': 'stop'}, now, source)
            return
        for data in batch:
            try:
                self.handle(data, now, source)
            except (ValueError, TypeError) as error:
                self.error = str(error)

    def tick(self, now):
        if self.last_client is not None and now - self.last_client > self.lease:
            self.stop(now, 'control heartbeat timeout')

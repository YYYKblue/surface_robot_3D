"""Existing underwater intent and UI token state; bus authority is shared."""
from collections import deque
import secrets


class Session:
    neutral_hold = 0.3

    def __init__(self):
        self.opened = self.ready = False
        self.opened_at = 0.0
        self.last_ctrl_at = None
        self.feedback = None
        self.source = self.epoch = None
        self.next_sequence = 0
        self.sent_frames = deque(maxlen=128)
        self.last_ack_sequence = self.last_ack_at = self.first_sent_at = None
        self.handshake_started_at = None
        self.feedback_lost = False
        self.speed = 0
        self.direction = "stop"
        self.thrust_requested = 0
        self.manual_active = False
        self.last_drive_at = None
        self.session = secrets.token_hex(16)
        self.error = "not connected"
        self.bad_lines = 0
        self.tx_frames = 0
        self.last_tx_at = None
        self.max_tx_gap = 0.0

    def _synchronize(self, reason):
        # A local token also rejects UI messages queued before takeover/recovery.
        self.session = secrets.token_hex(16)
        self.ready = self.manual_active = False
        self.direction = "stop"
        self.thrust_requested = 0
        self.last_drive_at = None
        if self.feedback:
            self.feedback["neutral_confirmed"] = False
            self.feedback.pop("acknowledged_target", None)
        self.sent_frames.clear()
        self.last_ack_sequence = self.last_ack_at = self.first_sent_at = None
        self.handshake_started_at = None
        self.last_tx_at = None
        self.error = reason

    def stop(self, now, reason="operator stop"):
        self._synchronize(reason)

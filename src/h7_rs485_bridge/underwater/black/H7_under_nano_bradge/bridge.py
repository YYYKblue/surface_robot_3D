"""Shared underwater drive/IMU session and the ordinary black robot bridge."""
from under_bridge.under import Under
from h7_rs485_bridge.bridge import V4Session


class UnderwaterDrive(V4Session, Under):
    def receive_status(self, event, now, age=0.):
        if event['model_id'] != self.model_id:
            self.unavailable('unexpected underwater model')
            return
        super().receive_status(event, now, age)

    def snapshot(self, now):
        state = super().snapshot(now)
        state['motor_profile'] = self.motor_profile if self.feedback else 'unknown'
        if self.feedback:
            state['direction_zero_ms'] = self.direction_zero_ms
        return state


class BlackUnderwater(UnderwaterDrive):
    model_id = 1
    motor_profile = 'original_bldc'
    direction_zero_ms = 1

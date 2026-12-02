"""Blue robot: three ESC outputs with a linked pair of lift motors."""
from h7_black_bridge.bridge import UnderwaterDrive


class BlueUnderwater(UnderwaterDrive):
    model_id = 2
    motor_profile = 'blue_esc'
    direction_zero_ms = 0

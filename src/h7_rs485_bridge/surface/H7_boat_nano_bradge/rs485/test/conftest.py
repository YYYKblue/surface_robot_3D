from pathlib import Path
import sys
ROOT = Path(__file__).resolve().parents[6]
for name in ('h7_rs485_bridge/surface/H7_boat_nano_bradge/rs485', 'h7_robot_bringup', 'h7_rs485_bridge/underwater/black/H7_under_nano_bradge'):
    sys.path.insert(0, str(ROOT/'src'/name))

"""Reusable offline rig for bridge/UI regression tests; no production dependencies on it."""
from pathlib import Path
import sys
import tempfile
ROOT=Path(__file__).resolve().parents[6]
for name in ('h7_rs485_bridge/surface/H7_boat_nano_bradge/rs485','h7_robot_bringup','h7_rs485_bridge/underwater/black/H7_under_nano_bradge'):
    sys.path.insert(0,str(ROOT/'src'/name))
import importlib.util
_rig_spec=importlib.util.spec_from_file_location("shared_bus_native_fixture", Path(__file__).with_name("test_shared_bus.py"))
_rig_module=importlib.util.module_from_spec(_rig_spec);_rig_spec.loader.exec_module(_rig_module)
Rig=_rig_module.Rig
_spec=importlib.util.spec_from_file_location('shared_handshake_fixture', ROOT/'src/h7_robot_bringup/test/h7_fixture.py')
_fixture=importlib.util.module_from_spec(_spec);_spec.loader.exec_module(_fixture)
event,ready_session=_fixture.event,_fixture.ready_session


def create_rig(test, model=None):
    folder=tempfile.TemporaryDirectory()
    test.addCleanup(folder.cleanup)
    return Rig(Path(folder.name), **({'model':model} if model else {}))

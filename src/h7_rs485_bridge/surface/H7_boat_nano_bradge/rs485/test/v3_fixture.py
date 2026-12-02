"""Load the matched V3 reference boards and gateway for the legacy regression rig."""
import os
from pathlib import Path
import subprocess
import tempfile


WORKSPACE = Path(__file__).resolve().parents[6]
REVISION = '74f48939309461a5c6ac2ffed5177422ee1e42b8'


def reference_source():
    provided = os.environ.get('H7_V3_TEST_SRC')
    if provided:
        return Path(provided).resolve()
    paths = [f'src/{board}/{part}' for board in ('H7_boat', 'H7_under')
             for part in ('Communication', 'Motor', 'Sensors', 'Tests')]
    paths.append('src/H7_boat_nano_bradge/nano_bridge')
    archive = subprocess.check_output(['git', 'archive', REVISION, *paths], cwd=WORKSPACE)
    subprocess.run(['tar', '-xf', '-', '-C', reference_dir.name], input=archive, check=True)
    return Path(reference_dir.name) / 'src'


# A test process extracts one snapshot and removes it at exit.
temp_root = WORKSPACE / 'temp'
temp_root.mkdir(exist_ok=True)
reference_dir = tempfile.TemporaryDirectory(prefix='v3-tests-', dir=temp_root)
V3_SRC = reference_source()

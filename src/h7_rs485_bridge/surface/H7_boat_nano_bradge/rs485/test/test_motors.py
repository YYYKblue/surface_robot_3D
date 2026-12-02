"""Run the board motor policy tests natively with their existing mock IO."""
import ctypes
import re
import shutil
import subprocess
import tempfile
from pathlib import Path

import pytest
from v3_fixture import V3_SRC


@pytest.mark.parametrize('board', ['H7_boat', 'H7_under'])
def test_production_motor_policy(board):
    if not shutil.which('gcc'):
        pytest.skip('gcc required')
    root = V3_SRC/board
    test_source = root/'Tests/test_motor.c'
    cases = re.findall(r'int (test_\w+)\(void\)', test_source.read_text())
    with tempfile.TemporaryDirectory() as work:
        # Unique dlopen paths give every test its own zeroed static state.
        base = Path(work)/'motor.so'
        subprocess.run(['gcc', '-shared', '-fPIC', '-std=c99', '-Wall', '-Wextra', '-Werror', '-Wno-misleading-indentation',
                        '-I'+str(root/'Motor/Inc'), '-I'+str(root/'Sensors/Inc'),
                        *([str(root/'Motor/Src/heading_hold.c')] if board == 'H7_under' else []), str(root/'Motor/Src/motor.c'),
                        str(test_source), '-o', str(base)], check=True)
        for case in cases:
            path = base.with_name(case+'.so');shutil.copyfile(base, path)
            result = getattr(ctypes.CDLL(str(path)), case)()
            assert result == 0, f'{board}: {case} failed at test_motor.c:{result}'

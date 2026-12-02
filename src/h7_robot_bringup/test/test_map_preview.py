from pathlib import Path
from array import array
import hashlib
import math
import os
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import patch
import numpy as np
from PIL import Image
os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from h7_robot_bringup.operator_gateway.map_preview import read_preview, grid_preview, GridPreview
from h7_robot_bringup.operator_gateway.map_preview import PreviewCache
from h7_robot_bringup.operator_gateway.grid_wire import MAX_GRID_CELLS
import base64
import zlib


def display_cells(wire):
    indices = zlib.decompress(base64.b64decode(wire['data_zlib_base64']))
    return array('b', ((-1, 0, 100)[index] for index in indices))



class PreviewTests(unittest.TestCase):
    def test_cache_reuses_unchanged_preview_and_invalidates_file_changes(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            (root/'map.yaml').write_text('resolution: 0.05\norigin: [0, 0, 0]\n')
            image = Image.new('L', (2, 2), 255)
            image.save(root/'map.pgm')
            cache = PreviewCache(max_entries=2, max_bytes=1024)
            with patch('h7_robot_bringup.operator_gateway.map_preview.read_preview', wraps=read_preview) as load:
                first = cache.read(root, 'a')
                second = cache.read(root, 'a')
                self.assertIs(first, second)
                self.assertEqual(load.call_count, 1)
                image = Image.new('L', (2, 2), 0)
                image.save(root/'map.pgm')
                third = cache.read(root, 'a')
                self.assertEqual(load.call_count, 2)
                self.assertNotEqual(list(first[0]['cells']), list(third[0]['cells']))

    def test_orientation_thresholds_and_wire(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            (root/'map.yaml').write_text('resolution: 0.05\norigin: [-1, 2, 0.3]\n')
            image = Image.new('L', (3, 2))
            image.putdata([0, 255, 128, 255, 0, 128])
            image.save(root/'map.pgm')
            data, wire = read_preview(root, 'test')
            self.assertEqual(list(data['cells']), [0, 100, -1, 100, 0, -1])
            self.assertEqual(display_cells(wire), data['cells'])
            self.assertEqual(data['origin'], [-1, 2, .3])

    def test_large_odd_map_preserves_walls_unknown_origin_and_source_files(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            (root/'map.yaml').write_text('resolution: 0.05\norigin: [-7, 3, 0.4]\n')
            # File rows are top-down; include a one-cell wall and observations
            # in partial top/right cells that must not be lost or shifted.
            pixels = np.full((2003, 2001), 255, dtype=np.uint8)
            pixels[-1, 1] = 0
            pixels[-1, 2] = 128
            pixels[-2, 0] = 128  # occupied must win over unknown
            pixels[0, -1] = 0
            pixels[:, 1001] = 0
            Image.fromarray(pixels).save(root/'map.pgm')
            before = {p.name: hashlib.sha256(p.read_bytes()).digest() for p in root.iterdir()}
            with patch('h7_robot_bringup.operator_gateway.map_preview.Image.open', side_effect=AssertionError('P5 must stream')):
                data, wire = read_preview(root, 'large')
            self.assertEqual((data['width'], data['height']), (1001, 1002))
            self.assertEqual(data['resolution'], .1)
            self.assertEqual(data['origin'], [-7, 3, .4])
            self.assertEqual(data['extent'], [2001*.05, 2003*.05])
            cells = np.asarray(data['cells']).reshape(data['height'], data['width'])
            self.assertEqual(cells[0, 0], 100)
            self.assertEqual(cells[0, 1], -1)
            self.assertEqual(cells[-1, -1], 100)
            self.assertTrue((cells[:, 500] == 100).all())
            self.assertEqual(display_cells(wire), data['cells'])
            self.assertLessEqual(len(data['cells']), MAX_GRID_CELLS)
            self.assertEqual(before, {p.name: hashlib.sha256(p.read_bytes()).digest() for p in root.iterdir()})

    def test_block_boundaries_match_ros_and_keep_partial_top_row(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            (root/'map.yaml').write_text('resolution: 0.2\norigin: [1, -2, 0]\n')
            pixels = np.array([[0, 128, 255, 255, 255],
                               [255, 255, 255, 128, 255],
                               [255, 0, 255, 255, 255]], dtype=np.uint8)
            Image.fromarray(pixels).save(root/'map.pgm')
            with patch('h7_robot_bringup.operator_gateway.map_preview.PREVIEW_SIDE', 3), patch('h7_robot_bringup.operator_gateway.map_preview.BLOCK_PIXELS', 5):
                pgm, _ = read_preview(root, 'odd')
                source = dict(width=5, height=3, resolution=.2, origin=[1, -2, 0],
                              cells=array('b', [0, 100, 0, 0, 0, 0, 0, 0, -1, 0, 100, -1, 0, 0, 0]),
                              frame='map')
                original = source['cells'][:]
                ros = grid_preview(source)
            self.assertEqual(list(pgm['cells']), [100, -1, 0, 100, 0, 0])
            self.assertEqual(pgm['cells'], ros['cells'])
            self.assertEqual(pgm['extent'], ros['extent'])
            self.assertEqual(source['cells'], original)
            self.assertEqual(source['resolution'], .2)

    def test_p5_header_comments_binary_whitespace_and_16bit_negate(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            (root/'map.yaml').write_text('resolution: 1\norigin: [0, 0, 0]\n')
            (root/'map.pgm').write_bytes(b'P5\n# map comment\n3 1\n255\n'+bytes([10, 35, 255]))
            self.assertEqual(list(read_preview(root, 'binary')[0]['cells']), [100, 100, 0])
            (root/'map.yaml').write_text('resolution: 1\norigin: [0, 0, 0]\nnegate: 1\n')
            (root/'map.pgm').write_bytes(b'P5\r\n3 1\r\n1000\r\n'+np.array([0, 500, 1000], dtype='>u2').tobytes())
            self.assertEqual(list(read_preview(root, '16bit')[0]['cells']), [0, -1, 100])

    def test_truncated_giant_map_fails_without_full_decode_or_drift_diagnosis(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            (root/'map.yaml').write_text('resolution: .05\norigin: [0, 0, 0]\n')
            (root/'map.pgm').write_bytes(b'P5\n59423 26912\n255\n\0')
            with patch('h7_robot_bringup.operator_gateway.map_preview.Image.open', side_effect=AssertionError('must not decode')):
                with self.assertRaisesRegex(ValueError, '数据不完整') as caught:
                    read_preview(root, 'truncated')
            self.assertNotIn('漂移', str(caught.exception))

    def test_other_pillow_image_formats_remain_supported(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            (root/'map.yaml').write_text('resolution: .05\norigin: [0, 0, 0]\n')
            image = Image.new('L', (3, 2))
            image.putdata([0, 128, 255, 255, 0, 128])
            image.save(root/'map.pgm', format='PNG')
            self.assertEqual(list(read_preview(root, 'image')[0]['cells']), [0, 100, -1, 100, -1, 0])

    def test_worker_coalesces_updates_and_discards_old_map_errors(self):
        worker = GridPreview()
        entered, release = threading.Event(), threading.Event()
        calls = []
        prepare = GridPreview._prepare
        def slow(data):
            calls.append(data['name'])
            if data['name'] == 'old':
                entered.set()
                release.wait(3)
                raise ValueError('old map failed')
            return prepare(data)
        base = dict(width=2001, height=2001, resolution=.05, origin=[0, 0, 0],
                    cells=array('b', [100])*(2001*2001), frame='map')
        try:
            with patch.object(GridPreview, '_prepare', side_effect=slow):
                worker.submit(dict(base, name='old'), 1)
                self.assertTrue(entered.wait(1))
                worker.submit(dict(base, name='skipped'), 1)
                worker.submit(dict(base, name='new'), 2)
                self.assertIsNone(worker.poll(2))
                release.set()
                results = []
                deadline = time.monotonic()+3
                while worker.job and time.monotonic() < deadline:
                    result = worker.poll(2)
                    if result:
                        results.append(result)
                    time.sleep(.005)
                self.assertIsNone(worker.job)
                self.assertEqual(calls, ['old', 'new'])
                self.assertEqual(len(results), 1)
                self.assertEqual(results[0][0]['source_size'], [2001, 2001])
                self.assertEqual(display_cells(results[0][1]), results[0][0]['cells'])
        finally:
            release.set()
            worker.close()

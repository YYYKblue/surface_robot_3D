"""Measured points survive padded / big-endian ROS clouds and fresh sessions."""
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import unittest
import threading
import time
from unittest.mock import patch
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from h7_robot_bringup.operator_gateway.cloud_projection import CloudProjection, CloudPreview


def cloud(points, frame='map', big=False, height=1):
    width = len(points)//height
    data = bytearray(height*(width*12+8))
    for index, name in enumerate(('x', 'y')):
        array = np.ndarray((height, width), dtype='>f4' if big else '<f4', buffer=data,
                           offset=index*4, strides=(width*12+8, 12))
        array[:] = np.array(points)[:, index].reshape(height, width)
    return NS(width=width, height=height, point_step=12, row_step=width*12+8,
              data=data, is_bigendian=big, header=NS(frame_id=frame),
              fields=[NS(name=n, datatype=7, offset=i*4) for i, n in enumerate(('x', 'y'))])


class ProjectionTests(unittest.TestCase):
    def test_scalar_voxel_keys_keep_negative_coordinates_distinct(self):
        data = CloudProjection().project(cloud([(-1, 1), (1, -1), (-1, -1), (1, 1), (-1, 1)]))
        self.assertEqual(data['point_count'], 4)
        self.assertEqual(sum(v == 100 for v in data['cells']), 4)
        self.assertEqual(data['origin'], [-1., -1., 0])

    def test_padding_endianness_accumulation_and_frame_change(self):
        projection = CloudProjection()
        first = projection.project(cloud([(0, 0), (1, 0), (0, 1), (1, 1)], big=True, height=2))
        self.assertEqual(sum(v == 100 for v in first['cells']), 4)
        second = projection.project(cloud([(2, 2), (float('nan'), 1)]))
        self.assertEqual(second['point_count'], 5)
        fresh = projection.project(cloud([(0, 0)], frame='new'))
        self.assertEqual(fresh['point_count'], 1)
        projection.reset()
        self.assertEqual(projection.project(cloud([(3, 3)]))['point_count'], 1)

    def test_unorganized_cloud_retains_detail_and_wire_size_is_bounded(self):
        points = [(i*.1, j*.1) for i in range(350) for j in range(350)]
        data = CloudProjection().project(cloud(points))
        self.assertEqual(data['point_count'], len(points))
        self.assertLessEqual(data['width']*data['height'], 1600*1600)
        projection = CloudProjection()
        data = projection.project(cloud([(0, 0), (1000, 1000)]))
        self.assertLessEqual(data['width']*data['height'], 1600*1600)
        data = projection.project(cloud([(1, 1)]), replace=True)
        self.assertEqual(data['point_count'], 1)

    def test_worker_drops_pending_frames_and_obsolete_session_results(self):
        worker = CloudPreview()
        entered, release = threading.Event(), threading.Event()
        calls = []
        original = CloudPreview._project
        def slow(projection, msg, source, observed):
            calls.append(msg)
            if len(calls) == 1:
                entered.set()
                release.wait(3)
            return original(projection, msg, source, observed)
        def drain():
            until = time.monotonic()+3
            results = []
            while time.monotonic() < until:
                result = worker.poll()
                if result:
                    results.append(result)
                if worker.job is None:
                    return results
                time.sleep(.005)
            self.fail('worker did not finish')
        try:
            with patch.object(CloudPreview, '_project', side_effect=slow):
                first, skipped, latest = [cloud([(i, i)]) for i in range(3)]
                worker.submit(first, 'scan', time.monotonic())
                self.assertTrue(entered.wait(1))
                worker.submit(skipped, 'scan', time.monotonic())
                worker.submit(latest, 'scan', time.monotonic())
                worker.reset()
                fresh = cloud([(10, 10)])
                worker.submit(fresh, 'scan', time.monotonic())
                self.assertIsNone(worker.poll())  # Main thread does not wait.
                release.set()
                results = drain()
                self.assertEqual(len(calls), 2)
                self.assertIs(calls[1], fresh)
                self.assertEqual(len(results), 1)
                self.assertEqual(results[0][0]['point_count'], 1)
                self.assertEqual(results[0][0]['origin'][:2], [10, 10])
        finally:
            release.set()
            worker.close()


if __name__ == '__main__':
    unittest.main()

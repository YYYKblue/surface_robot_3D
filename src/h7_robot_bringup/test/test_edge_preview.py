"""Survey geometry, skipped snapshots, and actual offscreen line rendering."""
import os
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import unittest

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import numpy as np
from h7_robot_bringup.operator_gateway.edge_projection import EdgeProjection, EdgeScan, read_xyz, MAX_POINTS


def cloud(points, frame='map', big=False, height=1):
    points = np.asarray(points, dtype=np.float32).reshape(-1, 3)
    width = len(points)//height
    data = bytearray(height*(width*16+8))
    for i in range(3):
        view = np.ndarray((height, width), dtype='>f4' if big else '<f4', buffer=data,
                          offset=i*4, strides=(width*16+8, 16))
        view[:] = points[:, i].reshape(height, width)
    return NS(width=width, height=height, point_step=16, row_step=width*16+8,
              data=data, is_bigendian=big, header=NS(frame_id=frame),
              fields=[NS(name=n, datatype=7, offset=i*4) for i, n in enumerate(('x', 'y', 'z'))])


def wall(xs=None, y=1.02, z=None):
    xs = np.arange(-2, 2, .025)+.011 if xs is None else np.asarray(xs)
    z = np.arange(-.15, .25, .025) if z is None else z
    return np.array([(x, y, h) for x in xs for h in z])


def segments(data):
    return [s for values in data['tiles'].values() for s in values]


class EdgeGeometryTests(unittest.TestCase):
    def test_vertical_wall_confidence_and_real_gap(self):
        xs = np.r_[np.arange(-2, -.24, .025), np.arange(.24, 2, .025)]
        msg = cloud(wall(xs))
        projection = EdgeProjection()
        first = projection.project(msg)
        self.assertGreater(len(segments(first)), 2)
        self.assertTrue(all(s[4] == 0 for s in segments(first)))
        projection.project(msg)
        confirmed = projection.project(msg)
        self.assertTrue(all(s[4] == 1 for s in segments(confirmed)))
        for s in segments(confirmed):
            self.assertFalse(min(s[0], s[2]) < 0 < max(s[0], s[2]), s)
            self.assertLess(abs(s[1]-1.02), .04)

    def test_tiles_do_not_create_false_gaps_and_new_extension_is_yellow(self):
        projection = EdgeProjection()
        for _ in range(3):
            data = projection.project(cloud(wall(np.arange(.01, 3, .025))))
        intervals = sorted((min(s[0], s[2]), max(s[0], s[2])) for s in segments(data))
        self.assertGreater(len(intervals), 2)
        self.assertTrue(all(b[0]-a[1] < .015 for a, b in zip(intervals, intervals[1:])), intervals)
        data = projection.project(cloud(wall(np.arange(2.7, 4, .025))))
        extension = [s for s in segments(data) if min(s[0], s[2]) > 3.1]
        self.assertTrue(extension)
        self.assertTrue(all(s[4] == 0 for s in extension))

    def test_horizontal_layers_and_out_of_height_points_are_not_walls(self):
        projection = EdgeProjection()
        layers = wall(z=[-.15, .24])
        for _ in range(3):
            self.assertFalse(segments(projection.project(cloud(layers))))
        projection.reset()
        high = wall()+[0, 0, 3]
        self.assertFalse(segments(projection.project(EdgeScan(cloud(high), (0, 0, 0)))))
        data = projection.project(EdgeScan(cloud(wall()), (0, 0, 0)))
        self.assertTrue(segments(data))

    def test_no_pose_or_global_fallback_keeps_old_edges_but_is_not_live(self):
        projection = EdgeProjection()
        good = projection.project(EdgeScan(cloud(wall()), (0, 0, 0)))
        no_pose = projection.project(EdgeScan(cloud(wall()+[10, 0, 0]), None))
        self.assertEqual(good['tiles'], no_pose['tiles'])
        self.assertFalse(no_pose['scan_live'])
        fallback = projection.project(cloud(wall()+[5, 0, 0]), replace=True)
        self.assertEqual(good['tiles'], fallback['tiles'])
        self.assertFalse(fallback['scan_live'])
        fresh = projection.project(cloud(wall()+[10, 0, 0], frame='new'))
        self.assertTrue(all(min(s[0], s[2]) > 7 for s in segments(fresh)))

    def test_corner_and_parallel_walls_do_not_join_across_space(self):
        a = wall(np.arange(.02, .75, .02), y=.02)
        b = a[:, [1, 0, 2]]
        data = EdgeProjection().project(cloud(np.r_[a, b]))
        self.assertGreaterEqual(len(segments(data)), 2)
        for s in segments(data):
            self.assertLess(min(abs(s[0]-s[2]), abs(s[1]-s[3])), .06, s)
        data = EdgeProjection().project(cloud(np.r_[a, a+[0, .4, 0]]))
        self.assertGreaterEqual(len(segments(data)), 2)
        self.assertTrue(all(abs(s[1]-s[3]) < .06 for s in segments(data)))

    def test_curved_wall_is_local_sections_not_a_closed_hull(self):
        angle = np.linspace(-1, 1, 300)
        points = np.array([(3*np.cos(t), 3*np.sin(t), z) for t in angle for z in np.arange(-.1, .2, .025)])
        data = EdgeProjection().project(cloud(points))
        self.assertGreater(len(segments(data)), 5)
        for s in segments(data):
            self.assertLess(abs(np.hypot(s[0], s[1])-3), .08)
            self.assertLess(abs(np.hypot(s[2], s[3])-3), .08)
            self.assertLess(np.hypot(s[2]-s[0], s[3]-s[1]), 1.2)

    def test_endian_padded_organized_cloud_and_bounded_sampling(self):
        points = wall()
        read, limited = read_xyz(cloud(points, big=True, height=2))
        np.testing.assert_allclose(read, points, atol=1e-6)
        self.assertFalse(limited)
        many = np.tile(points, (30, 1))
        read, limited = read_xyz(cloud(many))
        self.assertTrue(limited)
        self.assertLessEqual(len(read), MAX_POINTS)
        self.assertTrue(segments(EdgeProjection().project(cloud(many))))

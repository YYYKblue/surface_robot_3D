"""Bounded XY display projection of measured points, never a navigation map."""
from array import array
from concurrent.futures import ThreadPoolExecutor
import time
import numpy as np
from .grid_wire import pack_grid


class CloudProjection:
    def __init__(self):
        self.reset()

    def reset(self):
        self.frame = None
        self.keys = np.empty(0, dtype=np.int64)

    def project(self, msg, *, replace=False):
        fields = {f.name: f for f in msg.fields}
        if not all(n in fields and fields[n].datatype == 7 for n in ('x', 'y')):
            return None
        count = msg.width*msg.height
        if not count or count > 10_000_000 or msg.point_step <= 0:
            return None
        # Flatten before striding: an unorganized height=1 cloud must not be
        # decimated using a square-root stride intended for a 2D image.
        stride = max(1, (count+399999)//400000)
        xy = np.column_stack([
            np.ndarray((msg.height, msg.width), dtype='>f4' if msg.is_bigendian else '<f4',
                buffer=msg.data, offset=fields[n].offset,
                strides=(msg.row_step, msg.point_step)).ravel()[::stride]
            for n in ('x', 'y')])
        xy = xy[np.isfinite(xy).all(axis=1)]
        xy = xy[(np.abs(xy) < 100000).all(axis=1)]
        if not len(xy):
            return None
        frame = msg.header.frame_id
        if replace or frame != self.frame:
            self.reset()
        self.frame = frame
        voxels = np.floor(xy/.05).astype(np.int64) + 2000000
        # The coordinate bound above gives two integers in [0, 4000000).
        # A scalar key avoids NumPy's expensive lexicographic row sorting.
        keys = voxels[:, 0]*4000000 + voxels[:, 1]
        self.keys = np.unique(np.concatenate((self.keys, keys)))
        if len(self.keys) > 400000:
            # Display-only bounded reduction across the entire surveyed area.
            self.keys = self.keys[::int(np.ceil(len(self.keys)/400000))]
        xy = (np.column_stack((self.keys//4000000, self.keys%4000000))-2000000)*.05
        lo, hi = xy.min(axis=0), xy.max(axis=0)
        resolution = max(.05, float(max(hi-lo))/1599)
        dims = np.maximum(1, np.floor((hi-lo)/resolution).astype(int)+1)
        cells = np.full((int(dims[1]), int(dims[0])), -1, dtype=np.int8)
        ij = np.floor((xy-lo)/resolution).astype(int)
        cells[ij[:, 1], ij[:, 0]] = 100
        return dict(width=int(dims[0]), height=int(dims[1]), resolution=resolution,
            origin=[float(lo[0]), float(lo[1]), 0], cells=array('b', cells.tobytes()),
            frame=frame, cloud=True, point_count=len(self.keys),
            name=f'实时建图 · 俯视点云 · {len(self.keys):,} 格 · {resolution*100:.0f} cm/格')


class CloudPreview:
    """One projection worker and one replaceable pending scan, never a backlog.

    submit/reset/poll are called on the gateway thread. Workers only touch the
    captured projection; reset cannot mix a previous session into a new map.
    """
    def __init__(self, projection_factory=CloudProjection):
        self.projection_factory = projection_factory
        self.executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix='map-preview')
        self.job = None
        self.generation = 0
        self.reset()

    def reset(self):
        self.generation += 1
        self.projection = self.projection_factory()
        self.pending = None
        self.last_scan = 0.
        self.interval = .3
        self.frames_skipped = False

    def submit(self, msg, source, observed):
        if source == 'global' and time.monotonic()-self.last_scan < 2:
            return
        # A lower-rate global map must not replace an already pending scan.
        if source == 'global' and self.pending and self.pending[1] == 'scan':
            return
        if self.pending:
            self.frames_skipped = True
        self.pending = (msg, source, observed)
        self._start()

    def _start(self):
        if self.job is None and self.pending:
            msg, source, observed = self.pending
            self.pending = None
            if time.monotonic()-observed < 3:
                self.job = (self.generation, self.executor.submit(
                    self._project, self.projection, msg, source, observed))

    @staticmethod
    def _project(projection, msg, source, observed):
        data = projection.project(msg, replace=source == 'global')
        if data:
            data['name'] += ' · '+('扫描累积预览' if source == 'scan' else '优化地图预览')
            return data, pack_grid(data), observed, source

    def poll(self):
        if self.job is None or not self.job[1].done():
            return None
        generation, job = self.job
        self.job = None
        try:
            # Discard even exceptions from an obsolete mapping session.
            result = job.result() if generation == self.generation else None
            if result and time.monotonic()-result[2] < 3:
                if result[0].get('edges'):
                    data = result[0]
                    cost = data.get('processing_ms', 0)/1000
                    self.interval = max(.3, min(1.5, cost*4))
                    if self.frames_skipped or self.interval > .35:
                        warning = '边线更新降频或跳帧，覆盖可能不完整，请放慢并复扫'
                        data['warning'] = '；'.join(filter(None, (data.get('warning'), warning)))
                        data['name'] += ' · '+warning
                if result[3] == 'scan':
                    self.last_scan = result[2]
                return result[:3]
        finally:
            self._start()

    def close(self):
        self.pending = None
        self.executor.shutdown(wait=True)

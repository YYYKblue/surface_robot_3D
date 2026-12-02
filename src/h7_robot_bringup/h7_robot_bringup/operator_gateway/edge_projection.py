"""Bounded, incremental display of measured wall sections in the SLAM frame.

This is a survey aid, not a closed pool polygon or a navigation map. Vertical
support rejects horizontal surfaces; unsupported intervals are never filled.
"""
from dataclasses import dataclass, field
from collections import deque
import math
import time

import numpy as np

CELL = .05
SIDE = 16
TILE = CELL * SIDE
MAX_POINTS = 60000
MAX_TOUCHED = 128
MAX_TILES = 2048
MAX_SEGMENTS = MAX_TILES * 4
MAX_FITS = 64
MIN_HEIGHT = .10
MAX_GAP = .12


def vertical_support(bits):
    """At least three distinct height bands; two flat layers are insufficient."""
    rest = bits & (bits-np.uint64(1))
    return (rest & (rest-np.uint64(1))) != 0


@dataclass(frozen=True)
class EdgeScan:
    cloud: object
    # Matched IMU position in the registered cloud's gravity-aligned frame.
    origin: object
    min_height: float = -.35
    max_height: float = .45
    radius: float = 12.


@dataclass
class Evidence:
    low: np.ndarray = field(default_factory=lambda: np.full(SIDE*SIDE, np.inf, np.float32))
    high: np.ndarray = field(default_factory=lambda: np.full(SIDE*SIDE, -np.inf, np.float32))
    hits: np.ndarray = field(default_factory=lambda: np.zeros(SIDE*SIDE, np.uint8))
    heights: np.ndarray = field(default_factory=lambda: np.zeros(SIDE*SIDE, np.uint64))
    segments: list = field(default_factory=list)
    points: np.ndarray = field(default_factory=lambda: np.empty((0, 2)))
    stable: np.ndarray = field(default_factory=lambda: np.empty(0, bool))

    def prepare(self):
        ids = np.flatnonzero((self.high-self.low >= MIN_HEIGHT) & vertical_support(self.heights))
        points = np.column_stack((ids//SIDE, ids % SIDE)).astype(float)*CELL + CELL/2
        stable = self.hits[ids] >= 3
        changed = not np.array_equal(self.points, points) or not np.array_equal(self.stable, stable)
        self.points, self.stable = points, stable
        return changed


def read_xyz(msg):
    fields = {f.name: f for f in msg.fields}
    if not all(n in fields and fields[n].datatype == 7 for n in ('x', 'y', 'z')):
        raise ValueError('边线显示需要 XYZ 点云，请配套更新建图程序')
    count = msg.width * msg.height
    if count < 0 or count > 10_000_000 or msg.point_step <= 0:
        raise ValueError('无效的点云大小')
    if not count:
        return np.empty((0, 3)), False
    # Index the organized buffer directly: never flatten millions of points
    # before taking a bounded sample. Supports row padding and either endian.
    stride = max(1, math.ceil(count/MAX_POINTS))
    indices = np.arange(0, count, stride)
    if stride > 1:
        indices = np.minimum(indices+np.random.default_rng(43).integers(stride, size=len(indices)), count-1)
    rows, cols = indices//msg.width, indices % msg.width
    xyz = np.column_stack([
        np.ndarray((msg.height, msg.width), dtype='>f4' if msg.is_bigendian else '<f4',
                   buffer=msg.data, offset=fields[n].offset,
                   strides=(msg.row_step, msg.point_step))[rows, cols]
        for n in ('x', 'y', 'z')])
    xyz = xyz[np.isfinite(xyz).all(axis=1) & (np.abs(xyz) < 100000).all(axis=1)]
    return xyz, stride > 1


def sections(tile, key, tiles=None):
    """Fit up to two local directions, split at measured gaps and confidence.

    Endpoints are bounded by measured cell centres, never tile boundaries.
    No morphological closing, hull, extrapolation or forced polygon closure.
    """
    samples, flags = [], []
    for dx in (-1, 0, 1):
        for dy in (-1, 0, 1):
            neighbour = (tiles or {key: tile}).get((key[0]+dx, key[1]+dy))
            if neighbour is None:
                continue
            if not len(neighbour.points):
                continue
            xy = neighbour.points + np.array([dx, dy])*TILE
            keep = ((xy >= -.10) & (xy <= TILE+.10)).all(axis=1)
            samples.append(xy[keep])
            flags.append(neighbour.stable[keep])
    points = np.concatenate(samples) if samples else np.empty((0, 2))
    stable = np.concatenate(flags) if flags else np.empty(0, bool)
    segments = []
    for _ in range(2):
        if len(points) < 4:
            break
        centre = points.mean(axis=0)
        cov = (points-centre).T @ (points-centre)
        values, vectors = np.linalg.eigh(cov)
        tangent = vectors[:, -1]
        mask = np.abs((points-centre) @ np.array([-tangent[1], tangent[0]])) <= .045
        if mask.sum() < max(4, .75*len(points)):
            # Corners / parallel walls: bounded deterministic local RANSAC.
            rng = np.random.default_rng(17)
            pairs = rng.integers(len(points), size=(32, 2))
            directions = points[pairs[:, 1]]-points[pairs[:, 0]]
            lengths = np.linalg.norm(directions, axis=1)
            valid = lengths >= .15
            if not valid.any():
                break
            directions = directions[valid]/lengths[valid, None]
            normals = np.column_stack((-directions[:, 1], directions[:, 0]))
            anchors = points[pairs[valid, 0]]
            errors = np.abs(points @ normals.T - np.sum(anchors*normals, axis=1))
            support = errors <= .04
            mask = support[:, np.argmax(support.sum(axis=0))]
        selected, confidence = points[mask], stable[mask]
        points, stable = points[~mask], stable[~mask]
        if len(selected) < 4:
            continue
        centre = selected.mean(axis=0)
        _, vectors = np.linalg.eigh((selected-centre).T @ (selected-centre))
        tangent = vectors[:, -1]
        normal = np.array([-tangent[1], tangent[0]])
        if np.sqrt(np.mean(((selected-centre) @ normal)**2)) > .04:
            continue
        along = (selected-centre) @ tangent
        order = np.argsort(along)
        # Only directly adjacent observed samples may be connected. Each
        # link's status is based on BOTH ends, so new extensions stay yellow.
        links = []
        for a, b in zip(order, order[1:]):
            gap = along[b]-along[a]
            if 1e-5 < gap <= MAX_GAP:
                links.append((float(along[a]), float(along[b]), bool(confidence[a] and confidence[b])))
        runs = []
        for low, high, good in links:
            if runs and good == runs[-1][2] and abs(low-runs[-1][1]) < 1e-5:
                runs[-1] = (runs[-1][0], high, good)
            else:
                runs.append((low, high, good))
        offset = np.asarray(key)*TILE
        for low, high, good in runs:
            if high-low < .10:
                continue
            # Neighbour evidence prevents tile seams from looking like missed
            # scans. Clip supported links to this tile; never extend a run.
            for axis in range(2):
                if abs(tangent[axis]) > 1e-8:
                    a, b = sorted((-centre[axis]/tangent[axis], (TILE-centre[axis])/tangent[axis]))
                    low, high = max(low, a), min(high, b)
                elif not 0 <= centre[axis] <= TILE:
                    high = low
            if high-low < .005:
                continue
            a, b = centre+low*tangent+offset, centre+high*tangent+offset
            segments.append([round(float(a[0]), 4), round(float(a[1]), 4), round(float(b[0]), 4), round(float(b[1]), 4), int(good)])
    # Bound pathological noise without connecting or inventing sections.
    return segments[:4], len(segments) > 4


class EdgeProjection:
    def __init__(self):
        self.reset()

    def reset(self):
        self.frame = None
        self.tiles = {}
        self.tick = 0
        self.limited = False
        self.bounds = None
        self.changed = {}
        self.dirty = deque()
        self.queued = set()

    def project(self, msg, *, replace=False):
        start = time.monotonic()
        scan = msg if isinstance(msg, EdgeScan) else None
        if scan is not None:
            msg = scan.cloud
        if replace:
            self.changed = {}
            if self.frame is None:
                self.frame = msg.header.frame_id
            return self.snapshot(0, start, '实时扫描中断，保留已有边线；请恢复扫描')
        xyz, sampled = read_xyz(msg)
        frame = msg.header.frame_id
        if frame != self.frame:
            self.reset()
        self.frame = frame
        self.changed = {}
        # A global submap is neither a complete map nor an independent new
        # observation. Mixing it into live evidence can create duplicate edges
        # after loop correction. Keep live history and label a fallback stale.
        if scan is not None:
            if scan.origin is None:
                return self.snapshot(0, start, '等待与扫描同步的建图位姿，边线暂未更新')
            relative = xyz-np.asarray(scan.origin)
            keep = ((relative[:, 2] >= scan.min_height) & (relative[:, 2] <= scan.max_height)
                    & (np.sum(relative[:, :2]**2, axis=1) <= scan.radius**2))
            xyz = xyz[keep]
        self.tick += 1
        self.limited |= sampled
        if len(xyz):
            voxels = np.floor(xyz[:, :2]/CELL).astype(np.int64)
            keys = (voxels[:, 0]+2000000)*4000000 + voxels[:, 1]+2000000
            order = np.argsort(keys)
            keys, indices = np.unique(keys[order], return_index=True)
            xy = np.column_stack((keys//4000000-2000000, keys % 4000000-2000000))
            low = np.minimum.reduceat(xyz[order, 2], indices)
            high = np.maximum.reduceat(xyz[order, 2], indices)
            # Three distinct 6 cm height bins distinguish wall support
            # from two disconnected horizontal layers at the same XY.
            heights = np.left_shift(np.uint64(1), (np.floor(xyz[order, 2]/.06).astype(np.int64) % 64).astype(np.uint64))
            heights = np.bitwise_or.reduceat(heights, indices)
            tile_xy = xy//SIDE
            tile_keys = (tile_xy[:, 0]+200000)*400000 + tile_xy[:, 1]+200000
            order = np.argsort(tile_keys)
            unique, starts = np.unique(tile_keys[order], return_index=True)
            ends = np.r_[starts[1:], len(order)]
            # Rotate a bounded window if an unusually large scan touches too
            # many tiles; never claim coverage was complete after limiting.
            chosen = np.arange(len(unique))
            if len(chosen) > MAX_TOUCHED:
                self.limited = True
                chosen = np.roll(chosen, -(self.tick*MAX_TOUCHED % len(chosen)))[:MAX_TOUCHED]
            dirty = set()
            for index in chosen:
                group = order[starts[index]:ends[index]]
                key = tuple(int(v) for v in tile_xy[group[0]])
                tile = self.tiles.get(key)
                if tile is None:
                    if float(high[group].max()-low[group].min()) < .06:
                        continue  # Flat floor/isolated heights need no history.
                    if len(self.tiles) >= MAX_TILES:
                        self.limited = True
                        continue
                    tile = self.tiles[key] = Evidence()
                cells = (xy[group, 0] % SIDE)*SIDE + xy[group, 1] % SIDE
                tile.low[cells] = np.minimum(tile.low[cells], low[group])
                tile.high[cells] = np.maximum(tile.high[cells], high[group])
                tile.heights[cells] |= heights[group]
                supported = cells[(high[group]-low[group] >= MIN_HEIGHT) & vertical_support(heights[group])]
                tile.hits[supported] = np.minimum(tile.hits[supported]+1, 3)
                if tile.prepare():
                    dirty.update((key[0]+dx, key[1]+dy) for dx in (-1, 0, 1) for dy in (-1, 0, 1))
            for key in sorted(dirty):
                if key in self.tiles and key not in self.queued:
                    self.dirty.append(key)
                    self.queued.add(key)
            lo, hi = xyz[:, :2].min(axis=0), xyz[:, :2].max(axis=0)
            if self.bounds is None:
                self.bounds = (lo, hi)
            else:
                self.bounds = (np.minimum(self.bounds[0], lo), np.maximum(self.bounds[1], hi))
        fitted = 0
        while self.dirty and fitted < MAX_FITS:
            if fitted and time.monotonic()-start >= .025:
                break
            key = self.dirty.popleft()
            self.queued.remove(key)
            tile = self.tiles[key]
            fitted += 1
            result, clipped = sections(tile, key, self.tiles)
            if result != tile.segments:
                tile.segments = result
                self.changed[f'{key[0]},{key[1]}'] = result
            self.limited |= clipped
        return self.snapshot(len(xyz), start, '边线局部更新中，显示尚未追上扫描' if self.dirty else '')

    def snapshot(self, count, start, warning=''):
        tiles = {f'{key[0]},{key[1]}': tile.segments for key, tile in self.tiles.items() if tile.segments}
        if self.bounds is None:
            bounds = [-5., -5., 10., 10.]
        else:
            lo, hi = self.bounds
            bounds = [float(lo[0])-.5, float(lo[1])-.5,
                      max(1., float(hi[0]-lo[0])+1), max(1., float(hi[1]-lo[1])+1)]
        if self.limited:
            warning = (warning+'；' if warning else '')+'边线预览已限量，覆盖可能不完整，请放慢并复扫'
        return dict(edges=True, cloud=True, frame=self.frame, tiles=tiles, changed_tiles=self.changed, bounds=bounds,
                    point_count=count, warning=warning, scan_live=not (warning.startswith('实时扫描中断') or warning.startswith('等待')),
                    processing_ms=round((time.monotonic()-start)*1000, 2),
                    name='实时建图 · 实测边线 · 绿：稳定 / 黄：待确认 · 缺口不补线'+
                         (' · '+warning if warning else ''))

"""Bounded display-only map loading; navigation keeps its original map reader."""
from array import array
from collections import OrderedDict
from concurrent.futures import ThreadPoolExecutor
import math
import os
import numpy as np
from PIL import Image
import yaml
from .grid_wire import MAX_GRID_CELLS, pack_grid


PREVIEW_SIDE = math.isqrt(MAX_GRID_CELLS)
BLOCK_PIXELS = 1_000_000
MAX_ROW_PIXELS = 16_000_000
MAX_DECODE_PIXELS = 16_000_000


def preview_factor(width, height):
    if (not isinstance(width, int) or not isinstance(height, int)
            or width <= 0 or height <= 0 or width > MAX_ROW_PIXELS):
        raise ValueError('地图源图像尺寸无效或超出预览读取范围')
    return max(1, (width+PREVIEW_SIDE-1)//PREVIEW_SIDE, (height+PREVIEW_SIDE-1)//PREVIEW_SIDE)


def _reduce_blocks(width, height, factor, blocks, lookup):
    """Pool occupied > unknown > free, anchored at the ROS bottom-left cell.

    Source blocks and intermediates stay bounded, even for multi-GB P5 maps.
    A single measured occupied cell survives reduction; unknown is never
    turned into free by neighbouring free cells. This is ONLY display data.
    """
    result = np.zeros(((height+factor-1)//factor, (width+factor-1)//factor), dtype=np.uint8)
    columns = np.arange(0, width, factor)
    for y, pixels in blocks:
        ranks = lookup[pixels]
        horizontal = np.maximum.reduceat(ranks, columns, axis=1)
        rows = np.arange(y, y+len(pixels))//factor
        starts = np.r_[0, np.flatnonzero(np.diff(rows))+1]
        pooled = np.maximum.reduceat(horizontal, starts, axis=0)
        target = result[rows[0]:rows[-1]+1]
        np.maximum(target, pooled, out=target)
    return array('b', np.array([0, -1, 100], dtype=np.int8)[result].tobytes())


def _display_data(width, height, resolution, origin, cells, factor, **extra):
    if (not math.isfinite(resolution) or resolution <= 0 or len(origin) != 3
            or not all(math.isfinite(v) for v in origin)
            or not all(math.isfinite(v) for v in (resolution*width, resolution*height, resolution*factor))):
        raise ValueError('地图分辨率或原点无效')
    name = extra.pop('name', '实时定位地图')
    if factor > 1:
        name += f' · 缩略预览（{resolution*factor:g} m/格）'
    return dict(extra, width=(width+factor-1)//factor, height=(height+factor-1)//factor,
                resolution=resolution*factor, origin=list(origin), cells=cells, name=name,
                # Last row/column can be partial. Keep exact metric bounds;
                # never stretch X/Y separately or shift the map origin.
                extent=[width*resolution, height*resolution], preview_scale=factor,
                source_size=[width, height], source_resolution=resolution)


def grid_preview(data):
    """Reduce a ROS occupancy grid before transmission; never mutate its data."""
    width, height = data['width'], data['height']
    factor = preview_factor(width, height)
    if len(data['cells']) != width*height:
        raise ValueError('地图栅格数据长度无效')
    if factor == 1:
        return data
    source = np.asarray(data['cells'], dtype=np.int8).reshape(height, width)
    # View signed -1 as 255 for the lookup; all valid ROS 0..100 values
    # retain the renderer's occupied threshold of 65.
    lookup = np.ones(256, dtype=np.uint8)
    lookup[:65], lookup[65:101] = 0, 2
    rows = max(1, BLOCK_PIXELS//width)
    blocks = ((y, source[y:y+rows].view(np.uint8)) for y in range(0, height, rows))
    cells = _reduce_blocks(width, height, factor, blocks, lookup)
    extra = {k: v for k, v in data.items() if k not in ('width', 'height', 'resolution', 'origin', 'cells')}
    return _display_data(width, height, data['resolution'], data['origin'], cells, factor, **extra)


class GridPreview:
    """One live-grid worker and one latest pending grid; no callback backlog."""
    def __init__(self):
        self.executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix='grid-preview')
        self.job = self.pending = None

    def submit(self, data, generation):
        self.pending = (generation, data)
        self._start(generation)

    def _start(self, generation):
        if self.job is None and self.pending:
            epoch, data = self.pending
            self.pending = None
            if epoch == generation:
                self.job = (epoch, self.executor.submit(self._prepare, data))

    @staticmethod
    def _prepare(data):
        display = grid_preview(data)
        return display, pack_grid(display)

    def poll(self, generation):
        if self.job is None or not self.job[1].done():
            return None
        epoch, job = self.job
        self.job = None
        try:
            return job.result() if epoch == generation else None
        finally:
            self._start(generation)

    def close(self):
        self.pending = None
        self.executor.shutdown(wait=False, cancel_futures=True)


def _pgm_header(stream):
    """Read just the P5 header, leaving binary whitespace/# pixels untouched."""
    def token():
        value = bytearray()
        while stream.tell() < 65536:
            char = stream.read(1)
            if not char:
                break
            if char == b'#' and not value:
                stream.readline(65536-stream.tell())
            elif char.isspace():
                if value:
                    return bytes(value), char
            else:
                value.extend(char)
        raise ValueError('PGM 地图文件头无效或过长')
    magic, _ = token()
    if magic != b'P5':
        raise ValueError('需要二进制 PGM 地图')
    width, _ = token()
    height, _ = token()
    maximum, delimiter = token()
    if delimiter == b'\r' and stream.peek(1)[:1] == b'\n':
        stream.read(1)
    width, height, maximum = int(width), int(height), int(maximum)
    if not 0 < maximum <= 65535:
        raise ValueError('PGM 灰度范围无效')
    return width, height, maximum, stream.tell()


_SAVE_FILES = ('trajectory.pcd', 'globalmap.pcd', 'map.pgm', 'map.yaml')


def check_save_destination(directory):
    """Check this UI-owned mapping session before asking FAST-LIO to stop."""
    if not directory.is_dir() or not os.access(directory, os.W_OK | os.X_OK):
        raise ValueError(f'地图目录不可写：{directory}')
    if os.statvfs(directory).f_bavail == 0:
        raise ValueError(f'地图目录磁盘空间已满：{directory}')
    for name in _SAVE_FILES:
        path = directory / name
        if path.is_symlink() or (path.exists() and
                (not path.is_file() or not os.access(path, os.W_OK))):
            raise ValueError(f'{name} 不是可写的普通文件：{path}')


def _check_binary_pcd(stream, size):
    # The mapping writer emits PCL binary files. Validate their layout without
    # loading multi-million-point clouds into the gateway's ROS callback thread.
    header = {}
    while stream.tell() < 65536:
        line = stream.readline(65536 - stream.tell())
        if not line:
            break
        parts = line.split()
        if parts and not parts[0].startswith(b'#'):
            header[parts[0]] = parts[1:]
            if parts[0] == b'DATA':
                break
    if header.get(b'DATA') != [b'binary']:
        raise ValueError('缺少 binary PCD 文件头')
    fields = header[b'FIELDS']
    sizes = list(map(int, header[b'SIZE']))
    counts = list(map(int, header.get(b'COUNT', [b'1'] * len(fields))))
    width, height, points = (int(header[key][0]) for key in (b'WIDTH', b'HEIGHT', b'POINTS'))
    if (not {b'x', b'y', b'z'}.issubset(fields) or not len(fields) == len(sizes) == len(counts)
            or min(width, height, *sizes, *counts) < 1 or width * height != points):
        raise ValueError('PCD 字段或点数无效')
    if size - stream.tell() != points * sum(s * c for s, c in zip(sizes, counts)):
        raise ValueError('PCD 数据长度与点数不符')


def saved_map_errors(directory):
    """Read only the headers and small metadata of a freshly saved FAST-LIO map."""
    errors = []
    for name in _SAVE_FILES:
        path = directory / name
        try:
            if path.is_symlink() or not path.is_file():
                raise ValueError('缺失或不是普通文件')
            with path.open('rb') as stream:
                size = os.fstat(stream.fileno()).st_size
                if name.endswith('.pcd'):
                    _check_binary_pcd(stream, size)
                elif name.endswith('.pgm'):
                    w, h, maximum, offset = _pgm_header(stream)
                    if min(w, h) <= 0 or size - offset != w * h * (1 if maximum < 256 else 2):
                        raise ValueError('PGM 尺寸与像素数据长度不符')
                else:
                    if not 0 < size <= 65536:
                        raise ValueError('YAML 文件长度异常')
                    metadata = yaml.safe_load(stream)
                    if not isinstance(metadata, dict):
                        raise ValueError('缺少地图元数据')
                    if (directory / metadata['image']).resolve() != (directory / 'map.pgm').resolve():
                        raise ValueError('引用的图像与本次 map.pgm 不符')
                    res = float(metadata['resolution'])
                    origin = metadata['origin']
                    if (not math.isfinite(res) or res <= 0 or not isinstance(origin, list)
                            or len(origin) != 3 or not all(math.isfinite(v) for v in origin)
                            or metadata['negate'] not in (0, 1)
                            or not 0 <= metadata['free_thresh'] < metadata['occupied_thresh'] <= 1):
                        raise ValueError('地图元数据无效')
        except (OSError, ValueError, TypeError, IndexError, KeyError, OverflowError, RuntimeError, yaml.YAMLError) as exc:
            errors.append(f'{name}（{exc}）')
    return errors


def _read_pixels(path, free, occupied, negate):
    with path.open('rb') as stream:
        binary = stream.read(2) == b'P5'
        stream.seek(0)
        if binary:
            width, height, maximum, offset = _pgm_header(stream)
            factor = preview_factor(width, height)
            itemsize = 1 if maximum < 256 else 2
            if os.fstat(stream.fileno()).st_size < offset+width*height*itemsize:
                raise ValueError('PGM 地图像素数据不完整')
            values = np.arange(maximum+1, dtype=float)
            probability = values/maximum if negate else (maximum-values)/maximum
            lookup = np.ones(maximum+1, dtype=np.uint8)
            lookup[probability < free], lookup[probability > occupied] = 0, 2
            rows = max(1, BLOCK_PIXELS//width)
            def blocks():
                for y in range(0, height, rows):
                    count = min(rows, height-y)
                    stream.seek(offset+(height-y-count)*width*itemsize)
                    raw = stream.read(count*width*itemsize)
                    if len(raw) != count*width*itemsize:
                        raise ValueError('PGM 地图像素数据不完整')
                    pixels = np.frombuffer(raw, dtype='u1' if itemsize == 1 else '>u2').reshape(count, width)[::-1]
                    if pixels.max() > maximum:
                        raise ValueError('PGM 像素超出灰度范围')
                    yield y, pixels
            return width, height, factor, _reduce_blocks(width, height, factor, blocks(), lookup)
    # Retain support for other small Pillow-readable images. Large
    # FAST-LIO P5 maps use the bounded reader above, not Pillow's full decode.
    try:
        with Image.open(path) as image:
            width, height = image.size
            factor = preview_factor(width, height)
            if width*height > MAX_DECODE_PIXELS:
                raise ValueError('此格式的地图过大，预览需要二进制 PGM（P5）格式')
            pixels = np.asarray(image.convert('L'))[::-1]
    except (Image.DecompressionBombError, Image.DecompressionBombWarning) as exc:
        raise ValueError('此格式的地图过大，预览需要二进制 PGM（P5）格式') from exc
    values = np.arange(256, dtype=float)
    probability = values/255. if negate else (255.-values)/255.
    lookup = np.ones(256, dtype=np.uint8)
    lookup[probability < free], lookup[probability > occupied] = 0, 2
    rows = max(1, BLOCK_PIXELS//width)
    blocks = ((y, pixels[y:y+rows]) for y in range(0, height, rows))
    return width, height, factor, _reduce_blocks(width, height, factor, blocks, lookup)


class PreviewCache:
    """Bounded cache of display payloads; never used by navigation."""
    def __init__(self, max_entries=4, max_bytes=24_000_000):
        self.max_entries = max_entries
        self.max_bytes = max_bytes
        self.entries = OrderedDict()
        self.bytes = 0

    @staticmethod
    def signature(directory):
        return tuple((stat.st_dev, stat.st_ino, stat.st_size, stat.st_mtime_ns, stat.st_ctime_ns)
                     for stat in ((directory/name).stat() for name in ('map.yaml', 'map.pgm')))

    def read(self, directory, name):
        key = (str(directory.resolve()), name)
        old = self.entries.pop(key, None)
        if old:
            self.bytes -= old[2]
        signature = self.signature(directory)
        if old and old[0] == signature:
            self.entries[key] = old
            self.bytes += old[2]
            return old[1]

        result = read_preview(directory, name)
        data, wire = result
        size = len(data['cells']) + len(wire['data_zlib_base64'])
        if (size <= self.max_bytes and self.max_entries > 0
                and signature == self.signature(directory)):
            while self.entries and (len(self.entries) >= self.max_entries or self.bytes+size > self.max_bytes):
                _, evicted = self.entries.popitem(last=False)
                self.bytes -= evicted[2]
            self.entries[key] = (signature, result, size)
            self.bytes += size
        return result


def read_preview(directory, name):
    metadata = yaml.safe_load((directory/'map.yaml').read_text())
    if not isinstance(metadata, dict):
        raise ValueError('地图元数据无效')
    resolution = float(metadata.get('resolution', 0))
    origin = metadata.get('origin', [])
    if (not math.isfinite(resolution) or resolution <= 0 or len(origin) != 3
            or not all(math.isfinite(v) for v in origin)):
        raise ValueError('地图分辨率或原点无效')
    free = float(metadata.get('free_thresh', .196))
    occupied = float(metadata.get('occupied_thresh', .65))
    if not 0 <= free < occupied <= 1:
        raise ValueError('地图占用阈值无效')
    width, height, factor, cells = _read_pixels(directory/'map.pgm', free, occupied, metadata.get('negate', 0))
    data = _display_data(width, height, resolution, origin, cells, factor,
                         frame='map', name=name, map_name=name)
    return data, pack_grid(data)

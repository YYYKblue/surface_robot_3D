"""Encode ROS occupancy and measured edge previews for the operator's indexed Qt map."""
import base64
import math
import zlib

import numpy as np
from PIL import Image, ImageDraw

MAX_GRID_CELLS = 4_000_000


def pack_grid(data):
    if data.get('edges'):
        x, y, dx, dy = data['bounds']
        resolution = max(.05, dx/1599, dy/1599)
        width, height = math.ceil(dx/resolution)+1, math.ceil(dy/resolution)+1
        image = Image.new('L', (width, height))
        draw = ImageDraw.Draw(image)
        for segments in data['tiles'].values():
            for x1, y1, x2, y2, stable in segments:
                draw.line(((x1-x)/resolution, (y1-y)/resolution, (x2-x)/resolution, (y2-y)/resolution),
                          fill=2 if stable else 1)
        pixels = image.tobytes()
        yaw = 0.
    elif 'cells' in data:
        width, height, resolution = data['width'], data['height'], data['resolution']
        x, y, yaw = data['origin']
        cells = np.asarray(data['cells'], dtype=np.int8)
        pixels = np.where(cells < 0, 0, np.where(cells >= 65, 2, 1)).astype(np.uint8).tobytes()
    else:
        return {}
    return dict(width=width, height=height, resolution=resolution, origin=dict(x=x, y=y, yaw=yaw),
                frame_id=data.get('frame', 'map'), encoding='indexed8_zlib',
                data_zlib_base64=base64.b64encode(zlib.compress(pixels, 1)).decode('ascii'))

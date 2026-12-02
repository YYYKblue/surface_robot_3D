"""Read a portable occupancy grid in ROS cell order."""
from pathlib import Path
import math

import numpy as np
from PIL import Image
import yaml


def read_grid(directory):
    directory = Path(directory)
    metadata = yaml.safe_load((directory / 'map.yaml').read_text())
    if not isinstance(metadata, dict):
        raise ValueError('map.yaml must contain occupancy metadata')
    origin = metadata.get('origin', [])
    resolution = float(metadata.get('resolution', 0))
    if (len(origin) != 3 or not all(math.isfinite(v) for v in origin)
            or not math.isfinite(resolution) or resolution <= 0):
        raise ValueError('invalid map origin/resolution')
    occupied = float(metadata.get('occupied_thresh', .65))
    free = float(metadata.get('free_thresh', .196))
    if not 0 <= free < occupied <= 1:
        raise ValueError('invalid occupancy thresholds')
    # Do not follow stale absolute paths to another machine's map.
    with Image.open(directory / 'map.pgm') as image:
        pixels = np.array(image.convert('L'), dtype=float)
    probability = pixels / 255. if metadata.get('negate', 0) else (255. - pixels) / 255.
    cells = np.full(pixels.shape, -1, dtype=np.int8)
    cells[probability < free] = 0
    cells[probability > occupied] = 100
    return metadata, np.flipud(cells).copy()

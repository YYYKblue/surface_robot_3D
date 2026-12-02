"""Rasterize a height slice of a FAST-LIO point cloud for localization."""
from pathlib import Path
import math

import numpy as np


def read_fields(path, columns):
    """Read scalar PCD columns in file order, retaining trajectory row indices."""
    path = Path(path)
    with path.open("rb") as stream:
        header = {}
        for _ in range(100):
            line = stream.readline()
            if not line:
                raise ValueError(f"incomplete PCD header: {path}")
            parts = line.decode("ascii").strip().split()
            if not parts or parts[0].startswith("#"):
                continue
            header[parts[0]] = parts[1:]
            if parts[0] == "DATA":
                break
        names = header.get("FIELDS", [])
        sizes = list(map(int, header.get("SIZE", [])))
        types = header.get("TYPE", [])
        counts = list(map(int, header.get("COUNT", ["1"] * len(names))))
        if (not names or len(set(names)) != len(names)
                or not len(names) == len(sizes) == len(types) == len(counts)
                or any(v <= 0 for v in counts) or not all(k in names for k in columns)):
            raise ValueError(f"invalid PCD fields: {path}")
        for key in columns:
            if counts[names.index(key)] != 1:
                raise ValueError(f"requested PCD fields must be scalar: {path}")
        number = int(header["POINTS"][0])
        if not 0 < number <= 10_000_000:
            raise ValueError(f"invalid or oversized PCD point count: {path}")
        encoding = header.get("DATA", [""])[0]
        if encoding == "binary":
            formats = {("F", 4): "<f4", ("F", 8): "<f8",
                       **{(t, s): f"<{kind}{s}" for t, kind in (("I", "i"), ("U", "u"))
                          for s in (1, 2, 4, 8)}}
            dtype = np.dtype([(n, formats[(t, s)], (c,))
                              for n, t, s, c in zip(names, types, sizes, counts)])
            data = np.fromfile(stream, dtype=dtype, count=number)
            if len(data) != number:
                raise ValueError(f"truncated PCD payload: {path}")
            xyz = np.column_stack([data[k][:, 0] for k in columns])
        elif encoding == "ascii":
            data = np.loadtxt(stream, ndmin=2)
            if data.shape != (number, sum(counts)):
                raise ValueError(f"PCD ASCII dimensions do not match header: {path}")
            offsets = np.cumsum([0] + counts[:-1])
            xyz = data[:, [offsets[names.index(k)] for k in columns]]
        else:
            raise ValueError(f"unsupported PCD DATA {encoding!r}: {path}; use binary or ascii PCD")
    return np.asarray(xyz, dtype=float)


def read_xyz(path):
    xyz = read_fields(path, ("x", "y", "z"))
    return xyz[np.isfinite(xyz).all(axis=1)]


def load_pcd_map(directory, *, min_height=-.10, max_height=.20, roi_margin=2.0):
    if (not all(math.isfinite(v) for v in (min_height, max_height, roi_margin))
            or min_height >= max_height or not 0 < roi_margin <= 10):
        raise ValueError("invalid 3D map slice or ROI margin")
    trajectory = read_xyz(directory / "trajectory.pcd")
    cloud = read_xyz(directory / "globalmap.pcd")
    if len(trajectory) < 3 or not len(cloud):
        raise ValueError("3D map/trajectory has too few finite points")
    from scipy.spatial import cKDTree
    lower, upper = trajectory[:, :2].min(axis=0)-roi_margin, trajectory[:, :2].max(axis=0)+roi_margin
    cloud = cloud[((cloud[:, :2] >= lower) & (cloud[:, :2] <= upper)).all(axis=1)]
    # FAST-LIO stores each survey pose in map. Use local survey height on a
    # pitched/sloping trajectory, instead of one median for the whole map.
    _, nearest = cKDTree(trajectory[:, :2]).query(cloud[:, :2])
    relative_z = cloud[:, 2] - trajectory[nearest, 2]
    in_slice = (relative_z >= min_height) & (relative_z <= max_height)
    # A bank can lie wholly outside the nominal slice. Keep columns with a
    # measured vertical extent, while an isolated flat floor stays excluded.
    resolution = .05
    _, columns = np.unique(np.floor(cloud[:, :2]/resolution).astype(np.int64),
                           axis=0, return_inverse=True)
    low = np.full(len(cloud), np.inf)
    high = np.full(len(cloud), -np.inf)
    np.minimum.at(low, columns, cloud[:, 2])
    np.maximum.at(high, columns, cloud[:, 2])
    wall = cloud[in_slice | ((high[columns] - low[columns]) >= resolution), :2]
    # Dense repeated returns must not outweigh sparse but well-spread wall points.
    _, ids = np.unique(np.floor(wall/.025).astype(np.int64), axis=0, return_index=True)
    wall = wall[np.sort(ids)]
    if len(wall) < 6:
        raise ValueError("3D map has too few wall-height points")
    origin = np.floor(np.minimum(wall.min(axis=0), trajectory[:, :2].min(axis=0))/resolution)*resolution-resolution
    shape = np.ceil((np.maximum(wall.max(axis=0), trajectory[:, :2].max(axis=0))-origin)/resolution).astype(int)+2
    if int(shape[0])*int(shape[1]) > 4_000_000:
        raise ValueError("3D map slice is too large to rasterize")
    cells = np.full((shape[1], shape[0]), -1, dtype=np.int8)
    indices = np.floor((wall-origin)/resolution).astype(int)
    cells[indices[:, 1], indices[:, 0]] = 100
    return dict(resolution=resolution, origin=[*origin.tolist(), 0.],
                source="globalmap.pcd", relative_slice_z=[min_height, max_height]), cells

"""Select occupancy data and optional map-frame localization boundaries."""
from pathlib import Path
import yaml

from .geometry import MapBoundary
from .pcd_map import load_pcd_map
from .grid_map import read_grid


DEFAULT_MAP_NAME = "map_20261103_173111_898097"


def default_map_root():
    """Find workspace maps from either a source or an installed package."""
    for parent in Path(__file__).resolve().parents:
        directory = parent / "map"
        if directory.is_dir():
            return directory
    return Path.home() / "Desktop/Ros2_ws/map"


def read_geometry(directory, geometry_file):
    if not geometry_file:
        return {}
    geometry = yaml.safe_load(Path(geometry_file).expanduser().read_text())
    if not isinstance(geometry, dict) or geometry.get("map_name") != directory.name:
        raise ValueError("geometry map_name does not match the selected map directory")
    return geometry


def load_task_map(map_dir, geometry_file="", **slice_options):
    directory = Path(map_dir).expanduser().resolve()
    geometry = read_geometry(directory, geometry_file)
    grid = [(directory / name).is_file() for name in ("map.yaml", "map.pgm")]
    if any(grid) and not all(grid):
        raise ValueError("occupancy map requires both map.yaml and map.pgm")
    if all(grid):
        metadata, cells = read_grid(directory)
        metadata["source"] = "map.pgm"
    else:
        metadata, cells = load_pcd_map(directory, **slice_options)
    x, y, yaw = metadata["origin"]
    resolution = metadata["resolution"]
    height, width = cells.shape
    settings = dict(origin_x_m=float(x), origin_y_m=float(y), axis_yaw_rad=float(yaw),
                    length_m=float(width * resolution), width_m=float(height * resolution),
                    map_frame=geometry.get("map_frame", "map"))
    boundary = (MapBoundary(geometry["boundary_xy"], geometry.get("boundary_closed", True))
                if geometry else None)
    return directory.name, metadata, settings, cells, boundary

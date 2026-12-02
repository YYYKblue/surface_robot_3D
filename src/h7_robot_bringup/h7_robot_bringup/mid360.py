"""Project one Livox packet into a planar scan; empty bins stay unknown."""
from dataclasses import dataclass
import math
import numpy as np

from fastlio_localization.readiness import rotation_matrix


@dataclass(frozen=True)
class ProjectionConfig:
    sensor_min_range_m: float = .20
    min_height_m: float = -.10
    max_height_m: float = .20
    range_min_m: float = .15
    range_max_m: float = 10.
    bins: int = 720
    hull_half_length_m: float = .25
    hull_half_width_m: float = .225
    self_filter_margin_m: float = .015

    def validate(self):
        values = tuple(v for v in vars(self).values())
        if not all(math.isfinite(v) for v in values):
            raise ValueError("nonfinite projection setting")
        if (not self.min_height_m < self.max_height_m
                or not 0 < self.range_min_m < self.range_max_m
                or not 0 < self.sensor_min_range_m < self.range_max_m
                or type(self.bins) is not int or not 36 <= self.bins <= 3600
                or min(self.hull_half_length_m, self.hull_half_width_m) <= 0
                or self.self_filter_margin_m < 0):
            raise ValueError("invalid projection settings")
        return self


def valid_sensor_points(xyz, config):
    """Validity belongs to the lidar origin, before any mounting translation."""
    points = np.asarray(xyz, dtype=float).reshape(-1, 3)
    return (np.isfinite(points).all(axis=1)
            & (np.einsum('ij,ij->i', points, points) > config.sensor_min_range_m ** 2))


def wall_slice_points(xyz, rotation, translation, config):
    """Keep the filtered 3D slice before nearest-per-angle reduction."""
    points = np.asarray(xyz, dtype=float).reshape(-1, 3)
    points = points[valid_sensor_points(points, config)]
    points = points @ np.asarray(rotation).T + np.asarray(translation)
    return slice_base_points(points, config)


def slice_base_points(points, config):
    """Crop already validated/transformed evidence without a second transform."""
    c = config
    distance = np.hypot(points[:, 0], points[:, 1])
    inside_hull = ((np.abs(points[:, 0]) <= c.hull_half_length_m + c.self_filter_margin_m)
                   & (np.abs(points[:, 1]) <= c.hull_half_width_m + c.self_filter_margin_m))
    valid = (~inside_hull & (points[:, 2] >= c.min_height_m)
             & (points[:, 2] <= c.max_height_m)
             & (distance >= c.range_min_m) & (distance <= c.range_max_m))
    return points[valid]


def project_slice(points, config):
    """Project an already filtered base_link slice into the diagnostic scan."""
    c = config
    points = np.asarray(points, dtype=float).reshape(-1, 3)
    distance = np.hypot(points[:, 0], points[:, 1])
    angle = np.arctan2(points[:, 1], points[:, 0])
    step = 2*math.pi/c.bins
    index = np.floor((angle + math.pi)/step + .5).astype(int) % c.bins
    ranges = np.full(c.bins, np.inf)
    np.minimum.at(ranges, index, distance)
    return ranges


def project_points(xyz, rotation, translation, config):
    """Transform once to base_link, crop in height and choose nearest returns."""
    return project_slice(wall_slice_points(xyz, rotation, translation, config), config)

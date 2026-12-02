"""Provide occupancy data and optional map boundaries to the localization monitor."""
from fastlio_localization.manager import LocalizationManager as OdometryMonitor
from .map_config import load_task_map
from .runner import run


class LocalizationManager(OdometryMonitor):
    def __init__(self, **kwargs):
        super().__init__(load_task_map, **kwargs)


def main(args=None):
    run(LocalizationManager, args)

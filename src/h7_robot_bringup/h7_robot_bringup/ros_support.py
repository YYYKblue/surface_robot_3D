from builtin_interfaces.msg import Time
from fastlio_localization.readiness import stamp_ns


def stamp(ns):
    sec, nanosec = divmod(ns, 1_000_000_000)
    return Time(sec=sec, nanosec=nanosec)

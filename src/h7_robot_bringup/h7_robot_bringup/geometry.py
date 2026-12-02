"""Planar boundaries used by the localization readiness check."""
import math


class MapBoundary:
    def __init__(self, points, closed):
        if type(closed) is not bool:
            raise ValueError("boundary_closed must be boolean")
        points = [tuple(float(v) for v in p) for p in points]
        if any(len(p) != 2 or not all(map(math.isfinite, p)) for p in points):
            raise ValueError("boundary requires finite [x, y] coordinates")
        if closed and points and points[0] == points[-1]:
            points.pop()
        if len(points) < (3 if closed else 2) or len(set(points)) != len(points):
            raise ValueError("boundary requires distinct vertices")
        self.closed = closed
        self.segments = list(zip(points, points[1:] + (points[:1] if closed else [])))
        for i, (a, b) in enumerate(self.segments):
            if math.dist(a, b) <= 1e-6:
                raise ValueError("boundary contains a zero-length segment")
            for j in range(i + 2, len(self.segments)):
                if closed and i == 0 and j == len(self.segments) - 1:
                    continue
                if self._segments_cross(a, b, *self.segments[j]):
                    raise ValueError("boundary self-intersects")
        if closed and abs(sum(a[0]*b[1] - a[1]*b[0] for a, b in self.segments)) < 2e-9:
            raise ValueError("closed boundary has zero area")

    @staticmethod
    def _segments_cross(a, b, c, d):
        def orient(p, q, r):
            return ((q[0] - p[0]) * (r[1] - p[1])
                    - (q[1] - p[1]) * (r[0] - p[0]))

        def between(p, q, r):
            return (min(p[0], r[0]) - 1e-9 <= q[0] <= max(p[0], r[0]) + 1e-9
                    and min(p[1], r[1]) - 1e-9 <= q[1] <= max(p[1], r[1]) + 1e-9)

        ab_c, ab_d = orient(a, b, c), orient(a, b, d)
        cd_a, cd_b = orient(c, d, a), orient(c, d, b)
        if ab_c * ab_d < -1e-12 and cd_a * cd_b < -1e-12:
            return True
        return ((abs(ab_c) <= 1e-12 and between(a, c, b))
                or (abs(ab_d) <= 1e-12 and between(a, d, b))
                or (abs(cd_a) <= 1e-12 and between(c, a, d))
                or (abs(cd_b) <= 1e-12 and between(c, b, d)))

    def contains_pose(self, pose, margin_m=.25):
        x, y = pose.x, pose.y
        if not all(map(math.isfinite, (x, y))):
            return False
        inside = False
        for (ax, ay), (bx, by) in self.segments:
            dx, dy = bx - ax, by - ay
            t = max(0., min(1., ((x-ax)*dx + (y-ay)*dy) / (dx*dx + dy*dy)))
            if math.hypot(x-ax-t*dx, y-ay-t*dy) <= (margin_m if self.closed else .85):
                return True
            if self.closed and (ay > y) != (by > y) and x < ax + (y-ay)*dx/dy:
                inside = not inside
        return inside

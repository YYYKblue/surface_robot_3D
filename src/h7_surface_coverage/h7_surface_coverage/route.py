"""Fixed map-frame route and the surface vessel's segment follower."""
from dataclasses import dataclass
import math


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


@dataclass(frozen=True)
class Segment:
    start: tuple
    end: tuple
    kind: str

    @property
    def yaw(self):
        return math.atan2(self.end[1]-self.start[1], self.end[0]-self.start[0])

    def projection(self, xy):
        dx, dy = xy[0]-self.start[0], xy[1]-self.start[1]
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        along = dx*c + dy*s
        cross = dy*c - dx*s  # positive to the left of travel
        length = math.dist(self.start, self.end)
        offset = min(length, max(0., along))
        return along-length, cross, (self.start[0]+offset*c, self.start[1]+offset*s)

    def lookahead(self, xy):
        offset, _, _ = self.projection(xy)
        length = math.dist(self.start, self.end)
        along = min(length, max(0., length+offset) + .45)
        return (self.start[0]+along*math.cos(self.yaw), self.start[1]+along*math.sin(self.yaw))


@dataclass(frozen=True)
class Demand:
    direction: int = 0
    speed: int = 0
    fifth: float = 0.


class Follower:
    def __init__(self, route):
        self.planned_route = tuple(route)
        self.route = self.planned_route
        self.index = 0
        self.phase = 'idle'
        self.entry = []

    def start(self, xy):
        plan = self.planned_route
        points = [plan[0].start] + [leg.end for leg in plan]
        waypoint = min(range(len(points)), key=lambda i: math.dist(xy, points[i]))
        before = plan[:waypoint]
        after = plan[waypoint:]
        backward_m = math.fsum(math.dist(s.start, s.end) for s in before)
        forward_m = math.fsum(math.dist(s.start, s.end) for s in after)
        reverse = backward_m > forward_m + 1e-9
        self.route = after
        if reverse:
            self.route = tuple(Segment(s.end, s.start, s.kind) for s in reversed(before))
        self.index = 0
        first = self.route[0]
        tolerance = min(.20, .40*math.dist(first.start, first.end))
        self.entry = [Segment(xy, first.start, 'entry')] if math.dist(xy, first.start) > tolerance else []
        self.phase = 'align'
        return waypoint, reverse

    @property
    def current(self):
        return self.entry[-1] if self.entry else self.route[self.index]

    def update(self, xy, yaw):
        if self.phase not in ('align', 'track'):
            return Demand()
        leg = self.current
        length = math.dist(leg.start, leg.end)
        offset, cross, _ = leg.projection(xy)
        distance = math.dist(xy, leg.end)
        tolerance = min(.20, .40*length)
        # Transfers around an island must still reach their waypoint. Main passes
        # can finish across their end line even with normal lateral drift.
        passed = leg.kind == 'work' and offset >= 0 and abs(cross) <= .40
        if leg.kind == 'work' and offset >= 0 and not passed:
            raise ValueError('船已越过本趟终点且偏离超过半个航线间距，已停止巡游')
        if distance <= tolerance or passed:
            if self.entry:
                self.entry.pop()
            else:
                self.index += 1
            self.phase = 'done' if self.index == len(self.route) else 'align'
            return Demand()

        aim = leg.lookahead(xy)
        bearing = math.atan2(aim[1]-xy[1], aim[0]-xy[0])
        error = math.degrees(wrap(bearing-yaw))
        turning = abs(error) > (10. if self.phase == 'align' else 20.)
        self.phase = 'align' if turning else 'track'
        if turning:
            return Demand(3 if error > 0 else 4, 15)
        return Demand(1, 14 if distance < .35 else 18)

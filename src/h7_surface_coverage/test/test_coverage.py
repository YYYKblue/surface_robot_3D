import math

import numpy as np
from PIL import Image
import pytest
import yaml

from h7_surface_coverage.planner import load_plan
from h7_surface_coverage.route import Demand, Follower, Segment


def test_lookahead_tolerates_drift_and_turns_without_side_thrust():
    f = Follower([Segment((0., 0.), (3., 0.), 'work')])
    f.start((0., 0.))
    assert f.update((.2, .02), 0.) == Demand(1, 18)
    assert f.update((.4, .10), 0.) == Demand(1, 18)
    assert f.update((.6, .35), 0.) == Demand(4, 15)
    assert f.update((.6, .35), -.60) == Demand(1, 18)
    assert f.update((3.02, .32), 0.) == Demand()
    assert f.phase == 'done'


def test_exit_across_lane_or_halt_when_well_off_course():
    f = Follower([Segment((0., 0.), (4., 0.), 'work'), Segment((4., 0.), (4., .8), 'link'),
                  Segment((4., .8), (0., .8), 'work')])
    f.start((0., 0.))
    assert f.update((3.86, .06), 0.) == Demand()
    assert f.index == 1
    assert f.update((3.86, .06), 0.) == Demand(3, 15)
    assert f.update((4., .30), math.pi/2) == Demand(1, 18)
    assert f.update((4., .68), math.pi/2) == Demand()
    assert f.update((4., .68), math.pi/2) == Demand(3, 15)
    f.start((0., 0.))
    with pytest.raises(ValueError, match='越过'):
        f.update((4.01, .70), 0.)


@pytest.mark.parametrize('yaw, expected', [(0., Demand(1, 18)), (math.pi/2, Demand(4, 15))])
def test_stationary_drive_or_turn_continues_and_can_finish(monkeypatch, yaw, expected):
    import time
    leg = Segment((0., 0.), (2., 0.), 'work')
    f = Follower([leg])
    f.start(leg.start)
    for elapsed in (0., 4., 12., 60.):
        monkeypatch.setattr(time, 'monotonic', lambda: elapsed)
        assert f.update(leg.start, yaw) == expected
        assert f.current == leg
    assert f.update((.6, 0.), 0.) == Demand(1, 18)
    assert f.update(leg.end, 0.) == Demand()
    assert f.phase == 'done'


def test_rotated_map_island_and_stable_route(tmp_path):
    cells = np.zeros((140,230),dtype=np.uint8)
    cells[4:-4,4:-4] = 255
    cells[48:90,98:127] = 0
    Image.fromarray(np.flipud(cells)).save(tmp_path/'map.pgm')
    meta = dict(origin=[10.,-7.,.4],resolution=.05)
    (tmp_path/'map.yaml').write_text(yaml.safe_dump(meta))
    # Rotated map; the track points lie in the western inlet.
    (tmp_path/'trajectory.pcd').write_text(
        'FIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nPOINTS 3\nDATA ascii\n'
        '11 -5 0\n11.1 -4.8 0\n11.3 -4.6 0\n')
    grid,route,source = load_plan(tmp_path,heading_deg=math.degrees(.4))
    assert source=='enclosed'
    assert all(a.end==b.start for a,b in zip(route,route[1:]))
    work = [leg for leg in route if leg.kind=='work']
    assert len(work)>8
    rows = {grid.pixel(leg.start)[1] for leg in work}
    assert np.diff(sorted(rows))*grid.pitch == pytest.approx(.8)
    assert all(grid.visible(grid.pixel(s.start),grid.pixel(s.end)) for s in route)
    # The island splits transects. Ends turn inside each source interval.
    assert len(rows)<len(work)
    for row in rows:
        edges=np.diff(np.r_[False,grid.mask[row],False].astype(int))
        expected = set()
        for l, h in zip(np.flatnonzero(edges==1), np.flatnonzero(edges==-1)):
            trim = min(7, (h-1-l)//4)
            if (h-1-l-2*trim)*grid.pitch >= .45:
                expected.add((l+trim, h-1-trim))
        found={tuple(sorted((grid.pixel(leg.start)[0],grid.pixel(leg.end)[0])))
               for leg in work if grid.pixel(leg.start)[1]==row}
        assert found==expected
    assert route==load_plan(tmp_path,heading_deg=math.degrees(.4))[1]


def test_small_enclosed_pool_keeps_water_cells_adjacent_to_bank(tmp_path):
    cells = np.zeros((14, 24), dtype=np.uint8)
    cells[2:-2, 2:-2] = 255
    Image.fromarray(np.flipud(cells)).save(tmp_path/'map.pgm')
    (tmp_path/'map.yaml').write_text(yaml.safe_dump(dict(origin=[0., 0., 0.], resolution=.05)))
    (tmp_path/'trajectory.pcd').write_text(
        'FIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nPOINTS 2\nDATA ascii\n'
        '0.25 0.25 0\n0.75 0.25 0\n')
    grid, route, source = load_plan(tmp_path, heading_deg=0.)
    assert source == 'enclosed'
    assert grid.mask.sum() == (cells == 255).sum()
    assert route and all(grid.visible(grid.pixel(s.start), grid.pixel(s.end)) for s in route)

    # Starting outside the map must not reject entry or block the transition
    # onto the planned pass. Exercise the same entry call as the ROS service.
    from types import SimpleNamespace
    from h7_surface_coverage.node import CoverageNode
    node = CoverageNode.__new__(CoverageNode)
    node.follower = Follower(route)
    node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=100))
    start = (route[0].start[0], -0.5)
    node.pose = (start, math.pi/2, 100)
    assert not grid.contains(grid.pixel(start))
    xy, yaw = node.start_pose()
    node.follower.start(xy)
    entry = node.follower.current
    assert entry.kind == 'entry' and entry.start == start and entry.end == node.follower.route[0].start
    assert node.follower.update(start, entry.yaw).direction == 1
    assert node.follower.update(entry.end, entry.yaw) == Demand()
    assert node.follower.current is node.follower.route[0]


def test_cancel_and_retry_while_old_acquire_is_pending():
    import asyncio
    from types import SimpleNamespace
    from unittest.mock import Mock

    from h7_surface_coverage.node import CoverageNode
    from interfaces.srv import AcquireControl
    from std_srvs.srv import Trigger

    async def run():
        node = CoverageNode.__new__(CoverageNode)
        node.follower = Follower([Segment((0., 0.), (1., 0.), 'work')])
        node.paired = None
        node.pending, node.token, node.live, node.owner = None, '', True, 'fixture'
        node.pose = ((0., 0.), 0., 100)
        node.publish_path, node.get_logger = Mock(), Mock()
        node.tick, node.publish_status = Mock(), Mock()
        node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=100))
        node.acquire, node.release, node.hardware = Mock(), Mock(), Mock()
        old, new = (asyncio.get_running_loop().create_future() for _ in range(2))
        node.acquire.call_async.side_effect = [old, new]
        first = asyncio.create_task(node.start(None, Trigger.Response()))
        await asyncio.sleep(0)
        assert node.cancel(None, Trigger.Response()).success
        second = asyncio.create_task(node.start(None, Trigger.Response()))
        await asyncio.sleep(0)
        node.pose = ((1., 0.), 0., 100)
        new.set_result(AcquireControl.Response(success=True, token='new', epoch=1))
        response = await second
        assert response.success and '反向' in response.message
        assert node.follower.current.start == (1., 0.)
        old.set_result(AcquireControl.Response(success=True, token='old', epoch=1))
        assert not (await first).success
        assert node.token == 'new' and node.follower.phase == 'align'
        assert node.release.call_async.call_args.args[0].token == 'old'
        assert node.cancel(None, Trigger.Response()).success
        stop = node.hardware.publish.call_args.args[0]
        assert stop.token == 'new' and not stop.direction and not stop.speed_percent
        assert node.release.call_async.call_args.args[0].token == 'new'

    asyncio.run(run())


@pytest.mark.parametrize('xy, point, reverse, needs_entry', [
    ((0., 0.), 0, False, False), ((0., .8), 3, True, False), ((.15, .8), 3, True, False),
    ((4., 0.), 1, False, False), ((4., .8), 2, True, False),
    ((3., .3), 1, False, True), ((3., .55), 2, True, True)])
def test_longer_side_from_nearest_waypoint_on_every_start(xy, point, reverse, needs_entry):
    plan = (Segment((0., 0.), (4., 0.), 'work'), Segment((4., 0.), (4., .8), 'link'),
            Segment((4., .8), (0., .8), 'work'))
    f = Follower(plan)
    f.start(plan[-1].end)
    assert f.start(xy) == (point, reverse)
    expected = tuple(Segment(s.end, s.start, s.kind) for s in reversed(plan[:point])) if reverse else plan[point:]
    assert f.route == expected and f.index == 0 and f.planned_route == plan
    assert bool(f.entry) == needs_entry
    assert f.update(xy, math.pi/2).speed > 0
    if needs_entry:
        assert f.current == Segment(xy, expected[0].start, 'entry')
        f.update(f.current.end, f.current.yaw)
    for index, leg in enumerate(expected):
        assert f.current == leg and f.index == index
        f.update(leg.end, leg.yaw)
    assert f.phase == 'done'


def test_distance_uses_meters_and_equal_lengths_prefer_forward():
    plan = [Segment((0., 0.), (3., 0.), 'work'), Segment((3., 0.), (3., 1.), 'link'),
            Segment((3., 1.), (2., 1.), 'work')]
    f = Follower(plan)
    assert f.start((3., 0.)) == (1, True)
    assert len(f.route) == 1
    f = Follower([plan[0], Segment((3., 0.), (3., 3.), 'work')])
    assert f.start((3., 0.)) == (1, False)

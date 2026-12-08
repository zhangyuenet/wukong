# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""Exploring: fly only the part of a route seen free, facing the way the drone goes."""

import math

import numpy as np
import pytest
from wukong_flight.skills import GoTo, TakePhoto
from wukong_mission.explore import (back_along, ExploreConfig, legs_facing_ahead, reach,
                                    seen_slope_deg, sloped, Stop, stops_of, too_steep)
from wukong_perception.voxels import Ball, VoxelMap

CAM = (0.0, 0.0, 5.0)


def _seen_north(wall_north=None, depth=18.5):
    """Return a map after one frame looking north from CAM, ending on a wall or nothing."""
    m = VoxelMap((0.0, 0.0))
    # Known round the drone, as above the takeoff point (the operator's open
    # column): a level camera cannot see its own surroundings. 飞机周围已知，如同
    # 起飞点上方操作员确认的竖直通道：水平的相机看不到自己周围。
    m.assume_free(Ball(CAM, 3.0))
    a = np.radians(np.linspace(-40, 40, 81))
    yaw, pitch = np.meshgrid(a, a)
    d = np.column_stack([np.cos(pitch.ravel()) * np.cos(yaw.ravel()),
                         np.cos(pitch.ravel()) * np.sin(yaw.ravel()), np.sin(pitch.ravel())])
    if wall_north is None:
        m.add_rays(CAM, np.asarray(CAM) + depth * d, np.zeros(len(d), bool))
    else:
        t = (wall_north - CAM[0]) / d[:, 0]
        m.add_rays(CAM, np.asarray(CAM) + t[:, None] * d, np.ones(len(d), bool))
    return m


def test_a_route_seen_free_all_the_way_is_flown_whole():
    m = _seen_north()
    route = [(4.0, 0.0, 5.0), (7.0, 0.0, 5.0)]          # within a 10 m depth range
    assert reach(m, CAM, route) == (route, True)


def test_a_route_into_a_wall_stops_short_of_it():
    cfg = ExploreConfig(radius=1.5, stop_short=1.0)
    m = _seen_north(wall_north=9.0)
    part, whole = reach(m, CAM, [(14.0, 0.0, 5.0)], cfg)
    assert not whole and len(part) == 1
    # The sphere touches the wall 1.5 m short of it; 1 m before that. 球体在墙前 1.5 米处碰到墙。
    assert part[0][0] == pytest.approx(9.0 - 1.5 - 1.0, abs=0.4)
    assert part[0][1:] == (0.0, 5.0)


def test_the_unseen_leg_of_a_route_waits_for_a_look():
    m = _seen_north()
    part, whole = reach(m, CAM, [(6.0, 0.0, 5.0), (6.0, 12.0, 5.0)])   # then off to the east
    assert not whole
    assert part[0] == (6.0, 0.0, 5.0)
    assert len(part) in (1, 2)                     # perhaps a little way east, inside the cone


def test_nothing_to_fly_when_the_way_is_unseen_at_once():
    m = _seen_north()
    assert reach(m, CAM, [(0.0, -10.0, 5.0)]) == ([], False)      # due west, never looked at


def test_each_leg_is_flown_facing_ahead_after_turning_on_the_spot():
    legs = legs_facing_ahead(CAM, 0.0, [(6.0, 0.0, 5.0), (6.0, 8.0, 5.0)], face=(12.0, 8.0))
    assert all(isinstance(g, GoTo) for g in legs)
    north, turn, east, face = legs
    assert (north.north, north.east) == (6.0, 0.0) and north.look_at[1] == 0.0  # no turn first
    assert (turn.north, turn.east) == (6.0, 0.0)                               # on the spot
    assert turn.look_at[0] == pytest.approx(6.0) and turn.look_at[1] > 6.0     # now east
    assert (east.north, east.east) == (6.0, 8.0) and east.look_at[1] > 8.0
    assert (face.north, face.east, face.look_at) == (6.0, 8.0, (12.0, 8.0))


def test_a_climb_keeps_the_heading():
    legs = legs_facing_ahead(CAM, math.pi / 2, [(0.0, 0.0, 9.0)])
    assert legs == [GoTo(0.0, 0.0, 9.0)]


def test_the_way_back_is_the_trail_in_reverse_without_needless_stops():
    trail = [(0.0, 0.0, 6.0), (3.0, 0.0, 6.0), (6.0, 0.0, 6.0), (6.0, 4.0, 6.0), (9.0, 4.0, 5.0)]
    back = [(6.0, 4.0, 6.0), (6.0, 0.0, 6.0), (0.0, 0.0, 6.0)]
    assert back_along(trail, (9.0, 4.0, 5.0)) == back
    # From somewhere past the end of the trail, first back to its last point.
    assert back_along(trail[:3], (8.0, 0.0, 6.0)) == [(0.0, 0.0, 6.0)]
    assert back_along(trail[:3], (8.0, 1.0, 6.0)) == [(6.0, 0.0, 6.0), (0.0, 0.0, 6.0)]


def test_the_way_back_straightens_a_leg_only_where_the_straight_leg_passes_the_check():
    trail = [(0.0, 0.0, 6.0), (3.0, 0.0, 6.0), (6.0, 0.0, 6.0)]
    # The check finds the straight leg from (6, 0) home at fault, not its two halves.
    back = back_along(trail, (6.0, 0.0, 6.0), lambda a, b: not (a[0] == 6.0 and b[0] == 0.0))
    assert back == [(3.0, 0.0, 6.0), (0.0, 0.0, 6.0)]
    assert back_along(trail, (6.0, 0.0, 6.0), lambda a, b: True) == [(0.0, 0.0, 6.0)]


def test_a_climb_can_be_checked_further_with_a_flat_body_than_a_ball():
    """With the real camera (29 deg up, 10 m) the top of a 1.5 m ball stays out of view."""
    from wukong_perception.voxels import VoxelConfig
    m = VoxelMap((0.0, 0.0), VoxelConfig(no_return_free=10.0))
    # The camera sees the sides of the 1.5 m body only from ~2 m ahead: up to
    # there the surroundings must already be known (~3.5 m round, e.g. the
    # operator's open column). 相机要到前方约 2 米处才看得到 1.5 米机体的两侧：在那之前
    # 周围必须已知（约 3.5 米，例如操作员确认的竖直通道）。
    m.assume_free(Ball(CAM, 3.5))
    h = np.radians(np.linspace(-36.5, 36.5, 74))
    v = np.radians(np.linspace(-29.0, 29.0, 59))
    yaw, pitch = np.meshgrid(h, v)
    d = np.column_stack([np.cos(pitch.ravel()) * np.cos(yaw.ravel()),
                         np.cos(pitch.ravel()) * np.sin(yaw.ravel()), np.sin(pitch.ravel())])
    m.add_rays(CAM, np.asarray(CAM) + 10.0 * d, np.zeros(len(d), bool))
    up = math.radians(20.0)
    route = [(12.0 * math.cos(up), 0.0, 5.0 + 12.0 * math.sin(up))]

    def gained(cfg):
        part, _ = reach(m, CAM, route, cfg)
        return math.dist(CAM, part[-1]) if part else 0.0
    flat = gained(ExploreConfig())
    ball = gained(ExploreConfig(half_height=1.5))
    # From a hover the flat body still gets only ~2 m: the top of what it sweeps
    # 3-4 m ahead is above the view from here. Climbs must be seen from further
    # back along the same line, i.e. while flying (depth frames along the leg).
    # 从悬停开始，扁圆柱也只能前进约 2 米：前方 3-4 米处扫过空间的顶部在这里看不到。
    # 爬升要从同一条线更靠后的地方看到，也就是边飞边看（沿途的深度帧）。
    assert flat >= 1.5 and ball == 0.0, (flat, ball)


def test_a_photo_plan_becomes_its_viewpoints_with_their_photos():
    plan = [GoTo(5.0, 0.0, 6.0), GoTo(8.0, 1.0, 6.0, look_at=(12.0, 1.0)), TakePhoto('a'),
            TakePhoto('b'), GoTo(8.0, 4.0, 6.0, look_at=(12.0, 4.0)), TakePhoto('c'),
            GoTo(0.0, 0.0, 6.0)]                                         # the way home
    assert stops_of(plan) == [
        Stop((8.0, 1.0, 6.0), (12.0, 1.0), (TakePhoto('a'), TakePhoto('b')), 'a'),
        Stop((8.0, 4.0, 6.0), (12.0, 4.0), (TakePhoto('c'),), 'c')]


def _slope(a, b):
    return math.degrees(math.atan2(abs(b[2] - a[2]), math.dist(a[:2], b[:2])))


def _all_clear(a, b):
    return True


def test_too_steep_is_more_than_twenty_degrees_up_or_down():
    assert not too_steep((0.0, 0.0, 5.0), (10.0, 0.0, 8.6))            # 19.8 deg
    assert too_steep((0.0, 0.0, 5.0), (10.0, 0.0, 8.7))
    assert too_steep((0.0, 0.0, 9.0), (0.0, 0.0, 5.0))
    # A slope at the limit, cut and rounded to the centimetre: 20.03 deg, 2 mm over.
    assert not too_steep((-4.2, -5.4, 9.3), (-0.6, -5.4, 10.6125))


def _nowhere(a, b):
    return False


def _in_column(a, b):
    """Both ends within a metre of the takeoff point, above it."""
    return all(math.hypot(p[0], p[1]) < 1.0 for p in (a, b))


def _legs(start, route):
    return list(zip([start] + route, route))


def test_straight_up_becomes_a_climb_along_the_next_leg():
    start, route = (0.0, 0.0, 5.0), [(0.0, 0.0, 9.0), (20.0, 0.0, 9.0)]
    out = sloped(start, route, _all_clear, _nowhere)
    assert out[-1] == (20.0, 0.0, 9.0)
    assert all(_slope(a, b) <= 20.0 + 1e-6 for a, b in _legs(start, out))
    run = 4.0 / math.tan(math.radians(20))
    assert out[0][2] == 9.0 and out[0][0] == pytest.approx(run, abs=0.3)


def test_straight_down_becomes_a_descent_along_the_leg_before():
    start = (0.0, 0.0, 11.0)
    route = [(20.0, 0.0, 11.0), (20.0, 0.0, 4.5)]                      # over a roof, then down
    out = sloped(start, route, _all_clear, _nowhere)
    assert out[-1] == (20.0, 0.0, 4.5)
    assert all(_slope(a, b) <= 20.0 + 1e-6 for a, b in _legs(start, out))
    assert sum(math.dist(a, b) for a, b in _legs(start, out)) < 22.0    # no detour


def test_a_steep_climb_backs_off_first():
    """6.5 m up needs 17.9 m of run; with 10 m to the goal, the drone first backs away."""
    start = (0.0, 0.0, 4.5)
    out = sloped(start, [(10.0, 0.0, 11.0)], _all_clear, _nowhere)
    assert out[-1] == (10.0, 0.0, 11.0) and out[0][0] < -7.0 and out[0][2] == 4.5
    assert all(_slope(a, b) <= 20.0 + 1e-6 for a, b in _legs(start, out))


def test_no_slope_without_room_for_it_except_straight_up_in_the_open_column():
    def walled_in(a, b):                        # 2 m behind, 12 m ahead, 2 m either side
        return all(-2.0 <= p[0] <= 12.0 and abs(p[1]) <= 2.0 for p in (a, b))
    assert sloped((0.0, 0.0, 4.5), [(10.0, 0.0, 11.0)], walled_in, _nowhere) is None
    in_column = sloped((0.0, 0.0, 4.5), [(0.0, 0.0, 11.0), (10.0, 0.0, 11.0)], walled_in,
                       _in_column)
    assert in_column == [(0.0, 0.0, 11.0), (10.0, 0.0, 11.0)]


def test_with_no_room_for_a_slope_it_says_each_way_tried_and_its_first_bad_leg():
    def walled_in(a, b):                        # 2 m behind, 12 m ahead, 2 m either side
        return all(-2.0 <= p[0] <= 12.0 and abs(p[1]) <= 2.0 for p in (a, b))
    why = []
    assert sloped((0.0, 0.0, 4.5), [(10.0, 0.0, 11.0)], walled_in, _nowhere, why=why) is None
    kind, a, b, need = why[0]
    assert (kind, a, b) == ('leg', (0.0, 0.0, 4.5), (10.0, 0.0, 11.0))
    assert need == pytest.approx(6.5 / math.tan(math.radians(20.0)))
    names = [w[0] for w in why[1:]]
    assert names[:2] == ['back off', 'overshoot']
    assert 'climb heading north' in names and 'climb heading southwest' in names
    assert all(w[3] == 'blocked' for w in why[1:])         # every way leaves the walls
    clear = []
    assert sloped((0.0, 0.0, 4.5), [(10.0, 0.0, 11.0)], _all_clear, _nowhere, why=clear)
    assert clear == []                                     # a slope found: nothing to say


def test_the_steepest_slope_is_lower_with_a_shorter_depth_range():
    assert seen_slope_deg(18.5) == 20.0
    assert seen_slope_deg(10.0) == pytest.approx(18.1, abs=0.05)
    assert seen_slope_deg(8.0) < seen_slope_deg(10.0)
    assert ExploreConfig(depth_range=10.0).max_slope_deg == seen_slope_deg(10.0)


def test_with_too_short_a_depth_range_only_level_and_the_column_remain():
    """Under 3.4 m the camera sees no slope in time: no climb or descent outside the column."""
    assert seen_slope_deg(3.0) == 0.0 and seen_slope_deg(0.5) == 0.0
    flat = ExploreConfig(depth_range=3.0).max_slope_deg
    assert flat == 0.0
    start, k = (0.0, 0.0, 5.0), {'lead_in': 3.5}
    assert sloped(start, [(20.0, 0.0, 9.0)], _all_clear, _nowhere, flat, **k) is None
    assert sloped(start, [(20.0, 0.0, 5.0)], _all_clear, _nowhere, flat, **k) == [
        (20.0, 0.0, 5.0)]
    up = [(0.0, 0.0, 9.0), (20.0, 0.0, 9.0)]
    assert sloped(start, up, _all_clear, _in_column, flat,
                  **k) == up


def _frame(m, body, heading, depth=10.0):
    """
    Add a depth frame in open air over flat ground: a ray a degree, as mapped in flight.

    The camera 0.26 m above the body, 72 by 56 deg; nothing within range but
    the ground. 空旷处平地上的一帧：每度一条射线，相机比机身高 0.26 米，视场 72 × 56 度，
    量程内只有地面。
    """
    cam = (body[0], body[1], body[2] + 0.26)
    yaw, pitch = np.meshgrid(heading + np.radians(np.arange(-36.0, 36.5)),
                             np.radians(np.arange(-28.0, 28.5)))
    d = np.column_stack([np.cos(pitch.ravel()) * np.cos(yaw.ravel()),
                         np.cos(pitch.ravel()) * np.sin(yaw.ravel()), np.sin(pitch.ravel())])
    with np.errstate(divide='ignore'):
        ground = np.where(d[:, 2] < 0, -cam[2] / d[:, 2], np.inf)
    hit = ground < depth
    m.add_rays(cam, np.asarray(cam) + np.where(hit, ground, depth)[:, None] * d, hit)


def _descend(slope_deg, level, h0=11.0, drop=6.5, depth=10.0):
    """Fly north level for level m from a hover, then down a slope as far as seen free."""
    from wukong_perception.voxels import VoxelConfig
    m = VoxelMap((0.0, 0.0), VoxelConfig(no_return_free=depth))
    for k in range(int(level) + 1):
        _frame(m, (-level + k, 0.0, h0), 0.0, depth)       # in flight, a frame a metre
    _frame(m, (0.0, 0.0, h0), 0.0, depth)                   # and a scan where it stops
    cur = (0.0, 0.0, h0)
    goal = (drop / math.tan(math.radians(slope_deg)), 0.0, h0 - drop)
    for _ in range(12):                                     # part seen free, look, again
        part, whole = reach(m, cur, [goal])
        if not part:
            break
        end = part[-1]
        for k in range(1, int(math.dist(cur, end)) + 1):
            _frame(m, tuple(c + (e - c) * k / math.dist(cur, end) for c, e in zip(cur, end)),
                   0.0, depth)
        _frame(m, end, 0.0, depth)
        cur = end
        if whole:
            break
    return h0 - cur[2]


def test_at_ten_metres_a_descent_needs_a_level_start_and_a_gentler_slope():
    """
    Behind a row the drone came down from above the ridge in open air: only as far as seen.

    What the body sweeps on a slope reaches 1.3 m below the path; under the
    start of the slope that is seen only from the level run before it. And
    with 10 m the camera sees it under the drone further on only if the slope
    is no steeper than seen_slope_deg. 联排背面，飞机在空旷处从屋脊上方下降，只能降到
    看到的地方。坡上机身扫过的空间比航线低 1.3 米；坡开始处的下方只能从前面那段平飞中看到。
    10 米量程下，坡度不超过 seen_slope_deg 时，相机才能在后面看到飞机下方的这部分。
    """
    gentle = seen_slope_deg(10.0)
    assert _descend(gentle, 3.5) == pytest.approx(6.5, abs=0.01)
    assert _descend(gentle, 0.0) == 0.0                     # from a hover: not at all
    assert _descend(20.0, 3.5) < 3.5                        # stops after ~3 m


def test_a_slope_not_seen_yet_starts_after_flying_level_straight_on():
    start, route = (0.0, 0.0, 11.0), [(30.0, 0.0, 4.5)]
    k = {'lead_in': 3.5}
    assert sloped(start, route, _all_clear, _nowhere, 18.1, **k) == [(3.5, 0.0, 11.0),
                                                                     (30.0, 0.0, 4.5)]
    # Came straight on: no need. Seen free already: none either. 直线飞过来的不需要；
    # 已确认为空的也不需要。
    assert sloped(start, route, _all_clear, _nowhere, 18.1, before=(-5.0, 0.0, 11.0),
                  **k) == route
    assert sloped(start, route, _all_clear, _nowhere, 18.1, seen=lambda a, b: True,
                  **k) == route
    # Came from the side: still needed. 从侧面过来的仍然需要。
    assert sloped(start, route, _all_clear, _nowhere, 18.1, before=(0.0, -5.0, 11.0),
                  **k)[0] == (3.5, 0.0, 11.0)
    assert sloped(start, [(30.0, 0.0, 11.0)], _all_clear, _nowhere, 18.1, **k) == [
        (30.0, 0.0, 11.0)]                                  # level: no slope to start


def test_a_climb_before_is_no_level_start_for_another_slope():
    """Up 1 m in 4 m after flying level, then on at another slope: that one starts level too."""
    start, k = (0.0, 0.0, 5.0), {'lead_in': 3.5, 'before': (-5.0, 0.0, 5.0)}
    route = [(4.0, 0.0, 6.0), (24.0, 0.0, 9.5)]
    assert sloped(start, route, _all_clear, _nowhere, 18.1, **k) == [
        (4.0, 0.0, 6.0), (7.5, 0.0, 6.0), (24.0, 0.0, 9.5)]
    # On at the same slope it is the same climb, begun level. 同一坡度继续爬升，是同一个坡。
    route = [(4.0, 0.0, 6.0), (20.0, 0.0, 10.0)]
    assert sloped(start, route, _all_clear, _nowhere, 18.1, **k) == route


def _finishes(call, seconds=2.0):
    """Return call()'s result, or fail if it is still running after seconds."""
    import threading
    out = {}
    t = threading.Thread(target=lambda: out.setdefault('r', call()), daemon=True)
    t.start()
    t.join(seconds)
    assert not t.is_alive(), 'still running'
    return out['r']


def test_a_level_start_longer_than_its_leg_does_not_grow_the_route_for_ever():
    """
    A decision in Gazebo that never returned (2026-12-07).

    Down 0.5 m in 2.75 m, with a 3.5 m level start to fly first: backed off,
    the level start then went past the slope's end, the leg after it pointed
    back, asked for a start of its own, and the route grew without end.
    """
    start, route = (11.18, -0.17, 8.72), [(10.87, -2.91, 8.22)]
    out = _finishes(lambda: sloped(start, route, _all_clear, _nowhere, 18.1, lead_in=3.5,
                                   seen=lambda a, b: False, before=(11.18, 2.57, 8.72)))
    assert out is not None and out[-1] == route[-1] and len(out) <= 4
    legs = list(zip([start] + out, out))
    assert all(abs(b[2] - a[2]) <= math.tan(math.radians(18.1)) * math.dist(a[:2], b[:2]) + 1e-2
               for a, b in legs)


def test_level_starts_always_end_inside_their_legs():
    rng = np.random.default_rng(3)
    for _ in range(300):
        start = tuple(rng.uniform((-5.0, -5.0, 3.0), (5.0, 5.0, 12.0)))
        route = [tuple(rng.uniform((-8.0, -8.0, 3.0), (8.0, 8.0, 12.0)))
                 for _ in range(rng.integers(1, 4))]
        before = tuple(rng.uniform((-8.0, -8.0, 3.0), (8.0, 8.0, 12.0)))
        out = _finishes(lambda: sloped(start, route, _all_clear, _nowhere, 18.1, lead_in=3.5,
                                       seen=lambda a, b: False, before=before))
        assert out is None or len(out) <= 4 * len(route) + 12, (start, route, before)


def test_a_descent_with_no_room_in_its_own_way_goes_down_along_the_row():
    """
    Behind a row, 9.2 m down to a station 1.7 m ahead.

    On past it is past the geofence, back off is into the house: along the row
    then, and back level. 在联排背面，要下降 9.2 米到前方 1.7 米处的站点：往前冲过头
    超出地理围栏，后退会进房子，于是沿联排方向下降，再平飞回来。
    """
    def clear(a, b):
        return all(22.0 <= p[0] <= 40.0 for p in (a, b))
    start, goal = (25.9, -0.2, 13.7), (27.6, -0.2, 4.5)
    for lead_in in (0.0, 3.5):
        out = sloped(start, [goal], clear, _nowhere, 18.1, lead_in=lead_in)
        assert out[-1] == goal
        legs = _legs(start, out)
        assert all(_slope(a, b) <= 18.1 + 0.01 for a, b in legs)
        down = next(j for j, (a, b) in enumerate(legs) if b[2] < a[2])
        a, b = legs[down]
        assert abs(b[1] - a[1]) > 25.0                      # along the row, east or west
        if lead_in:                                         # after flying straight on, level
            before = legs[down - 1][0]
            assert before[2] == a[2] == start[2] and math.dist(before, a) >= 3.5

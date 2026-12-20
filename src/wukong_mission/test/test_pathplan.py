# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""Paths and viewpoints around buildings of any shape; everything must pass check_plan."""

import math

import numpy as np
import pytest

from wukong_flight.skills import (Box, check_plan, Cylinder, GoTo, HeightField, Land, Limits,
                                  ReturnHome, Takeoff, TakePhoto)
from wukong_mission.gutter_task import crop_box
from wukong_mission.inspection import (_together, InspectionConfig, lengthened,
                                       plan_inspection, runs_into_taller, under_line)
from wukong_mission.pathplan import (AboveConfig, beside_viewpoints, CAMERA_ABOVE_BODY,
                                     choose_viewpoint, line_of_sight, Planner, points_shown,
                                     PointSight, shows_others, worth_it)
from wukong_perception.geometry import Eave, segments_for


def l_house():
    """Build a 6 m house (north 10..18, east -5..5) with a 3 m annex to its east (east 5..10)."""
    cells = {}
    for i in range(20, 36):
        for j in range(-10, 10):
            cells[(i, j)] = 6.0
    for i in range(20, 30):
        for j in range(10, 20):
            cells[(i, j)] = 3.0
    return HeightField((0.0, 0.0), 0.5, cells, 'house')


LIMITS = Limits(max_altitude=15, max_distance=45, max_skills=200, no_fly=(l_house(),))


def test_straight_when_clear():
    p = Planner(LIMITS)
    assert p.path((0, 0, 4), (5, -3, 4)) == [(5, -3, 4)]


def test_with_home_given_paths_keep_within_max_distance():
    """check_plan rejects anything further than max_distance from home; so must the planner."""
    lim = Limits(max_altitude=15, max_distance=25, max_skills=200, no_fly=(l_house(),))
    start, goal = (5.0, 0.0, 4.0), (24.0, 0.0, 4.0)          # south side to north side
    route = Planner(lim, home=(0.0, 0.0)).path(start, goal)
    assert route is not None
    assert all(math.hypot(n, e) <= 25.0 for n, e, _ in route)
    assert Planner(lim, home=(0.0, 0.0)).path(start, (24.0, 8.0, 4.0)) is None    # 25.3 m out
    assert Planner(lim).path(start, (24.0, 8.0, 4.0)) is not None                 # no home given


def test_what_blocks_a_segment_is_named_with_where():
    p = Planner(LIMITS, home=(0.0, 0.0))                   # margin 2 m round the house
    assert p.why_blocked((0.0, 0.0, 4.0), (5.0, 0.0, 4.0)) is None
    house = p.why_blocked((0.0, 0.0, 4.0), (14.0, 0.0, 4.0))
    assert house.startswith('house with its margin, at N ') and house.endswith('E 0.0 alt 4.0')
    north = float(house.split('at N ')[1].split()[0])
    assert 7.0 <= north <= 8.0                    # the house at 10 m, less the margin (grown)
    assert p.why_blocked((0.0, 0.0, 4.0), (0.0, 0.0, 16.0)) == 'above 15 m'
    assert p.why_blocked((0.0, 0.0, 4.0), (0.0, -50.0, 4.0)) == 'more than 45 m from home'
    for a, b in (((0.0, 0.0, 4.0), (14.0, 0.0, 4.0)), ((0.0, 0.0, 4.0), (0.0, 0.0, 16.0))):
        assert not p.segment_free(a, b)                    # the same test as segment_free


def test_goes_around_the_house_and_passes_the_check():
    p = Planner(LIMITS)
    start, goal = (5.0, 0.0, 4.0), (24.0, 0.0, 4.0)          # south side to north side
    route = p.path(start, goal)
    assert route is not None and route[-1] == goal and len(route) >= 2
    # There and back along the same route: the whole plan must pass the check.
    back = [GoTo(*q) for q in reversed([start] + route[:-1])]
    skills = [Takeoff(4.0), GoTo(*start)] + [GoTo(*q) for q in route] + back + [ReturnHome()]
    assert check_plan(skills, LIMITS).ok


def test_no_path_into_a_blocked_goal():
    assert Planner(LIMITS).path((0, 0, 4), (14, 0, 4)) is None      # inside the house


def test_line_of_sight_is_blocked_by_the_roof():
    hf = l_house()
    assert line_of_sight((5.0, 0.0, 5.0), (9.9, 0.0, 5.9), [hf])
    assert not line_of_sight((24.0, 0.0, 4.0), (9.9, 0.0, 5.9), [hf])    # through the house


def test_viewpoint_over_the_annex_is_raised():
    planner = Planner(LIMITS)
    # East edge of the main house above the annex roof: eave at 5.8 m, facing east.
    vp = choose_viewpoint(planner, (16.0, 5.0), 5.8, (0.0, 1.0), [l_house()])
    assert vp is not None
    assert vp[2] >= 3.0 + 2.0          # above the annex roof plus margin
    assert math.degrees(math.atan2(vp[2] + 0.26 - 5.85, math.dist(vp[:2], (16, 5)))) <= 16.0


def test_plan_inspection_photographs_and_comes_home():
    eave = Eave('south gutter', (10.0, -5.0), (10.0, 5.0), 5.8, 180.0)
    skills, targets, skipped = plan_inspection([eave], [l_house()], (4.0, 0.0, 6.4), (0.0, 0.0),
                                               LIMITS)
    assert not skipped and len(targets) == 4
    assert sum(isinstance(s, TakePhoto) for s in skills) == 4
    last = skills[-1]
    assert (last.north, last.east) == (0.0, 0.0)
    assert check_plan(skills + [ReturnHome()], LIMITS, initial=(4.0, 0.0, 6.4)).ok


def _stretch(targets, gutter):
    """(first, last) east coordinate photographed of a gutter running east-west."""
    ends = [p[1] for t in targets.values() if t.gutter == gutter for p in (t.start, t.end)]
    return min(ends), max(ends)


def test_lower_eave_is_photographed_on_past_its_end_at_a_taller_wall():
    # The annex's south eave, measured 1 m short of the main house's wall
    # (east 5), as when misaligned scans spread the wall over the annex roof.
    # 附属建筑南侧屋檐测得比主楼墙（东 5 米）短 1 米，如同扫描没对齐时高墙盖到了低屋面上。
    annex = Eave('lower south gutter', (10.0, 6.0), (10.0, 10.0), 2.8, 180.0)
    main = Eave('upper south gutter', (10.0, -5.0), (10.0, 5.0), 5.8, 180.0)
    assert runs_into_taller(annex, False, [l_house()])
    assert not runs_into_taller(annex, True, [l_house()])
    assert not runs_into_taller(main, False, [l_house()])
    assert not runs_into_taller(main, True, [l_house()])     # the annex is lower
    cfg = InspectionConfig()
    skills, targets, skipped = plan_inspection([annex, main], [l_house()], (4.0, 0.0, 6.4),
                                               (0.0, 0.0), LIMITS, cfg)
    assert not skipped
    lo, hi = _stretch(targets, 'lower south gutter')
    assert lo == pytest.approx(6.0 - cfg.wall_margin, abs=0.01)     # on up to the wall
    assert hi == pytest.approx(10.0 + cfg.end_margin, abs=0.01)
    lo, hi = _stretch(targets, 'upper south gutter')
    assert (lo, hi) == pytest.approx((-5.0 - cfg.end_margin, 5.0 + cfg.end_margin), abs=0.01)
    assert check_plan(skills + [ReturnHome()], LIMITS, initial=(4.0, 0.0, 6.4)).ok


def test_a_lower_eave_is_photographed_on_past_its_end_under_a_higher_roof_s_edge():
    """
    Between two wings, the recessed roof's eave ends where a wing's eave, 0.2 m higher, crosses.

    The owner's scene in Gazebo: the cross gable's eave in the front gap was
    measured short of the wing's eave line, and the leaves at its end, half under
    the wing's edge, were not in the photo.
    """
    gap = Eave('short upper northeast gutter', (10.0, -2.0), (10.0, -0.4), 6.0, 0.0)
    wing = Eave('short upper northwest gutter', (10.0, 0.0), (12.0, 0.0), 6.2, 270.0)
    other = Eave('short upper southeast gutter', (10.0, -2.5), (12.0, -2.5), 6.05, 90.0)
    assert under_line(gap, True, [gap, wing, other]) == pytest.approx(0.4)   # the wing's line
    assert under_line(gap, False, [gap, wing, other]) is None   # that wing not 0.1 m higher
    assert under_line(wing, False, [gap, wing, other]) is None  # the wing is the higher one
    far = Eave('upper northwest gutter', (13.0, 0.0), (15.0, 0.0), 6.2, 270.0)
    assert under_line(gap, True, [gap, far]) is None            # its line, not the eave
    along = Eave('upper north gutter', (10.0, 0.5), (10.0, 3.0), 6.2, 0.0)
    assert under_line(gap, True, [gap, along]) is None          # the same way: no corner
    corner = Eave('upper east gutter', (10.0, 0.0), (6.0, 0.0), 6.2, 90.0)
    assert under_line(gap, True, [gap, corner]) is None         # faces away: a corner outside
    # Photographed under_margin past the higher eave's line; wall_margin at the annex's
    # taller wall.
    # The L house's annex eave (2.8 m) meets a higher roof's west eave (3.0 m) at its east end.
    annex = Eave('lower south gutter', (10.0, 6.0), (10.0, 10.0), 2.8, 180.0)
    side = Eave('lower west gutter', (10.3, 10.3), (15.0, 10.3), 3.0, 270.0)
    cfg = InspectionConfig()
    _, targets, _ = plan_inspection([annex, side], [l_house()], (4.0, 0.0, 6.4), (0.0, 0.0),
                                    LIMITS, cfg)
    lo, hi = _stretch(targets, 'lower south gutter')
    assert lo == pytest.approx(6.0 - cfg.wall_margin, abs=0.01)     # the taller wall, as before
    assert under_line(annex, True, [annex, side]) == pytest.approx(0.3)
    assert hi == pytest.approx(10.3 + cfg.under_margin, abs=0.01)   # under the higher edge
    # Under a higher edge at both ends, 1.5 m apart as measured (the owner's front gap,
    # 1.84 m between the wings' eaves, their edges spread over the gap), the eave
    # between them stays one segment.
    lo_wing = Eave('wing south gutter', (8.0, -1.75), (12.0, -1.75), 6.2, 90.0)
    hi_wing = Eave('wing north gutter', (8.0, -0.25), (12.0, -0.25), 6.2, 270.0)
    gap = Eave('gap east gutter', (10.0, -1.65), (10.0, -0.35), 6.0, 0.0)
    assert under_line(gap, False, [gap, lo_wing, hi_wing]) == pytest.approx(0.1)
    assert under_line(gap, True, [gap, lo_wing, hi_wing]) == pytest.approx(0.1)
    _, targets, skipped = plan_inspection([gap, lo_wing, hi_wing], [l_house()],
                                          (4.0, 0.0, 6.4), (0.0, 0.0), LIMITS, cfg)
    ends = [(t.start, t.end, t.segments) for t in list(targets.values()) + skipped
            if t.gutter == 'gap east gutter']
    assert [n for _, _, n in ends] == [1]
    (a, b, _), = ends
    assert sorted((a[1], b[1])) == pytest.approx(
        [-1.75 - cfg.under_margin, -0.25 + cfg.under_margin], abs=0.01)


def test_a_rising_roof_is_not_a_taller_wall():
    # A steep roof (45 deg) climbing from the eave, each cell as high as its
    # top edge (max-pooled), as past an end measured short; that is no wall.
    # 从屋檐升起的陡屋面（45 度，每格取其高边的高度，与最大值降采样一样），不是墙。
    cells = {(i, j): 2.8 + 0.5 * (i - 19) for i in range(20, 30) for j in range(0, 20)}
    roof = HeightField((0.0, 0.0), 0.5, cells, 'roof')
    eave = Eave('south gutter', (10.0, 2.0), (10.0, 8.0), 2.8, 180.0)
    assert not runs_into_taller(eave, False, [roof])
    assert not runs_into_taller(eave, True, [roof])


def _disc(n, e, radius, z, step=0.1):
    """Points filling a level disc, as a spruce's whorl of branches."""
    return [(n + i * step, e + j * step, z)
            for i in range(-int(radius / step), int(radius / step) + 1)
            for j in range(-int(radius / step), int(radius / step) + 1)
            if math.hypot(i * step, j * step) <= radius]


def test_the_points_seen_hide_only_where_they_are():
    # Two whorls of branches, 5 and 8 m up, 2 m round a trunk at (10, 0).
    pts = np.array(_disc(10.0, 0.0, 2.0, 5.0) + _disc(10.0, 0.0, 2.0, 8.0)
                   + [(10.0, 0.0, 0.2 * k) for k in range(50)])
    sight = PointSight(pts)
    between = ((4.0, 0.5, 6.5), (16.0, 0.5, 6.5))        # level, between the whorls
    assert sight.clear(*between)
    assert not sight.clear((4.0, 0.5, 5.0), (16.0, 0.5, 5.0))     # through the lower whorl
    assert not sight.clear((4.0, 0.0, 6.5), (16.0, 0.0, 6.5))     # through the trunk
    assert sight.clear((4.0, 5.0, 2.0), (16.0, 5.0, 2.0))         # nothing seen there
    # A height map stands the crown from the ground to its top: no way under.
    cells = {(int(n // 0.5), int(e // 0.5)): 8.0 for n, e, _ in pts}
    assert not line_of_sight(*between, [HeightField((0.0, 0.0), 0.5, cells, 'crown')])


def _house_and_crown(margin=3.0):
    """Return a 6 m house (north 10..18, east -5..5) and a crown 1.5 m round (6, -4.5)."""
    house = HeightField((0.0, 0.0), 0.5, {(i, j): 6.0 for i in range(20, 36)
                                          for j in range(-10, 10)}, 'house')
    crown = HeightField((0.0, 0.0), 0.5, {(i, j): 8.0 for i in range(9, 15)
                                          for j in range(-12, -6)
                                          if math.hypot(i * 0.5 + 0.25 - 6.0,
                                                        j * 0.5 + 0.25 + 4.5) <= 1.5},
                        'crown', margin)
    return house, crown


def test_an_eave_end_behind_a_crown_is_photographed_from_further_along():
    house, crown = _house_and_crown()
    lim = Limits(max_altitude=15, max_distance=45, max_skills=200, no_fly=(house, crown))
    eave = Eave('south gutter', (10.0, -5.0), (10.0, 5.0), 5.8, 180.0)
    cfg = InspectionConfig()
    pts = np.array(_disc(6.0, -4.5, 1.5, 4.0) + _disc(6.0, -4.5, 1.2, 6.0)
                   + [(n, e, 6.0) for n in np.arange(10.0, 18.0, 0.2)
                      for e in np.arange(-5.0, 5.0, 0.2)])
    # The crown's margin covers every viewpoint in front of the west end.
    _, _, before = plan_inspection([eave], [house, crown], (4.0, 4.0, 6.4), (0.0, 0.0), lim, cfg)
    assert [s.label for s in before] == ['south gutter segment 1 of 4']
    skills, targets, skipped = plan_inspection([eave], [house, crown], (4.0, 4.0, 6.4),
                                               (0.0, 0.0), lim, cfg, points=PointSight(pts))
    assert not skipped and len(targets) == 4
    west = targets['south gutter segment 1 of 4']
    assert west.start[1] == pytest.approx(-5.0 - cfg.end_margin, abs=0.01)
    n, e, _ = west.viewpoint
    assert e > west.end[1] + 1.5                       # further along, to the east
    assert math.hypot(n - 6.0, e + 4.5) >= 1.5 + 3.0   # clear of the crown's margin
    photo = [s for s in skills if isinstance(s, GoTo) and s.look_at is not None]
    assert any(s.look_at == (10.0, round((west.start[1] + west.end[1]) / 2, 2)) for s in photo)
    assert check_plan(skills + [ReturnHome()], lim, initial=(4.0, 4.0, 6.4)).ok
    # Only where the space round it was seen free: east of 0.5 m, never looked at.
    _, near, _ = plan_inspection([eave], [house, crown], (4.0, 4.0, 6.4), (0.0, 0.0), lim, cfg,
                                 points=PointSight(pts), seen_free=lambda p: p[1] < 0.5)
    assert near['south gutter segment 1 of 4'].viewpoint[1] < 0.5
    _, _, unseen = plan_inspection([eave], [house, crown], (4.0, 4.0, 6.4), (0.0, 0.0), lim, cfg,
                                   points=PointSight(pts), seen_free=lambda p: False)
    assert [s.label for s in unseen] == ['south gutter segment 1 of 4']
    # With branches seen all along in front of it, from 0 to 8 m up, every
    # view from further along is hidden too: given up, as before.
    screen = [(n, e, z) for n in np.arange(8.0, 9.7, 0.2) for e in np.arange(-6.0, -1.0, 0.2)
              for z in np.arange(0.0, 8.0, 0.2)]
    _, _, hidden = plan_inspection([eave], [house, crown], (4.0, 4.0, 6.4), (0.0, 0.0), lim, cfg,
                                   points=PointSight(np.vstack([pts, screen])))
    assert [s.label for s in hidden] == ['south gutter segment 1 of 4']


def test_what_stands_against_the_gutter_hides_it():
    """A conifer against the eave, 0.9 m taller than it: no photo from the side behind it."""
    roof = [(n, e, 5.6 + 0.5 * (n - 10.0)) for n in np.arange(10.0, 14.0, 0.1)
            for e in np.arange(-5.0, 5.0, 0.1)]
    conifer = [(9.75 + 0.45 * math.cos(b), -1.0 + 0.45 * math.sin(b), z)
               for b in np.arange(0.0, 2 * math.pi, 0.2) for z in np.arange(0.2, 6.5, 0.1)]
    bare, hidden = PointSight(np.array(roof)), PointSight(np.array(roof + conifer))
    ahead = (5.5, -1.0, 6.5)
    behind, beside = ((10.0, -1.35), (10.0, -0.65)), ((10.0, 1.0), (10.0, 3.0))
    assert all(points_shown(ahead, *behind, 5.6, bare))      # the roof behind hides nothing
    assert not any(points_shown(ahead, *behind, 5.6, hidden))
    assert all(points_shown((5.5, 2.0, 6.5), *beside, 5.6, hidden))
    # Where part of it is hidden, half a metre must show in one piece; a short piece in
    # full is enough.
    piece, (y, n) = ((10.0, -2.0), (10.0, -1.0)), (True, False)
    assert not worth_it([y] * 5 + [n] * 6, *piece) and worth_it([y] * 6 + [n] * 5, *piece)
    assert not worth_it([y] * 4 + [n] * 3 + [y] * 4, *piece) and worth_it([y] * 7, *behind)
    long = ((10.0, -5.0), (10.0, -2.0))
    assert worth_it([y] * 13 + [n] * 18, *long) and not worth_it([y] * 12 + [n] * 19, *long)
    # The height map leaves its last 0.6 m out, and has a viewpoint in front of it.
    eave = Eave('south gutter', (10.0, -1.35), (10.0, -0.65), 5.6, 180.0)
    lim = Limits(max_altitude=15, max_distance=45, max_skills=200)
    cells = {(int(n // 0.5), int(e // 0.5)): 5.6 for n, e, _ in roof}
    house = HeightField((0.0, 0.0), 0.5, cells, 'house')
    for points, seen in ((bare, True), (hidden, False)):
        _, targets, skipped = plan_inspection([eave], [house], (4.0, 4.0, 6.4), (0.0, 0.0), lim,
                                              InspectionConfig(end_margin=0.0), points=points,
                                              seen_free=lambda p: abs(p[1] + 1.0) < 1.5)
        assert (len(targets), len(skipped)) == ((1, 0) if seen else (0, 1))


def test_a_branch_seen_only_in_flight_hides_the_gutter_too():
    """What stands out in front counts; what is seen at the gutter itself does not."""
    roof = np.array([(n, e, 5.6 + 0.5 * (n - 10.0)) for n in np.arange(10.0, 14.0, 0.1)
                     for e in np.arange(-5.0, 5.0, 0.1)])
    eave = Eave('south gutter', (10.0, -1.0), (10.0, 0.0), 5.6, 180.0)
    lim = Limits(max_altitude=15, max_distance=45, max_skills=200)
    cells = {(int(n // 0.5), int(e // 0.5)): 5.6 for n, e, _ in roof}
    house = HeightField((0.0, 0.0), 0.5, cells, 'house')

    def photographed(north: float) -> bool:
        screen = np.array([(north, e, z) for e in np.arange(-3.0, 2.0, 0.1)
                           for z in np.arange(5.4, 7.0, 0.1)])
        _, targets, _ = plan_inspection([eave], [house], (4.0, 4.0, 6.4), (0.0, 0.0), lim,
                                        InspectionConfig(end_margin=0.0),
                                        points=PointSight(roof), trees=screen,
                                        seen_free=lambda p: abs(p[1] + 0.5) < 1.5)
        return len(targets) == 1
    assert not photographed(8.5)        # 1.5 m out from the eave
    assert photographed(9.8)            # its own gutter, seen from a pose a little off


def _hip(n0, n1, e0, e1, eave, name, res=0.5):
    """Return a hip roof over north n0..n1, east e0..e1, from eave up at 28 degrees."""
    cells = {}
    for i in range(int(round(n0 / res)), int(round(n1 / res))):
        for j in range(int(round(e0 / res)), int(round(e1 / res))):
            n, e = (i + 0.5) * res, (j + 0.5) * res
            cells[(i, j)] = eave + 0.53 * min(n - n0, n1 - n, e - e0, e1 - e)
    return HeightField((0.0, 0.0), res, cells, name)


def test_a_side_view_keeps_the_neighbours_gutter_out_of_the_part_judged():
    """
    A gutter facing a neighbour 3.5 m away: seen from before the neighbour's front.

    tree_corner: the house's west gutter faces the neighbour's east gutter across
    the gap. In Gazebo a view from before the neighbour's front, 6.5 m up, held
    their gutter in the part judged, nearer than ours: it was judged, ours not.
    Higher, theirs is below the part judged. Lines of sight may pass near the
    neighbour: what counts is what the photo's judged part holds.
    """
    house = _hip(10.0, 18.0, -5.0, 5.0, 5.8, 'house')
    neighbour = _hip(10.0, 18.0, -18.0, -8.5, 5.5, 'neighbour')
    others = np.array([((i + 0.5) * 0.5, (j + 0.5) * 0.5, t)
                       for (i, j), t in neighbour.cells.items()])
    pts = np.vstack([np.array([((i + 0.5) * 0.5, (j + 0.5) * 0.5, t)
                               for (i, j), t in house.cells.items()]), others])
    lim = Limits(max_altitude=15, max_distance=45, max_skills=200, no_fly=(house, neighbour))
    eave = Eave('west gutter', (10.0, -5.0), (18.0, -5.0), 5.8, 270.0)
    a, b = (9.7, -5.0), (12.57, -5.0)
    assert shows_others((7.5, -14.0, 6.7), a, b, 5.8, others)          # theirs in the part judged
    assert not shows_others((7.5, -14.0, 7.8), a, b, 5.8, others)      # below it
    _, targets, skipped = plan_inspection([eave], [house, neighbour], (4.0, -4.0, 7.0),
                                          (0.0, 0.0), lim, InspectionConfig(),
                                          points=PointSight(pts), others=others)
    south = targets['west gutter segment 1 of 3']
    assert south.viewpoint[0] < 10.0 - 2.0                             # before their front
    assert not shows_others(south.viewpoint, south.start, south.end, 5.8, others)
    cam = np.array(south.viewpoint) + (0.0, 0.0, CAMERA_ABOVE_BODY)
    mid = np.array([*((np.array(south.start) + south.end) / 2), 5.85])
    near = neighbour.inflated(2.0)
    assert any(near.contains(*(cam + (mid - cam) * k / 50)) for k in range(51))
    # Nothing of theirs known: any view will do. 不知道邻居的情况时，任何视点都行。
    _, alone, _ = plan_inspection([eave], [house, neighbour], (4.0, -4.0, 7.0), (0.0, 0.0), lim,
                                  InspectionConfig(), points=PointSight(pts))
    assert alone['west gutter segment 1 of 3'].viewpoint is not None


def test_a_tall_crown_past_the_corner_is_no_taller_part_of_the_house():
    # A 12 m crown just past the south eave's west end, as tree_corner's spruce.
    house, _ = _house_and_crown()
    crown = HeightField((0.0, 0.0), 0.5, {(i, j): 12.0 for i in range(17, 21)
                                          for j in range(-14, -10)}, 'crown', 3.0)
    eave = Eave('south gutter', (10.0, -5.0), (10.0, 5.0), 5.8, 180.0)
    assert runs_into_taller(eave, False, [house, crown])
    assert not runs_into_taller(eave, False, [house])
    lim = Limits(max_altitude=15, max_distance=45, max_skills=200, no_fly=(house,))
    cfg = InspectionConfig()
    _, targets, _ = plan_inspection([eave], [house, crown], (4.0, 4.0, 6.4), (0.0, 0.0), lim,
                                    cfg, building=[house])
    assert _stretch(targets, 'south gutter')[0] == pytest.approx(-5.0 - cfg.end_margin, abs=0.01)


def test_a_gutter_is_photographed_from_above_clear_of_the_roofs_margin():
    # A 28 deg hip roof, eave at 5.8 m, south gutter at north 10. The viewpoint is
    # out of the margin (2 m round every roof cell, raised 2 m), the camera looks
    # at least 60 deg down at the gutter, and the pitch aims it there.
    # 28 度四坡屋顶，南檐在北 10 米。视点在余量之外，相机向下看水槽至少 60 度，俯仰角对准水槽。
    from wukong_mission.pathplan import above_viewpoint, AboveConfig, GIMBAL_ABOVE_BODY
    house = _hip(10.0, 18.0, -5.0, 5.0, 5.8, 'house')
    lim = Limits(max_altitude=15, max_distance=45, no_fly=(house,))
    found = above_viewpoint(Planner(lim), (10.0, 0.0), 5.8, (-1.0, 0.0), [house])
    assert found is not None
    vp, pitch = found
    assert vp[0] < 10.0 and vp[1] == pytest.approx(0.0)            # out to the south
    assert Planner(lim).free(vp)
    cam_up = vp[2] + GIMBAL_ABOVE_BODY - (5.8 - AboveConfig().aim_below)
    down = math.degrees(math.atan2(cam_up, 10.0 - vp[0]))
    assert down >= AboveConfig().min_down_deg and pitch == pytest.approx(-down, abs=0.1)


def test_no_viewpoint_from_above_where_something_tall_stands_by_the_gutter():
    # A wall 6 m higher than the eave, 1 m out, all along: nothing above is free.
    # 屋檐外 1 米处整段立着一堵比屋檐高 6 米的墙：上方没有可用的视点。
    from wukong_mission.pathplan import above_viewpoint
    house = _hip(10.0, 18.0, -5.0, 5.0, 5.8, 'house')
    wall = HeightField((0.0, 0.0), 0.5, {(18, j): 11.8 for j in range(-20, 20)}, 'wall')
    lim = Limits(max_altitude=15, max_distance=45, no_fly=(house, wall))
    assert above_viewpoint(Planner(lim), (10.0, 0.0), 5.8, (-1.0, 0.0), [house, wall]) is None


def test_where_nothing_out_from_the_gutter_is_free_it_is_photographed_from_nearly_above():
    # The owner's narrow lot (offline, 2026-12-09): the lot's line 0.5 m past the gutter.
    # Nearly straight above it, 0.2 m out, the gutter on the viewpoint's side as ever.
    # 业主的窄地块：水槽外 0.5 米就是地块界线。几乎在正上方，外移 0.2 米。
    import dataclasses
    from wukong_mission.pathplan import above_viewpoint, AboveConfig
    house = _hip(10.0, 18.0, -5.0, 5.0, 5.8, 'house')
    lim = Limits(max_altitude=18, max_distance=45, no_fly=(house,))
    assert above_viewpoint(Planner(lim), (10.0, 0.0), 5.8, (-1.0, 0.0), [house])[0][0] < 9.5
    lot = ((9.5, -20.0), (9.5, 20.0), (30.0, 20.0), (30.0, -20.0))
    vp, pitch = above_viewpoint(Planner(dataclasses.replace(lim, lot=lot)), (10.0, 0.0), 5.8,
                                (-1.0, 0.0), [house])
    assert vp[0] == pytest.approx(10.0 - AboveConfig().near_outs[0]) and pitch < -85
    # Something tall 2.5 m out (a neighbour's chimney): higher, as low as it is free.
    # 外侧 2.5 米处有高的东西（邻居的烟囱）：更高，在可用处尽量低。
    chimney = HeightField((0.0, 0.0), 0.5, {(15, j): 9.5 for j in range(-20, 20)}, 'chimney')
    lim = dataclasses.replace(lim, no_fly=(house, chimney))
    vp, _ = above_viewpoint(Planner(lim), (10.0, 0.0), 5.8, (-1.0, 0.0), [house, chimney])
    assert vp[2] - 5.8 > max(AboveConfig().aboves) and Planner(lim).free(vp)
    assert not Planner(lim).free((vp[0], vp[1], vp[2] - 0.5))
    # Without those, none. 没有这些就没有。
    tight = dataclasses.replace(AboveConfig(), near_outs=(), higher=())
    assert above_viewpoint(Planner(lim), (10.0, 0.0), 5.8, (-1.0, 0.0), [house, chimney],
                           tight) is None


def test_with_a_gimbal_each_segment_is_photographed_from_above_first():
    house = _hip(10.0, 18.0, -5.0, 5.0, 5.8, 'house')
    lim = Limits(max_altitude=15, max_distance=45, max_skills=200, no_fly=(house,))
    eave = Eave('south gutter', (10.0, -5.0), (10.0, 5.0), 5.8, 180.0)
    skills, targets, skipped = plan_inspection([eave], [house], (4.0, 0.0, 6.4), (0.0, 0.0),
                                               lim, gimbal=True)
    photos = [s for s in skills if isinstance(s, TakePhoto)]
    assert not skipped and photos and all(p.gimbal_pitch is not None for p in photos)
    assert all(t.gimbal_pitch == p.gimbal_pitch for t, p in zip(targets.values(), photos))
    assert check_plan(skills + [ReturnHome()], lim, initial=(4.0, 0.0, 6.4)).ok
    # Without one, from the side as before. 没有云台时照旧从侧面拍。
    skills, _, _ = plan_inspection([eave], [house], (4.0, 0.0, 6.4), (0.0, 0.0), lim)
    assert all(s.gimbal_pitch is None for s in skills if isinstance(s, TakePhoto))


def test_parts_around_where_a_gutter_cannot_be_photographed():
    from wukong_mission.inspection import _around_blocked

    def check(parts, length):
        assert parts[0][0] == pytest.approx(0.0) and parts[-1][1] == pytest.approx(length)
        assert all(b[0] <= a[1] + 1e-9 for a, b in zip(parts, parts[1:]))     # no gaps
        assert all(0.0 < b - a <= 3.0 + 1e-9 for a, b in parts)

    # Closed for the first 4.7 m (a tree's margin): the part next to that is 3 m
    # long, its middle the first ok one; only the parts before it are not ok.
    parts = _around_blocked(10.4, lambda x: x >= 4.7, 3.0)
    check(parts, 10.4)
    mids = [(a + b) / 2 for a, b in parts]
    first = next(k for k, x in enumerate(mids) if x >= 4.7)
    assert parts[first][1] - parts[first][0] == pytest.approx(3.0)
    assert mids[first] == pytest.approx(4.7, abs=0.25) and parts[first][0] < 3.5
    assert all(x >= 4.7 for x in mids[first:])
    # A short stretch closed in the middle: the parts either side reach over it.
    parts = _around_blocked(12.0, lambda x: not 4.0 < x < 6.0, 3.0)
    check(parts, 12.0)
    assert all(not 4.0 < (a + b) / 2 < 6.0 for a, b in parts)
    # Nothing to do where every middle is ok, or none.
    assert _around_blocked(12.0, lambda x: True, 3.0) is None
    assert _around_blocked(12.0, lambda x: False, 3.0) is None
    # Only an end of it ok besides: no part of no length there (review of #52).
    check(_around_blocked(10.0, lambda x: x <= 0.1 or x >= 4.7, 3.0), 10.0)
    check(_around_blocked(10.0, lambda x: x >= 9.9 or x <= 5.3, 3.0), 10.0)
    assert _around_blocked(10.0, lambda x: x <= 0.1, 3.0) is None
    assert _around_blocked(10.0, lambda x: x >= 9.9, 3.0) is None


def test_a_gutter_partly_under_a_tree_s_margin_is_photographed_as_far_as_it_can_be():
    # tree_corner (2026-12-14): a 15 m tree by the gutter's west end, its margin
    # over the viewpoints for the first equal part's middle. With the gimbal the
    # part next to it is photographed from just past the margin, 3 m long, and
    # what is left of the gutter from beside it; without one the parts are as before.
    house = _hip(10.0, 18.0, -5.0, 5.0, 5.8, 'house')
    tree = HeightField((0.0, 0.0), 0.5, {(i, j): 15.0 for i in range(6, 18)
                                         for j in range(-14, -10)}, 'tree')
    lim = Limits(max_altitude=18, max_distance=45, max_skills=300, no_fly=(house, tree))
    eave = Eave('south gutter', (10.0, -5.0), (10.0, 5.0), 5.8, 180.0)
    skills, targets, skipped = plan_inspection([eave], [house, tree], (4.0, 0.0, 6.4),
                                               (0.0, 0.0), lim, gimbal=True)
    parts = sorted(targets.values(), key=lambda t: t.segment)
    assert not skipped and parts[0].start[1] == pytest.approx(-5.3)
    assert -4.0 < parts[0].end[1] < -3.5                    # equal parts: -2.65
    assert parts[1].end[1] - parts[1].start[1] == pytest.approx(3.0)
    # From beside it: past the margin, facing the house squarely, the part in the picture.
    assert parts[0].viewpoint[1] >= -3.0 and parts[0].viewpoint[0] < 10.0
    at = next(s for s in skills if isinstance(s, GoTo) and s.look_at is not None
              and (s.north, s.east, s.altitude) == parts[0].viewpoint)
    assert at.look_at == pytest.approx((13.0, parts[0].viewpoint[1]), abs=0.26)
    box, (u0, u1) = crop_box(parts[0], (*parts[0].viewpoint, 0.0, 0.0, 0.0,
                                        math.radians(parts[0].gimbal_pitch), 0.0))
    assert 0 < box[0] and box[2] < 1920 and 0 < box[1] and box[3] < 1080 and u1 - u0 > 150
    assert all(t.gimbal_pitch is not None and t.end[1] - t.start[1] <= 3.0 + 1e-9
               for t in parts)
    assert all(b.start[1] == pytest.approx(a.end[1]) for a, b in zip(parts, parts[1:]))
    assert parts[-1].end[1] == pytest.approx(5.0 + InspectionConfig().end_margin)
    assert check_plan(skills + [ReturnHome()], lim, initial=(4.0, 0.0, 6.4)).ok
    _, _, skipped = plan_inspection([eave], [house, tree], (4.0, 0.0, 6.4), (0.0, 0.0), lim)
    assert [(s.segment, s.segments) for s in skipped] == [(1, 4)]
    assert skipped[0].end[1] == pytest.approx(-2.65)


def _beside(spans, *others, east=(-10.0, 10.0), **cfg):
    """Return what beside_viewpoints finds for the south gutter of a long house."""
    import dataclasses
    house = _hip(10.0, 18.0, *east, 5.8, 'house')
    lim = Limits(max_altitude=25, max_distance=60, no_fly=(house, *others))
    eave = Eave('south gutter', (10.0, east[0]), (10.0, east[1]), 5.8, 180.0)
    planner = Planner(lim)
    out = beside_viewpoints(planner, eave, spans, [house, *others], 3.0,
                            dataclasses.replace(AboveConfig(), **cfg))
    assert all(planner.free(vp) for _, vp, _, _ in out)
    return out


def _column(north, east, top, name):
    return HeightField((0.0, 0.0), 0.5, {(int(n * 2), int(e * 2)): top for n in
                                         np.arange(north[0], north[1], 0.5)
                                         for e in np.arange(east[0], east[1], 0.5)}, name)


def test_from_beside_a_stretch_as_low_as_shows_it_and_no_further_than_was_measured():
    # A crown 20 m tall beside the gutter's west half: its margin ends at 2 m east.
    crown = _column((3.0, 9.0), (-20.0, 0.0), 20.0, 'crown')
    near = tuple(up for up in AboveConfig().farther if up <= 10.2)
    found = _beside([(0.0, 12.0)], crown, farther=near)
    # In parts of 3 m, the nearest photographed from lowest; what lies further along
    # than the picture reaches from the greatest height is left.
    assert len(found) == 2 and all(2.7 < b - a <= 3.0 + 1e-9 for (a, b), *_ in found)
    assert all(b[0][0] == pytest.approx(a[0][1]) for a, b in zip(found, found[1:]))
    assert found[-1][0][1] == pytest.approx(12.0) and 5.0 < found[0][0][0] < 6.5
    ups = [vp[2] - 5.8 for _, vp, _, _ in found]
    assert ups == sorted(ups, reverse=True) and ups[0] <= 10.2 + 1e-6
    for (a, b), vp, pitch, face in found:
        assert vp[1] >= 2.0 and pitch <= -60.0
        assert face == pytest.approx((13.0, vp[1]))           # squarely at the house
        up = vp[2] - 5.8 + 0.12
        assert max(abs(x - 10.0 - vp[1]) for x in (a, b)) <= 0.9 * 0.69 * up + 0.3
    # With no such height there is less of it, and from the last resort's a little more,
    # the rest as before.
    low = _beside([(0.0, 12.0)], crown, farther=(), higher=())
    assert low[0][0][0] > found[0][0][0] + 2.0
    more = _beside([(0.0, 12.0)], crown)
    assert more[0][0][0] < found[0][0][0] - 1.5 and more[0][1][2] - 5.8 > 10.2
    assert max(AboveConfig().farther) < 14.0


def test_from_beside_only_what_nothing_seen_hides():
    # A conifer by the gutter, taller than it: from everywhere clear of its margin it
    # hides a stretch, and the stretch is left.
    conifer = _column((9.0, 10.0), (-1.5, 1.5), 9.0, 'conifer')
    found = _beside([(8.0, 12.0)], conifer)
    shown = [x for x, *_ in found]
    assert shown and not any(a < 10.0 < b for a, b in shown)
    assert _beside([(9.8, 10.2)], conifer) == []              # less than is flown for
    assert _beside([], conifer) == []


def test_paths_keep_over_the_owner_s_lot():
    """A narrow lot: round the house its own way, never over the neighbours' side."""
    import dataclasses
    lot = ((-5.0, -6.0), (-5.0, 6.0), (30.0, 6.0), (30.0, -6.0))
    p = Planner(dataclasses.replace(LIMITS, lot=lot), home=(0.0, 0.0))
    assert not p.free((5.0, 7.0, 5.0)) and p.free((5.0, 5.0, 5.0))
    assert 'off the lot' in p.why_blocked((5.0, 5.0, 5.0), (5.0, 7.0, 5.0))
    route = p.path((5.0, 0.0, 5.0), (22.0, 0.0, 5.0))       # past the house, 6 m tall
    pts = [(5.0, 0.0, 5.0)] + route
    assert route and all(-6.0 <= q[1] <= 6.0 for q in pts)
    plan = [Takeoff(5.0), GoTo(5.0, 0.0, 5.0)] + [GoTo(*q) for q in route] + [Land()]
    assert check_plan(plan, dataclasses.replace(LIMITS, lot=lot, max_skills=200)).ok


def _house_and_garage(smear: float = 0.0):
    """Build a 6 m house (north 12..21, east -6..6) and a 3 m garage to its east, behind a tree."""
    from wukong_perception.heightmap import HeightMap
    res = 0.2
    north, east = np.arange(5.0, 25.0, res) + res / 2, np.arange(-10.0, 15.0, res) + res / 2
    nn, ee = np.meshgrid(north, east, indexing='ij')
    top = np.zeros_like(nn)
    top[(nn > 12.0) & (nn < 21.0) & (ee > -6.0) & (ee < 6.0 + smear)] = 6.0      # the house
    top[(nn > 12.0) & (nn < 19.0) & (ee >= 6.0 + smear) & (ee < 11.5)] = 3.0     # the garage
    top[(nn > 9.0) & (nn < 14.0) & (ee > 7.0) & (ee < 8.4)] = np.nan             # behind a tree
    return HeightMap((5.0, -10.0), res, top, ground_level=0.0)


def test_a_gutter_is_carried_on_past_its_eave_as_measured_as_far_as_the_roof_runs():
    """A garage roof runs on, partly unseen, 2.6 m past its eave's west end to a taller wall."""
    hm = _house_and_garage()
    e = Eave('lower south gutter', (12.0, 8.6), (12.0, 11.5), 2.8, 180.0)
    (f,) = lengthened(hm, [e])
    assert f.name == e.name and f.end == e.end and f.height == e.height
    assert f.start[0] == pytest.approx(12.0) and f.start[1] == pytest.approx(6.0, abs=0.3)
    # Measured up to the wall: as it was. The plan then has its segments over the
    # whole gutter (the garage's corner is past the east end: ground).
    measured = Eave(e.name, (12.0, 6.1), e.end, e.height, 180.0)
    assert lengthened(hm, [measured]) == [measured]
    assert segments_for(f, InspectionConfig().segment_length) == 2


def test_a_gutter_carried_on_stops_at_its_corner_and_at_another_piece_of_it():
    """
    The house's south eave, measured short of its corner, is carried on to the east eave's line.

    In Gazebo (tree_front, 2026-12-08) the walk went 0.3 m past the corner, on
    the corner's edge spread by scans not quite lined up.
    """
    hm = _house_and_garage(smear=0.4)
    south = Eave('upper south gutter', (12.0, -6.0), (12.0, 2.5), 6.0, 180.0)
    east = Eave('upper east gutter', (12.0, 6.0), (21.0, 6.0), 6.0, 90.0)
    assert lengthened(hm, [south])[0].end[1] == pytest.approx(6.4, abs=0.21)
    f, g = lengthened(hm, [south, east])
    assert f.end == pytest.approx((12.0, 6.0)) and f.start == south.start and g == east
    # Another piece of the same eave further along: up to it, not over it.
    piece = Eave('upper south gutter (2)', (12.0, 4.5), (12.0, 6.0), 6.0, 180.0)
    f, _ = lengthened(hm, [south, piece])
    assert f.end == pytest.approx((12.0, 4.5))
    # A lower eave round the corner is the garage's, not this one's.
    low = Eave('lower east gutter', (12.0, 6.0), (19.0, 6.0), 3.0, 90.0)
    assert lengthened(hm, [south, low])[0].end[1] == pytest.approx(6.4, abs=0.21)


def test_a_gutter_is_carried_on_under_a_crown_over_its_line_to_the_house_s_end():
    """The rest of a gutter under a crown is carried on, so that the plan sets it aside."""
    from wukong_perception.heightmap import HeightMap
    res = 0.2
    north, east = np.arange(-2.0, 16.0, res) + res / 2, np.arange(-4.0, 8.0, res) + res / 2
    nn, ee = np.meshgrid(north, east, indexing='ij')
    top = np.zeros_like(nn)
    top[(nn > 0.0) & (nn < 10.0) & (ee > 0.0) & (ee < 5.0)] = 6.0
    over = np.where((nn > 7.0) & (nn < 12.0) & (ee > -2.0) & (ee < 1.0), 9.0, np.nan)
    top = np.where(np.isfinite(over), over, top)
    hm = HeightMap((-2.0, -4.0), res, top, ground_level=0.0)
    e = Eave('upper west gutter', (0.0, 0.0), (7.0, 0.0), 6.0, 270.0)
    assert lengthened(hm, [e]) == [e]

    def house(p):
        return 0.0 <= p[0] <= 10.0 and 0.0 <= p[1] <= 5.0

    (f,) = lengthened(hm, [e], over=over, within=house)
    assert f.start == e.start and f.end[0] == pytest.approx(10.0, abs=0.21)
    # Measured to its corner, or a little past it (the eave round it crossing its line
    # behind its end): not past the corner, whatever stands over it.
    for at in (7.0, 6.6):
        corner = Eave('upper north gutter', (at, 0.0), (at, 5.0), 6.0, 0.0)
        assert lengthened(hm, [e, corner], over=over, within=house)[0] == e
    # Nor where the air on its line was seen free at its height, under the crown's
    # outline: no roof is there (tree_corner's porch, 2026-12-16).
    assert lengthened(hm, [e], over=over, within=house,
                      free=lambda points: points[:, 0] > 7.0) == [e]


def test_a_path_goes_higher_round_a_crown_taller_than_the_ceiling():
    """
    Above both ends, a metre at a time, where over the top is above the ceiling.

    The owner's scene in Gazebo (2026-12-12): a crown of the site prior's, 18.4 m
    high, between two photos' viewpoints, the way closed at both their heights.
    """
    crown = Cylinder((10.0, 0.0), 1.0, 30.0, 'crown', margin=3.0)
    hedge = Box(9.5, 10.5, -40.0, 40.0, 8.0, 'margins at both heights')   # 10 m with the margin
    planner = Planner(Limits(no_fly=(crown, hedge), max_altitude=18.0, max_distance=45.0))
    start, goal = (0.0, 0.0, 9.9), (20.0, 0.0, 6.5)
    assert planner._overfly_altitude(start, goal) is None
    route = planner.path(start, goal)
    assert route is not None and max(p[2] for p in route) == pytest.approx(9.9 + 1.0)
    assert check_plan([GoTo(*p) for p in route] + [Land()], planner.limits, initial=start).ok


def test_paths_start_in_the_open_column_as_check_plan_lets_them():
    """A crown 2.6 m off: from the column's axis a path out; without the column none."""
    crown = HeightField((2.6, -0.75), 0.5, {(i, j): 9.0 for i in range(3) for j in range(3)},
                        'crown', margin=3.0)
    lim = Limits(no_fly=(crown,), max_altitude=18.0)
    assert not Planner(lim, home=(0.0, 0.0)).free((0.0, 0.0, 6.0))
    column = Planner(Limits(no_fly=(crown,), max_altitude=18.0, column_radius=2.5,
                            column_body=1.75), home=(0.0, 0.0))
    assert column.free((0.0, 0.0, 6.0)) and not column.free((1.0, 0.0, 6.0))
    assert column.zones_at((0.0, 0.0, 6.0)) == []
    route = column.path((0.0, 0.0, 6.0), (-8.0, 0.0, 6.0))
    assert route is not None
    assert check_plan([GoTo(*p) for p in route] + [ReturnHome()], column.limits,
                      initial=(0.0, 0.0, 6.0)).ok


def test_a_path_into_the_open_column_passes_check_plan():
    """Codex's case (PR 27): into the column past a pole, nearer it only inside the column."""
    pole = Cylinder((2.6, 0.0), 0.05, 9.0, 'pole', margin=3.0)
    planner = Planner(Limits(no_fly=(pole,), max_altitude=18.0, column_radius=2.5,
                             column_body=1.75), home=(0.0, 0.0))
    start = (1.1, 8.0, 6.0)
    route = planner.path(start, (-0.45, 0.3, 6.0))
    assert route == [(-0.45, 0.3, 6.0)]
    assert check_plan([GoTo(*p) for p in route] + [ReturnHome()], planner.limits,
                      initial=start).ok


def test_two_ways_of_dividing_an_eave_are_put_together_where_each_has_a_viewpoint():
    # tree_corner offline (2026-12-16): a west eave of 12.6 m with no viewpoint from
    # above over its first 6.7 m. Equal parts: the second from the side, the last two
    # from above. Parts around what is closed: the last three from above only.
    vp = ('middle', (0.0, 0.0, 9.0), -60.0)
    no = ('middle', None, None)
    equal = [(2.52 * i, 2.52 * (i + 1)) for i in range(5)]
    around = [(0.0, 2.59), (2.59, 5.17), (5.17, 8.17), (8.17, 10.39), (10.39, 12.6)]
    both = _together(around, [no, no, vp, vp, vp], equal, [no, vp, no, vp, vp], 3.0)
    assert [(round(a, 2), round(b, 2), f is not None) for (a, b), f in both] == [
        (0.0, 2.52, False), (2.52, 5.04, True), (5.04, 5.17, False),
        (5.17, 8.17, True), (8.17, 10.39, True), (10.39, 12.6, True)]
    # Nothing to add from the second way: the first, as it is.
    same = _together(around, [no, no, vp, vp, vp], equal, [no, no, no, vp, vp], 3.0)
    assert [(round(a, 2), round(b, 2), f is not None) for (a, b), f in same] == [
        (0.0, 2.58, False), (2.58, 5.17, False),
        (5.17, 8.17, True), (8.17, 10.39, True), (10.39, 12.6, True)]


def test_a_way_out_is_found_from_the_very_edge_of_a_margin():
    # Gazebo, tree_corner (20261217-105534): after a photo the drone stood 5 cm south of
    # a crown's margin. The way out went by the centre of the cell to the north-east; the
    # leg to it from where the drone stood cut the margin, and no way was found to any of
    # nine viewpoints, east and south being free.
    # A zone with a slanting, stepped edge, as a crown's cells have: west of e = n - 12.
    cells = {(i, j): 12.0 for i in range(10, 40) for j in range(i - 44, i - 24)}
    limits = Limits(max_altitude=15, max_distance=60, max_skills=200,
                    no_fly=(HeightField((0.0, 0.0), 0.5, cells, 'crown', margin=3.0),))
    p = Planner(limits)
    found = 0
    for k in range(60):
        north = 8.0 + 0.1 * k
        lo, hi = -12.0, 12.0                                  # closed west, free east
        assert not p.free((north, lo, 5.0)) and p.free((north, hi, 5.0))
        while hi - lo > 0.002:
            mid = (lo + hi) / 2
            lo, hi = (lo, mid) if p.free((north, mid, 5.0)) else (mid, hi)
        start = (north, hi, 5.0)                              # within 2 mm of the margin
        goal = (north + 6.0, hi + 6.5, 5.0)                   # on along the edge, clear of it
        if not p.free(goal):
            continue
        found += 1
        # The search itself: its first leg from where the drone stands, and its last
        # to the goal, are free (path() shortens the way and often hides one that is not).
        mid = p._astar(start, goal, 20.0)
        assert mid is not None, start
        legs = [start] + mid
        assert p.segment_free(legs[0], legs[1]) and p.segment_free(legs[-2], legs[-1]), start
        route = p.path(start, goal)
        assert route is not None and route[-1] == pytest.approx(goal, abs=0.01), start
        legs = [start] + route
        assert all(p.segment_free(a, b) for a, b in zip(legs, legs[1:])), start
    assert found > 30

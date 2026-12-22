# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""M3 survey geometry: ring stations, townhouse windows, discovery plan."""

import dataclasses
import math

import numpy as np
import pytest
from wukong_flight.skills import (Box, check_plan, Decide, GoTo, HeightField, Land, margin_of,
                                  on_lot, ReturnHome, Scan, Takeoff, TakePhoto)
from wukong_mission.explore import back_along, Stop, too_steep
from wukong_mission.gutter_task import GutterRequest
from wukong_mission.house_task import (clip_to_window, CONTINUE, DISCOVERY, HouseTask, LOOK_AHEAD,
                                       OVERVIEW, OVERVIEW_LEFT, OVERVIEW_RIGHT, overview_shots,
                                       ring_stations, SEEN_BARE, SEEN_BUILDINGS, SEEN_OTHER)
from wukong_mission.judge import FakeJudge
from wukong_mission.pathplan import Planner
from wukong_mission.world import RoughHouse, WorldMap
from wukong_perception.geometry import DEPTH_RANGE, Eave
from wukong_perception.heightmap import HeightMap, Rectangle
from wukong_flight.skills import Limits  # noqa: I100


def world(townhouse=False):
    return WorldMap('test', (), Limits(max_altitude=18, max_distance=45), 69, 42,
                    search_radius=30.0, townhouse=townhouse)


def test_ring_stations_surround_and_face_the_building():
    r = Rectangle((15.0, 0.0), 12.0, 8.0, 90.0)          # long axis east-west
    st = ring_stations(r, 7.0, 9.0)
    assert len(st) >= 8
    for (n, e), (fn, fe) in st:
        u, v = r.to_uv((n, e))
        assert abs(u) >= 6.0 + 7.0 - 1e-6 or abs(v) >= 4.0 + 7.0 - 1e-6   # on the ring
        fu, fv = r.to_uv((fn, fe))
        assert abs(fu) <= 6.0 + 1e-6 and abs(fv) <= 4.0 + 1e-6            # faces the outline
        assert math.dist((n, e), (fn, fe)) >= 7.0 - 1e-6


def test_ring_end_offsets_stop_the_ring_at_party_walls():
    r = Rectangle((15.0, 0.0), 10.0, 8.0, 90.0)          # east -5 .. +5
    st = ring_stations(r, 10.0, 9.0, end_offsets=(0.0, 0.0))
    for (n, e), _ in st:
        assert abs(e) <= 5.0 + 1e-6                        # never in front of a neighbour
        assert abs(n - 15.0) >= 4.0 + 10.0 - 1e-6 or abs(e) >= 5.0 - 1e-6
    one = ring_stations(r, 10.0, 9.0, end_offsets=(0.0, 10.0))   # an end unit, row ends east
    es = [e for (n, e), _ in one]
    assert min(es) >= -5.0 - 1e-6 and max(es) == pytest.approx(15.0)


def _row_task(row, unit):
    t = HouseTask(world(townhouse=True), GutterRequest('x', 'nearest', []), (0.0, 0.0), '/tmp',
                  FakeJudge(), 'x')
    t.is_row, t.full_rect = True, row
    t.house = type('C', (), {'unit': unit, 'end_unit': None})()
    t.rect = t._row_window(row)
    return t


def test_row_window_ring_grows_only_at_the_row_end():
    row = Rectangle((16.0, 0.0), 32.5, 10.0, 90.0)          # east -16.25 .. +16.25
    middle = _row_task(row, ((16.0, -3.25), (16.0, 3.25)))
    assert middle._ring_end_offsets(10.0) == (0.0, 0.0)
    end = _row_task(row, ((16.0, 9.75), (16.0, 16.25)))
    end.house.end_unit = True
    lo, hi = end._ring_end_offsets(10.0)
    w = end.rect
    east_end = 1 if w.to_ne(w.length / 2, 0.0)[1] > w.center[1] else 0
    assert (lo, hi)[east_end] == 10.0 and (lo, hi)[1 - east_end] == 0.0
    detached = _row_task(row, None)
    detached.is_row = False
    assert detached._ring_end_offsets(10.0) == (10.0, 10.0)


def test_end_unit_reaches_the_row_end_even_when_misread():
    row = Rectangle((16.0, -10.7), 24.4, 11.8, 90.0)        # east -22.9 .. +1.5
    # Read 3.7 m short of the row's east end (pose error plus drift, as in Gazebo).
    # 读数比整排东端短 3.7 米（Gazebo 中位姿误差加漂移造成）。
    t = _row_task(row, ((11.9, -9.9), (11.3, -2.2)))
    t.house.end_unit = True
    t.rect = t._row_window(row)
    ends = sorted(t.rect.to_ne(s * t.rect.length / 2, 0.0)[1] for s in (-1, 1))
    assert ends[1] == pytest.approx(1.5, abs=0.01)           # the gable is in the window
    lo, hi = t._ring_end_offsets(10.0)
    w = t.rect
    east = 1 if w.to_ne(w.length / 2, 0.0)[1] > w.center[1] else 0
    assert (lo, hi)[east] == 10.0 and (lo, hi)[1 - east] == 0.0


def test_overview_aims_at_the_home_in_front_of_the_takeoff_point():
    t = HouseTask(world(townhouse=True), GutterRequest('x', 'nearest', []), (0.0, 0.0), '/tmp',
                  FakeJudge(), 'x')
    # Discovery saw mostly the west part of a row: its centre is 6.5 m west.
    # 环视主要看到联排的西段，中心在西边 6.5 米处。
    t.full_rect = Rectangle((15.0, -6.5), 15.5, 8.0, 90.0)   # front: north 11, east -14.25..1.25
    n, e = t._front_point()
    assert n == pytest.approx(11.0) and e == pytest.approx(1.25 - 3.0)   # kept 3 m in
    t.full_rect = Rectangle((15.0, 0.0), 30.0, 8.0, 90.0)
    assert t._front_point() == pytest.approx((11.0, 0.0))   # straight ahead


def test_discovery_plan_looks_all_round_from_above_home():
    t = HouseTask(world(), GutterRequest('x', 'nearest', []), (1.0, 2.0), '/tmp', FakeJudge(), 'x')
    plan = t.plan()
    assert isinstance(plan[0], Takeoff) and isinstance(plan[-1], ReturnHome)
    assert isinstance(plan[-2], Decide)
    looks = [s for s in plan if isinstance(s, GoTo)]
    assert all((g.north, g.east) == (1.0, 2.0) for g in looks)       # straight up only
    assert sum(isinstance(s, Scan) for s in plan) == 8
    bearings = sorted(math.degrees(math.atan2(g.look_at[1] - 2.0, g.look_at[0] - 1.0)) % 360
                      for g in looks)
    assert bearings == pytest.approx([0, 45, 90, 135, 180, 225, 270, 315], abs=0.5)


def test_row_window_is_centred_on_the_takeoff_point():
    t = HouseTask(world(townhouse=True), GutterRequest('x', 'nearest', []), (0.0, 0.0), '/tmp',
                  FakeJudge(), 'x')
    row = Rectangle((16.0, 0.0), 40.0, 10.0, 90.0)          # east -20 .. +20
    w = t._row_window(row)
    u0, _ = w.to_uv((0.0, 0.0))
    assert w.length == pytest.approx(24.0) and abs(u0) < 1e-6
    end = t._row_window(Rectangle((16.0, -14.5), 26.0, 10.0, 90.0))   # east end at -1.5
    hi = end.length / 2
    e_hi = end.to_ne(hi, 0)[1]
    assert e_hi == pytest.approx(-1.5) and end.length < 24.0          # clipped by the row end


def test_clip_to_window_keeps_only_the_middle_of_a_row():
    window = Rectangle((16.0, 0.0), 10.0, 10.0, 90.0)       # east -5 .. 5
    long_eave = Eave('south gutter', (10.5, -30.0), (10.5, 30.0), 5.3, 180.0)
    side = Eave('east gutter', (11.0, 4.0), (21.0, 4.0), 5.3, 90.0)    # across the row
    far = Eave('east gutter (2)', (11.0, 20.0), (21.0, 20.0), 5.3, 90.0)
    out = clip_to_window([long_eave, side, far], window, margin=1.0)
    names = [e.name for e in out]
    assert names == ['south gutter', 'east gutter']
    s = out[0]
    assert (s.start[1], s.end[1]) == pytest.approx((-6.0, 6.0))


class _Classifier:
    """Answers like ModelClassifier would, or fails like it can."""

    def __init__(self, answer=None, error=None):
        self.answer, self.error = answer, error

    def classify_house(self, photos, aim, front, height, out_dir):
        if self.error:
            raise self.error
        return self.answer


def _classified(answer=None, error=None, look=(11.0, 0.0)):
    """Return a task that has just photographed a row (east -16.25 .. +16.25) to judge it."""
    t = HouseTask(world(), GutterRequest('x', 'nearest', []), (0.0, 0.0), '/tmp', FakeJudge(),
                  'x')
    t.full_rect = t.rect = Rectangle((16.0, 0.0), 32.5, 10.0, 90.0)
    t.overview = ('/tmp/none.jpg', (5.0, 0.0, 6.0, 0.0, 0.0, 0.0))
    t.look = look
    t.classifier = _Classifier(answer, error)
    return t


def _row_answer(unit=((11.0, -3.25), (11.0, 3.25)), confidence='high', end_unit=False):
    from wukong_mission.classify import Classification
    return Classification('townhouse_row', 2, 'none', unit, end_unit, confidence, 'test',
                          'model')


@pytest.mark.parametrize('answer, error, why', [
    (None, RuntimeError('network down'), 'could not judge'),
    (_row_answer(unit=None), None, 'begins and ends'),
    (_row_answer(unit=((11.0, 6.0), (11.0, 12.0))), None, 'not the one the drone looked at'),
])
def test_unsure_house_is_not_inspected(answer, error, why):
    # Regression: a failed judgement fell back to the site setting, and a row
    # without unit boundaries was inspected around the takeoff point: the
    # neighbours' gutters too. 回归测试：判断失败时沿用场地设置；联排没有户界时按起飞点
    # 附近的范围检查，把邻居家的水槽也检查了。
    t = _classified(answer, error)
    skills, limits, note = t.on_decide('what kind of house', (5.0, 0.0, 6.0, 0.0))
    assert skills is None and limits is None      # the checked way home stays the plan
    assert note.startswith('not inspecting') and why in t.refusal


def test_clear_row_answer_goes_on_with_the_survey():
    t = _classified(_row_answer())
    assert t._classify() is None and t.is_row


def test_the_owner_s_answer_stands_over_the_photo_s():
    """close_neighbours: a gable end between close neighbours judged a row's middle unit."""
    t = _classified(_row_answer(confidence='low'))
    t.world = dataclasses.replace(t.world, house_kind='detached')
    assert t._classify() is None and not t.is_row
    assert t.house.kind == 'detached' and t.house.source == 'site'
    # The owner says a row, the photo shows no unit: not inspected, as before.
    # 业主说是联排，照片读不出户界：和以前一样不检查。
    from wukong_mission.classify import Classification
    t = _classified(Classification('detached', 2, 'none', None, None, 'high', 'test', 'model'))
    t.world = dataclasses.replace(t.world, house_kind='townhouse_row')
    assert 'begins and ends' in t._classify()


def test_an_answer_with_low_confidence_is_still_used():
    # Regression: in Gazebo a plain gable end was judged right (detached, one
    # storey) but with low confidence, and nothing was inspected. The report
    # says how sure it was. 回归测试：Gazebo 中没有门窗的山墙被判断对了，但把握不大，
    # 于是什么都没检查。报告里写明判断的把握。
    from wukong_mission.classify import Classification
    t = _classified(Classification('detached', 1, 'none', None, None, 'low', 'test', 'model'))
    assert t._classify() is None and not t.is_row and t.house.confidence == 'low'
    t = _classified(_row_answer(confidence='low'))
    assert t._classify() is None and t.is_row     # the home read still has to be the one seen


# Rays 2 m above the ground just past the east end of _row_past_its_end's row,
# from in front of it, with no return: looking past the end along the row.
# 在 _row_past_its_end 那排房屋东端外侧离地 2 米处穿过的射线：从正面沿着房屋看过它的尽头。
PAST_THE_EAST_END = ((6.0, 1.25, 2.0),
                     np.array([(22.0, e, 2.0) for e in (0.75, 1.25, 1.75, 2.25)]),
                     np.zeros(4, bool))


def _row_past_its_end(unit, rays=(), size=(10.0, 14.0)):
    """
    Return a task that has photographed a row, its height map and the row.

    Seen of the row: size (north, east) m, from north 10 and east 0 northwards and westwards.
    """
    from wukong_perception.heightmap import building_rectangle, buildings
    n, e = np.meshgrid(np.arange(-2.0, 9.0, 0.2), np.arange(-20.0, 10.0, 0.2))
    ground = np.column_stack([n.ravel(), e.ravel(), np.zeros(n.size)])   # in front only
    far = [(30.0, -20.0, 0.0), (30.0, 10.0, 0.0)]       # the grid reaches past the roof
    t = HouseTask(world(), GutterRequest('x', 'nearest', []), (0.0, 0.0), '/tmp', FakeJudge(),
                  'x', log=lambda m: None)
    seen = _block((10.0 + size[0] / 2, -size[1] / 2), size, 6.0)
    t.depth = _Scans(np.vstack([seen, ground, far]), rays=rays)
    hm = t._heightmap()
    row = buildings(hm, (0.0, 0.0), min_height=2.5)[0]
    t.full_rect = t.rect = building_rectangle(hm, row)
    t.overview = ('/tmp/none.jpg', (6.0, -4.0, 6.0, 0.0, 0.0, 0.0))
    t.look = (10.0, (unit[0][1] + unit[1][1]) / 2)
    t.classifier = _Classifier(_row_answer(unit=unit))     # a middle unit
    return t, hm, row


def test_a_home_read_short_of_a_row_end_seen_from_depth_is_the_end_unit():
    # Regression: in Gazebo the photo of row_end's end unit was judged a middle
    # unit (its side wall, in shadow, taken for another home), its end read 2 m
    # short. The row was taken to go on past its end, and the east gutter was
    # never surveyed, though the drone had looked past that end before the photo.
    # 回归测试：Gazebo 中 row_end 的端户照片被判成中间户（背光的侧墙被当成另一户），户界
    # 读短了 2 米。于是以为整排在东端外还有，东檐没有扫描到，而拍照前无人机已经看过那一端的外面。
    t, _, _ = _row_past_its_end(((11.0, -6.5), (11.0, -2.0)), [PAST_THE_EAST_END])
    assert t._classify() is None
    assert t.house.end_unit
    assert 'but depth shows the row ending 2.' in t.house.notes and 'its east end' in t.house.notes

    def east(r):
        return max(r.to_ne(s * r.length / 2, 0.0)[1] for s in (-1, 1))
    assert east(t._unit_rect()) == pytest.approx(east(t.full_rect))   # out to the row's end


def test_a_row_end_is_looked_for_along_the_ruler_though_less_is_seen_along_it():
    # In Gazebo, at the photo, the part of row_end seen was 6.6 m deep and 5.8 m
    # wide: its longer side ran across the row, and its "ends" were front and back.
    # 在 Gazebo 中拍照时，row_end 看到的部分进深 6.6 米、宽 5.8 米：长边横穿联排，
    # 它的“两端”成了前后两面。
    t, _, _ = _row_past_its_end(((11.0, -4.5), (11.0, -2.0)), [PAST_THE_EAST_END],
                                size=(7.0, 6.0))
    assert t.full_rect.length != pytest.approx(t.full_rect.width, abs=0.5)
    assert t._classify() is None
    assert t.house.end_unit and 'its east end' in t.house.notes


@pytest.mark.parametrize('unit, rays', [
    (((11.0, -6.5), (11.0, -2.0)), []),                     # nothing seen past the end
    (((11.0, -11.0), (11.0, -6.5)), [PAST_THE_EAST_END]),   # 6.5 m short: a home between
])
def test_a_middle_unit_stays_one_without_a_row_end_beside_it(unit, rays):
    t, _, _ = _row_past_its_end(unit, rays)
    assert t._classify() is None and t.house.end_unit is False
    assert t.house.notes == 'test'


def test_a_row_end_seen_later_in_the_survey_makes_it_an_end_unit():
    t, hm, row = _row_past_its_end(((11.0, -6.5), (11.0, -2.0)))
    assert t._classify() is None and not t.house.end_unit
    t.depth.rays.append(PAST_THE_EAST_END)
    t._update_building(hm, row)
    assert t.house.end_unit


def test_a_ray_under_something_seen_standing_does_not_show_a_row_end():
    t, hm, _ = _row_past_its_end(((11.0, -6.5), (11.0, -2.0)), [PAST_THE_EAST_END])
    r = t.full_rect                                       # 14 m along the row, 10 m across
    assert sorted(t._row_ends_seen(hm, r)) == [False, True]
    for n in np.arange(10.0, 20.0, 0.2):                 # as under a gateway's roof
        for e in np.arange(0.4, 2.6, 0.2):
            hm.top[hm.cell(n, e)] = 4.0
    assert t._row_ends_seen(hm, r) == (False, False)


def test_party_walls_are_carried_square_to_each_eave():
    # Regression: walls carried to the back along an outline 4 deg off landed
    # 1.8 m out in Gazebo. 回归测试：沿偏了 4 度的外接矩形把户界搬到背面，偏了 1.8 米。
    t = _classified(_row_answer())
    t.house = _row_answer()                                    # walls at east -3.25, +3.25
    t.full_rect = Rectangle((16.0, 0.0), 32.5, 10.0, 94.0)    # outline 4 deg off
    front = Eave('south gutter', (11.0, -10.0), (11.0, 10.0), 5.3, 180.0)
    back = Eave('north gutter', (21.0, 10.0), (21.0, -10.0), 5.3, 0.0)
    out = {e.name: e for e in t._unit_eaves([front, back], t.full_rect, t._party_walls())}
    m = t.survey.party_wall_margin
    for name in ('south gutter', 'north gutter'):
        ends = sorted((out[name].start[1], out[name].end[1]))
        assert ends == pytest.approx([-3.25 - m, 3.25 + m], abs=0.01)


def test_end_unit_corner_gets_the_end_margin_not_the_party_wall():
    end = _row_answer(unit=((11.0, 9.75), (11.0, 16.25)), end_unit=True)
    t = _classified(end, look=(11.0, 13.0))
    t.house = end                                              # row ends at east +16.25
    front = Eave('south gutter', (11.0, 5.0), (11.0, 16.25), 5.3, 180.0)
    side = Eave('east gutter', (11.0, 16.25), (21.0, 16.25), 5.3, 90.0)    # across the row
    walls = t._party_walls()
    assert walls == [(11.0, 9.75)]
    out = {e.name: e for e in t._unit_eaves([front, side], t.full_rect, walls)}
    m, extra = t.survey.party_wall_margin, t.cfg.end_margin
    assert out['south gutter'].start[1] == pytest.approx(9.75 - m)
    assert out['south gutter'].end[1] == pytest.approx(16.25 + extra)
    assert out['east gutter'].start[0] == pytest.approx(11.0 - extra)
    assert out['east gutter'].end[0] == pytest.approx(21.0 + extra)


def test_photos_along_a_row_know_the_home_and_their_claim():
    from wukong_mission.inspection import PhotoTarget
    t = _classified(_row_answer())
    targets = {
        'a': PhotoTarget('a', 'south gutter', 1, 3, (11.0, -4.25), (11.0, -1.4), 5.3, (6, 0, 6)),
        'b': PhotoTarget('b', 'south gutter', 3, 3, (11.0, 1.4), (11.0, 4.25), 5.3, (6, 0, 6)),
        'c': PhotoTarget('c', 'east gutter', 1, 1, (11.0, 16.0), (21.0, 16.0), 5.3, (6, 0, 6)),
    }
    t.house = _row_answer()
    t._mark_home(targets, t._party_walls())
    a, b, c = targets['a'], targets['b'], targets['c']
    assert a.home == pytest.approx((11.0, 0.0)) and b.home == pytest.approx((11.0, 0.0))
    assert [*a.claim[0], *a.claim[1]] == pytest.approx([11.0, -3.25, 11.0, -1.4])   # to wall
    assert [*b.claim[0], *b.claim[1]] == pytest.approx([11.0, 1.4, 11.0, 3.25])
    assert c.home is None and c.claim is None                          # across the row
    assert a.walls == (True, True) and b.walls == (True, True)


class _Scans:
    """Stands in for DepthCamera: the clouds and depth frames discovery has seen."""

    def __init__(self, *clouds, rays=()):
        self.clouds = [np.asarray(c, float) for c in clouds]
        self.labels = [f'look around {k + 1}' for k in range(len(self.clouds))]
        self.rays = list(rays)


def _open_ground(center=(0.0, 0.0), radius=9.0):
    """Return a ring of ground points around center: nothing taller in view."""
    a = np.linspace(0, 2 * math.pi, 400)
    r = np.repeat([radius - 1.0, radius], 200)
    return np.column_stack([center[0] + r * np.cos(a), center[1] + r * np.sin(a), 0.0 * a])


def _frame(cam, heading):
    """Return one depth frame over flat open ground, as geometry.depth_rays gives it."""
    yaw, pitch = np.meshgrid(np.radians(np.linspace(-36.5, 36.5, 60)),   # the OAK-D's view
                             np.radians(np.linspace(-29.0, 29.0, 46)))
    yaw, pitch = heading + yaw.ravel(), pitch.ravel()
    d = np.column_stack([np.cos(pitch) * np.cos(yaw), np.cos(pitch) * np.sin(yaw),
                         np.sin(pitch)])
    to_ground = np.where(d[:, 2] < 0, cam[2] / np.maximum(-d[:, 2], 1e-9), np.inf)
    hit = to_ground < DEPTH_RANGE
    ends = np.asarray(cam) + np.minimum(to_ground, DEPTH_RANGE)[:, None] * d
    return tuple(cam), ends, hit


def _look_around(cam, headings=8):
    return [_frame(cam, 2 * math.pi * k / headings) for k in range(headings)]


def test_discovery_moves_on_the_way_it_faced_on_the_ground():
    """Nothing within depth range: step on (east here) until the scans reach search_radius."""
    t = HouseTask(world(), GutterRequest('x', 'nearest', []), (1.0, 2.0), '/tmp', FakeJudge(),
                  'x', facing=math.pi / 2)
    t.depth = _Scans(_open_ground((1.0, 2.0)), rays=_look_around((1.0, 2.0, 6.0)))
    pose = (1.0, 2.0, 6.0, 0.0)
    steps = []
    while True:
        skills, limits, note = t.on_decide(DISCOVERY, pose)
        if skills is None:
            break
        go, scan, decide = skills[:3]
        assert isinstance(scan, Scan) and scan.label.startswith(LOOK_AHEAD)
        assert isinstance(decide, Decide) and isinstance(skills[-1], ReturnHome)
        assert go.look_at[0] == pytest.approx(go.north) and go.look_at[1] > go.east  # facing east
        pose = (go.north, go.east, go.altitude, math.pi / 2)
        steps.append((go.north, go.east, go.altitude))
        t.depth.rays.append(_frame(pose[:3], math.pi / 2))                     # the look ahead
    assert steps and all(s[0] == 1.0 and s[2] == 6.0 for s in steps)
    # Steps of 3 m; the last is shorter, so that the scans reach search_radius
    # ahead (20 m on with a 10 m depth range). 最后一步短一些，让扫描正好覆盖到前方的搜索半径。
    far = t.world.search_radius - DEPTH_RANGE
    expect = [3.0 * k for k in range(1, int(far // 3.0) + 1)]
    expect += [far] if far - expect[-1] > 1e-6 else []
    assert [s[1] - 2.0 for s in steps] == pytest.approx(expect)
    assert note == (f'no building within {DEPTH_RANGE:g} m all round, '
                    'nor 30.0 m ahead on the takeoff heading')


@pytest.mark.parametrize('frames', [
    [],                                                    # no frame came in
    [_frame((0.0, 0.0, 6.0), math.pi)],                    # one came in, looking the other way
])
def test_discovery_does_not_move_on_where_it_has_not_seen(frames):
    """Nothing in the way is not enough: the way itself must have been seen free."""
    t = HouseTask(world(), GutterRequest('x', 'nearest', []), (0.0, 0.0), '/tmp', FakeJudge(),
                  'x', facing=0.0)
    t.depth = _Scans(_open_ground(), rays=frames)
    skills, _, note = t.on_decide(DISCOVERY, (0.0, 0.0, 6.0, 0.0))
    assert skills is None
    assert 'seen free for only' in note


def _hinted(center, radius, max_height=7.0):
    """Return an M2 map: one house known only to lie within radius of center."""
    rough = RoughHouse('house', center, radius, max_height)
    return WorldMap('test', (), Limits(max_altitude=15, max_distance=45, no_fly=(rough.zone(),)),
                    69, 42, rough_houses=(rough,))


def _block(center, size, height, step=0.1):
    """Return points over a flat roof: what scans see of a box-shaped building from above."""
    n, e = np.meshgrid(np.arange(-size[0] / 2, size[0] / 2, step),
                       np.arange(-size[1] / 2, size[1] / 2, step))
    return np.column_stack([center[0] + n.ravel(), center[1] + e.ravel(),
                            np.full(n.size, height)])


def test_with_a_rough_position_discovery_takes_the_building_there():
    """Not the nearest building: the one in the map's circle, even with another nearer."""
    t = HouseTask(_hinted((1.0, 14.0), 7.0), GutterRequest('x', 'house', []), (0.0, 0.0),
                  '/tmp', FakeJudge(), 'x', facing=0.0)
    assert t.facing == pytest.approx(math.atan2(14.0, 1.0))      # moves on towards it
    shed = _block((8.0, 0.0), (6.0, 6.0), 4.0)                    # nearer, outside the circle
    house = _block((0.0, 15.0), (8.0, 8.0), 5.0)
    t.depth = _Scans(_open_ground(radius=20.0), shed, house)
    skills, _, note = t.on_decide(DISCOVERY, (0.0, 0.0, 6.0, 0.0))
    assert skills is None and 'no way to judge' in note           # no classifier here
    assert t.rect.center[0] == pytest.approx(0.0, abs=0.5)
    assert t.rect.center[1] == pytest.approx(15.0, abs=0.5)
    # Its unseen cells are as tall as the map says this house is at most.
    # 它没看到的格子按地图给出的这栋房屋的最高高度禁飞。
    unknown = t._unknown_cells(t._heightmap(), 0.5)
    assert unknown.cells and max(unknown.cells.values()) <= 7.0 + 1e-6


def test_with_a_rough_position_discovery_moves_on_towards_it_short_of_its_circle():
    """Out of depth range: step on towards the circle, but not into it or its margin."""
    world = _hinted((0.0, 32.0), 10.0)
    t = HouseTask(world, GutterRequest('x', 'house', []), (0.0, 0.0), '/tmp', FakeJudge(), 'x',
                  facing=0.0)                                     # faced north on the ground
    t.depth = _Scans(_open_ground(), rays=_look_around((0.0, 0.0, 6.0)))
    pose = (0.0, 0.0, 6.0, 0.0)
    steps = []
    while True:
        skills, limits, note = t.on_decide(DISCOVERY, pose)
        if skills is None:
            break
        assert check_plan(skills, limits, initial=pose[:3]).ok, note
        go = skills[0]
        pose = (go.north, go.east, go.altitude, math.pi / 2)
        steps.append(go.east)
        assert go.north == pytest.approx(0.0)                     # east, towards the circle
        t.depth.rays.append(_frame(pose[:3], math.pi / 2))
    # The circle's edge is 22 m away; 2 m margin and 0.5 m to spare.
    # 圆的边缘在 22 米处，留出 2 米安全距离和 0.5 米余量。
    assert steps == pytest.approx([3.0, 6.0, 9.0, 12.0, 15.0, 18.0, 19.5])
    assert note == 'no building seen yet within 10 m of the rough position (0.0, 32.0) ' \
        '(12.5 m away)'


def test_with_a_rough_position_part_of_the_house_will_do_once_discovery_can_go_no_closer():
    """Stopped outside the circle, the depth range may reach only part of the house."""
    t = HouseTask(_hinted((0.0, 20.0), 9.0), GutterRequest('x', 'house', []), (0.0, 0.0),
                  '/tmp', FakeJudge(), 'x', facing=math.pi / 2)
    part = _block((0.0, 12.5), (4.0, 3.0), 5.0)                   # 12 m^2 of roof in the circle
    t.depth = _Scans(_open_ground(radius=20.0), part)
    assert not t._found(t._heightmap())                           # not a whole house's area
    edge = 20.0 - 9.0 - t.world.limits.margin - 0.5               # as close as it may go
    skills, _, note = t.on_decide(DISCOVERY, (0.0, edge, 6.0, math.pi / 2))
    assert skills is None and 'no way to judge' in note           # found; no classifier here


@pytest.mark.parametrize('start, height, alt', [
    ((0.0, 0.0), 5.0, 10.0 * math.tan(math.radians(19.0))),         # lower than the drone
    ((0.0, 0.0), 8.0, 10.0 * math.tan(math.radians(19.0))),         # as tall: down too
    ((0.0, 3.0), 5.0, 6.0),                                        # outside the open column
])
def test_the_overview_is_taken_from_lower_down(start, height, alt):
    """Its whole front in the picture: the bottom edge meets the ground 1 m in front of it."""
    t = HouseTask(_hinted((1.0, 14.0), 7.0, max_height=9.0), GutterRequest('x', 'house', []),
                  (0.0, 0.0), '/tmp', FakeJudge(), 'x')
    t.classifier = _Classifier()
    t.depth = _Scans(_open_ground(radius=20.0), _block((0.0, 15.0), (8.0, 8.0), height))
    skills, limits, _ = t.on_decide(DISCOVERY, (*start, 6.0, 0.0))
    k = next(k for k, s in enumerate(skills) if isinstance(s, Decide))
    goes = [s for s in skills[:k] if isinstance(s, GoTo)]
    assert all(isinstance(s, (GoTo, TakePhoto)) for s in skills[:k])
    assert OVERVIEW in [s.label for s in skills[:k] if isinstance(s, TakePhoto)]
    assert all((g.north, g.east) == start for g in goes)          # turning on the spot
    assert all(g.altitude == pytest.approx(alt, abs=0.1) for g in goes)
    assert check_plan(skills, limits, initial=(*start, 6.0)).ok


def test_the_house_is_photographed_turning_left_to_right():
    """Left, straight at the home, right: 187 deg in front with a 69 deg camera."""
    shots = overview_shots((0.0, 0.0, 3.8), (12.0, 0.0), 69.0, 10.0)
    assert [lab for lab, _ in shots] == [OVERVIEW_LEFT, OVERVIEW, OVERVIEW_RIGHT]
    assert [math.degrees(b) for _, b in shots] == pytest.approx([-59.0, 0.0, 59.0])
    east = overview_shots((0.0, 0.0, 3.8), (0.0, 12.0), 69.0, 10.0)
    assert [math.degrees(b) for _, b in east] == pytest.approx([31.0, 90.0, 149.0])


def test_found_out_of_the_open_column_the_overview_is_taken_back_in_it_lower_down():
    """With a short depth range found 3 m on: back the way it came, then down in the column."""
    t = HouseTask(_hinted((1.0, 14.0), 7.0, max_height=9.0), GutterRequest('x', 'house', []),
                  (0.0, 0.0), '/tmp', FakeJudge(), 'x')
    t.classifier = _Classifier()
    t.depth = _Scans(_open_ground(radius=20.0), _block((0.0, 15.0), (8.0, 8.0), 5.0))
    t._record_trail((0.0, 0.0, 6.0))                      # climbed above the takeoff point
    skills, limits, _ = t.on_decide(DISCOVERY, (0.0, 3.0, 6.0, math.pi / 2))
    photo = next(k for k, s in enumerate(skills) if isinstance(s, TakePhoto))
    back, go = skills[:photo - 1], skills[photo - 1]
    assert back and all(g.altitude == 6.0 for g in back)        # level, back the way it came
    assert (back[-1].north, back[-1].east) == (0.0, 0.0)
    assert (go.north, go.east) == (0.0, 0.0) and go.look_at is not None
    assert go.altitude == pytest.approx(10.0 * math.tan(math.radians(19.0)), abs=0.1)
    assert check_plan(skills, limits, initial=(0.0, 3.0, 6.0)).ok
    # The way home after it goes not out to where the house was found. 之后回家不再绕回去。
    assert all(math.hypot(s.north, s.east) < 0.5 for s in skills[photo + 2:]
               if isinstance(s, GoTo))


def test_a_house_not_on_the_map_is_refused_before_takeoff():
    with pytest.raises(ValueError, match='no house "garage"'):
        HouseTask(_hinted((1.0, 14.0), 7.0), GutterRequest('x', 'garage', []), (0.0, 0.0),
                  '/tmp', FakeJudge(), 'x')


@pytest.mark.parametrize('height, over', [(8.0, True), (15.0, False)])
def test_discovery_does_not_move_on_towards_something_in_the_way(height, over):
    """It may look over it from higher in the open column, if that is allowed (18 m)."""
    t = HouseTask(world(), GutterRequest('x', 'nearest', []), (0.0, 0.0), '/tmp', FakeJudge(),
                  'x', facing=0.0)
    pole = [(5.0, 0.2, z) for z in np.arange(0.0, height, 0.05)]  # 5 m north, too thin for a house
    t.depth = _Scans(_open_ground(), pole)
    skills, _, note = t.on_decide(DISCOVERY, (0.0, 0.0, 6.0, 0.0))
    assert 'something 5.0 m ahead' in note
    if not over:
        assert skills is None
        return
    up = next(g for g in skills if isinstance(g, GoTo))
    assert (up.north, up.east) == (0.0, 0.0)
    assert up.altitude == pytest.approx(height + 3.5, abs=0.1)
    assert all(not isinstance(g, GoTo) or g.north == 0.0 for g in skills)   # not towards it


def _class_a(frames):
    """Return a task that flies only where seen free, after the given depth frames."""
    t = HouseTask(world(), GutterRequest('x', 'nearest', []), (0.0, 0.0), '/tmp', FakeJudge(),
                  'x', facing=0.0)
    t.survey = dataclasses.replace(t.survey, seen_free_only=True)
    t.depth = _Scans(_open_ground(), rays=frames)
    t._record_trail((0.0, 0.0, 6.0))                        # above the takeoff point
    return t


def _photo(t, label, goal, face):
    from wukong_mission.inspection import PhotoTarget
    t.targets[label] = PhotoTarget(label, 'north gutter', 1, 1, face, face, 3.0, goal)
    return Stop(goal, face, (TakePhoto(label),), label)


def test_where_a_viewpoint_is_closed_on_the_way_the_next_one_is_taken():
    """
    Something seen since the plan stands too near a viewpoint: another is planned, once.

    On tree_corner in Gazebo (20261220-005547) the spruce's top came into view on the way,
    and 2.7 m of gutter were given up with a place 2 m higher free.
    """
    from wukong_mission.inspection import PhotoTarget, Skipped
    closed, face = (8.0, 1.0, 6.0), (14.0, 0.0)

    def task(*goals):
        t = _class_a([_frame((0.0, 0.0, 6.0), 0.0)])
        t._queue, t._queue_kind = [_photo(t, 'a', closed, face)], 'inspect'
        asked = []

        def plan(target, cur, limits):
            asked.append(target.label)
            skills, targets = [], {}
            for k, g in enumerate(goals, 1):
                label = f'north gutter segment {k} of 2'
                skills += [GoTo(*g, look_at=face), TakePhoto(label, gimbal_pitch=-80.0)]
                targets[label] = PhotoTarget(label, 'north gutter', k, 2, (14.0, k - 1.0),
                                             (14.0, float(k)), 3.0, g, gimbal_pitch=-80.0)
            rest = [] if not goals else [
                Skipped('north gutter segment 2 of 2', 'north gutter', 2, (14.0, 1.0), (14.0, 2.0),
                        'no safe viewpoint that can see it')]
            return skills, targets, rest + [Skipped('return', '', 0, face, face, 'none')]
        t._plan_photos = plan
        return t, asked
    tree = HeightField((0.0, 0.0), 0.5, {(16, 8): 6.0}, 'trees and the rest (seen)', 3.2)
    limits = dataclasses.replace(world().limits, no_fly=(tree,))
    t, asked = task((8.0, 0.0, 6.0))
    skills, _, _ = t._run_queue((0.0, 0.0, 6.0, 0.0), limits, 'photos')
    assert asked == ['a'] and TakePhoto('a, part 1 of 2', gimbal_pitch=-80.0) in skills
    (label, target), = t.targets.items()
    assert label == target.label == 'a, part 1 of 2'
    assert (target.segment, target.segments) == (1, 1)
    assert [(s.label, s.segment) for s in t.skipped] == [('a, part 2 of 2', 1)]
    # A new one closed too is given up: once for each segment.
    t, asked = task(closed)
    skills, _, _ = t._run_queue((0.0, 0.0, 6.0, 0.0), limits, 'photos')
    assert asked == ['a'] and not t.targets and not any(isinstance(s, TakePhoto) for s in skills)
    assert [s.label for s in t.skipped] == ['a, part 2 of 2', 'a, part 1 of 2']
    # And with none left, or a viewpoint that is free but has no way to it, as before.
    t, asked = task()
    t._run_queue((0.0, 0.0, 6.0, 0.0), limits, 'photos')
    assert asked == ['a'] and [s.label for s in t.skipped] == ['a']
    # Two segments photographed from there: each is asked for by itself.
    for goals, taken in ((((8.0, 0.0, 6.0),), 2), ((), 0)):
        t, asked = task(*goals)
        a, b = t._queue[0], _photo(t, 'b', closed, face)
        t._queue = [dataclasses.replace(a, actions=a.actions + b.actions)]
        skills, _, _ = t._run_queue((0.0, 0.0, 6.0, 0.0), limits, 'photos')
        assert asked == ['a', 'b'] and len(t.targets) == taken
        assert [s.label for s in skills if isinstance(s, TakePhoto)] == [
            'a, part 1 of 2', 'b, part 1 of 2'][:taken]
        assert len(t.skipped) == 2


def test_class_a_flies_what_it_has_seen_and_looks_before_going_on():
    """One frame looking north: the photo there is taken; the way east must be looked at first."""
    t = _class_a([_frame((0.0, 0.0, 6.0), 0.0)])
    t._queue = [_photo(t, 'a', (8.0, 0.0, 6.0), (14.0, 0.0)),
                _photo(t, 'b', (8.0, 14.0, 6.0), (14.0, 14.0))]
    t._queue_kind = 'inspect'
    skills, _, note = t._run_queue((0.0, 0.0, 6.0, 0.0), world().limits, 'photos')
    kinds = [type(k).__name__ for k in skills]
    assert TakePhoto('a') in skills and TakePhoto('b') not in skills
    look, scan, decide = skills[kinds.index('Scan') - 1:kinds.index('Scan') + 2]
    assert decide == Decide(CONTINUE) and scan.label.startswith('way check')
    assert look.look_at[1] > look.east + 5.0                           # facing east, towards b
    assert isinstance(skills[-1], ReturnHome) and 'looking along the way to b' in note
    # Nothing new seen from there: what blocks the way is the body's front corner on
    # its left, out of that frame, so the drone looks at it once.
    # 在那里没有看到新的东西：挡路的是机体左前角，不在那个画面里，所以朝它看一次。
    skills, _, note = t.on_decide(CONTINUE, (look.north, look.east, look.altitude, math.pi / 2))
    kinds = [type(k).__name__ for k in skills]
    aside = skills[kinds.index('Scan') - 1]
    assert (aside.north, aside.east) == (look.north, look.east)
    bearing = math.degrees(math.atan2(aside.look_at[1] - aside.east,
                                      aside.look_at[0] - aside.north))
    assert 35.5 < 90.0 - bearing < 90.0                                 # north of east
    assert 'looking beside the way to b' in note
    # Nothing new seen from there either: b is skipped and the drone goes home.
    # 那里也没有看到新的东西：跳过 b，返航。
    skills, _, _ = t.on_decide(CONTINUE, (aside.north, aside.east, aside.altitude,
                                          math.radians(bearing)))
    assert [k for k in skills if isinstance(k, (TakePhoto, Scan))] == []
    assert isinstance(skills[-1], ReturnHome)
    assert [k.label for k in t.skipped] == ['b'] and 'not seen free' in t.skipped[0].reason
    assert 'b' not in t.targets


def test_class_a_checks_decisions_without_the_unseen_part_of_the_house():
    """The voxel map settles unseen space; that zone only steers the planner."""
    from wukong_mission.house_task import UNSEEN_HOUSE
    t = _class_a([])
    zones = (HeightField((0.0, 0.0), 1.0, {(10, 0): 6.0}, 'surroundings (seen)'),
             HeightField((0.0, 0.0), 1.0, {(12, 0): 18.0}, UNSEEN_HOUSE))
    lim = dataclasses.replace(world().limits, no_fly=zones)
    assert [z.name for z in t._flight_limits(lim).no_fly] == ['surroundings (seen)']
    t.survey = dataclasses.replace(t.survey, seen_free_only=False)
    assert t._flight_limits(lim) is lim


def test_class_a_climbs_on_a_slope_even_where_the_way_up_is_seen_free():
    """Seen free earlier is not seen while flying: outside the column it climbs on a slope."""
    t = _class_a([_frame((0.0, 0.0, 7.5), 0.0)])          # looking north at the way up
    planner = Planner(world().limits, home=t.start)
    cur, goal = (8.0, 0.0, 6.0), (8.0, 0.0, 9.0)
    assert t._seen_free(cur, [goal])
    way = t._route(planner, cur, goal)
    assert way[-1] == goal and len(way) > 1 and t._legal(cur, way)
    # Measuring only: straight up where it has been seen free.
    # 只用于测量：已确认为空时直接竖直爬升。
    t.explore = dataclasses.replace(t.explore, steep_seen_free=True)
    assert t._route(planner, cur, goal) == [goal]


def test_class_a_never_flies_a_steep_leg_though_seen_free_from_the_side(monkeypatch):
    """With no room for a slope it goes round by the column, not straight up where it is."""
    import wukong_mission.house_task as house_task
    t = _class_a([_frame((0.0, 0.0, 7.5), 0.0)])
    monkeypatch.setattr(house_task, 'sloped', lambda *a, **k: None)    # no room for a slope
    cur, goal = (8.0, 0.0, 6.0), (8.0, 0.0, 9.0)
    assert t._seen_free(cur, [goal])
    t._queue, t._queue_kind = [_photo(t, 'up', goal, (14.0, 0.0))], 'inspect'
    skills, _, _ = t._run_queue((*cur, 0.0), world().limits, 'photos')
    pts = [cur] + [(g.north, g.east, g.altitude) for g in skills if isinstance(g, GoTo)]
    assert (0.0, 0.0, 6.0) in pts                                       # back to the column
    assert not any(too_steep(a, b) and not (math.hypot(*a[:2]) < 1.0 and math.hypot(*b[:2]) < 1.0)
                   for a, b in zip(pts, pts[1:]))


def test_class_a_goes_home_on_slopes_too(monkeypatch):
    """The planner climbs straight up to go over something; class A's way home does not."""
    import wukong_mission.house_task as house_task
    t = _class_a([_frame((0.0, 0.0, 7.5), 0.0)])
    t._record_trail((8.0, 0.0, 6.0))
    monkeypatch.setattr(house_task, 'route_home',
                        lambda *args: [(8.0, 0.0, 9.0), (0.0, 0.0, 9.0)])
    way = t._way_home((8.0, 0.0, 6.0), Planner(world().limits, home=t.start))
    assert way[-1][:2] == (0.0, 0.0) and t._legal((8.0, 0.0, 6.0), way)


def test_class_a_changes_altitude_above_the_takeoff_point_when_that_is_shorter():
    """9.5 m down 8 m from the column needs a 26 m run there; the column is nearer."""
    t = _class_a([])
    for p in [(0.0, 0.0, 14.0), (8.0, 0.0, 14.0)]:
        t._record_trail(p)                                  # up in the column, then out
    planner = Planner(world().limits, home=t.start)
    cur = (8.0, 0.0, 14.0)
    low = Stop((8.0, 1.0, 4.5), (14.0, 1.0), (Scan('low'),), 'low')
    near = Stop((8.0, 6.0, 12.5), (14.0, 6.0), (Scan('near'),), 'near')
    assert t._by_column(planner, cur, low, t._route(planner, cur, low.goal), [])
    assert not t._by_column(planner, cur, near, t._route(planner, cur, near.goal), [])
    t._queue, t._queue_kind = [low], 'station'
    skills, _, _ = t._run_queue((*cur, 0.0), world().limits, 'survey')
    legs = [g for g in skills if isinstance(g, GoTo)]
    back = next(g for g in legs if (g.north, g.east, g.altitude) == (0.0, 0.0, 14.0))
    assert legs.index(back) < 3 and back.look_at[0] < 0.0        # straight back, facing ahead
    # Chosen once per stop, lest it go back and forth. 每个站点只主动选一次，以免来回往返。
    assert not t._by_column(planner, cur, low, t._route(planner, cur, low.goal), [])


def test_class_a_backs_out_of_the_margin_of_something_seen_only_on_arrival():
    """A wall 1 m ahead, seen only from here: back the way it came, then on."""
    t = _class_a([_frame((0.0, 0.0, 6.0), 0.0)])
    t._record_trail((4.0, 0.0, 6.0))
    t._record_trail((8.0, 0.0, 6.0))
    wall = Box(9.0, 12.0, -3.0, 3.0, 8.0, 'wall')
    limits = dataclasses.replace(world().limits, no_fly=(wall,))
    t._queue = [_photo(t, 'a', (4.0, 6.0, 6.0), (4.0, 12.0))]
    t._queue_kind = 'inspect'
    skills, lim, note = t._run_queue((8.0, 0.0, 6.0, 0.0), limits, 'photos')
    assert 'backing out' in note
    moves = [(s.north, s.east, s.altitude) for s in skills if isinstance(s, GoTo)]
    # Out the shorter way: a step back, rather than 4 m back along the trail.
    # 取较短的路出来：后退一步，而不是沿来路退 4 米。
    out = next(m for m in moves if m != (8.0, 0.0, 6.0))
    assert out[0] < 8.0 and math.dist(out, (8.0, 0.0, 6.0)) < 4.0
    assert not wall.inflated(world().limits.margin).contains(*out)
    assert t.trail[-1] == out                                   # the way home starts there
    assert check_plan(skills, lim, initial=(8.0, 0.0, 6.0)).ok


def test_class_a_steps_straight_out_where_the_way_back_passes_nearer():
    """
    A corner seen only on arrival, 1.4 m off; the way back passes 1 m from it: straight out.

    tree_corner in Gazebo: round the neighbour's far side, more of it seen there
    put the drone within its margin, and the way back along its trail came nearer
    its corner, seen since: every plan was refused, and it landed. Gazebo 的
    tree_corner：绕到邻居远侧，在那里看到更多的邻居，飞机落进其余量；沿来路退出又会更靠近
    后来看到的墙角：所有计划都被拒绝，飞机降落。
    """
    t = _class_a(_look_around((4.0, 0.0, 6.0)) + _look_around((8.0, 0.0, 6.0))
                 + _look_around((8.0, 4.0, 6.0)))               # seen on the way
    for p in [(4.0, 0.0, 6.0), (8.0, 0.0, 6.0), (8.0, 4.0, 6.0)]:
        t._record_trail(p)
    corner = HeightField((0.0, 0.0), 0.5, {(i, j): 8.0 for i in range(18, 24)    # N 9..12
                                           for j in range(0, 6)}, 'buildings (seen)')  # E 0..3
    limits = dataclasses.replace(world().limits, no_fly=(corner,))
    planner = Planner(limits, home=t.start)
    back = back_along(t.trail, (8.0, 4.0, 6.0), planner.segment_free)
    assert back[0] == (8.0, 0.0, 6.0)
    assert not check_plan([GoTo(*p) for p in back] + [Land()], limits,
                          initial=(8.0, 4.0, 6.0)).ok              # nearer the corner
    t._queue = [_photo(t, 'a', (4.0, 8.0, 6.0), (4.0, 12.0))]
    t._queue_kind = 'inspect'
    skills, lim, note = t._run_queue((8.0, 4.0, 6.0, 0.0), limits, 'photos')
    assert 'backing out' in note
    moves = [(s.north, s.east, s.altitude) for s in skills if isinstance(s, GoTo)]
    out = next(m for m in moves if m != (8.0, 4.0, 6.0))
    assert math.dist(out, (8.0, 4.0, 6.0)) < 1.0 and out[2] == 6.0
    assert not corner.inflated(2.0).contains(*out)
    assert t.trail[-1] == out
    assert TakePhoto('a') in skills
    assert check_plan(skills, lim, initial=(8.0, 4.0, 6.0)).ok


def test_class_a_goes_on_round_from_where_it_backs_out_of_a_margin(monkeypatch):
    """
    A roof seen only on arrival, 1.6 m below: the next station is planned from outside its margin.

    tree_corner in Gazebo: halfway to a station over the neighbour's eave, its
    roof was seen just beside and below. That station was rightly skipped, but
    every other station, every photo and the way home were then planned from
    inside the margin, and all refused. Gazebo 的 tree_corner：飞往邻居屋檐上方的站点
    途中，看到其屋面就在旁边稍下方。那个站点被合理地跳过，但其余站点、所有照片和回家路线随后
    都从余量以内规划，全被拒绝。
    """
    t = _class_a(_look_around((0.0, 0.0, 6.0)))
    t.trail = [(0.0, 0.0, 6.0), (4.0, -6.0, 6.0), (8.0, -8.0, 6.0)]
    roof = Box(7.0, 12.0, -12.0, -6.5, 4.4, 'surroundings (seen)')      # the neighbour's
    limits = dataclasses.replace(world().limits, no_fly=(roof,))
    monkeypatch.setattr(t, '_survey_limits', lambda hm: limits)
    monkeypatch.setattr(t, '_roof_look', lambda *args: None)
    t.rect = t.full_rect = Rectangle((16.0, 4.0), 10.0, 8.0, 90.0)       # the house, east of it
    t.anchor, t.building_top = (16.0, 4.0), 6.0
    hm = type('HeightMapStub', (), {'ground_level': 0.0})()
    here = (8.0, -8.0, 6.0, 0.0)
    planner = Planner(limits, home=t.start)
    assert any(z.contains(*here[:3]) for z in planner.zones)
    assert t._plan_start(here, planner) == (4.0, -6.0, 6.0)
    skills, lim, note = t._next_station(here, hm)
    assert t.ring == 'high' and t.stations == 1 and 'backing out' in note
    # The way round is counted from where it was: backing out retraces it.
    # 绕行角度从原来所在处算：退出是走回头路。
    assert t._station_from[1] == pytest.approx(t._angle(here))
    moves = [(g.north, g.east, g.altitude) for g in skills if isinstance(g, GoTo)]
    assert (4.0, -6.0, 6.0) in moves[:2]                     # out of the margin first
    assert check_plan(skills, lim, initial=here[:3]).ok


def test_a_station_in_a_tree_s_margin_moves_aside_and_keeps_clear_of_it(monkeypatch):
    """
    The next ring station is in a tree's margin: the station moves along, further from it.

    tree_front in Gazebo: a bare tree and a street light refused every station in
    front of the house, though there was room between them, and most of the front
    gutter was not found. A moved station keeps station_clear more from the tree:
    past what was seen of a crown may be twigs not seen.
    """
    from wukong_mission.house_task import SEEN_OTHER, SurveyConfig
    t = _class_a(_look_around((0.0, 0.0, 6.0)))
    t.rect = t.full_rect = Rectangle((20.0, 0.0), 14.0, 10.0, 90.0)   # north 15..25
    t.anchor, t.building_top = (20.0, 0.0), 6.0
    t.ring, t.stations, t.progress = 'low', 3, 0.5
    cells = {(int(np.floor(n / 0.5)), int(np.floor(e / 0.5))): 10.0         # 1 m round (8, 2.5)
             for n in np.arange(7.0, 9.0, 0.25) for e in np.arange(1.5, 3.5, 0.25)
             if math.hypot(n - 8.0, e - 2.5) <= 1.0}
    tree = HeightField((0.0, 0.0), 0.5, cells, SEEN_OTHER, margin=3.0)
    limits = dataclasses.replace(world().limits, no_fly=(tree,))
    monkeypatch.setattr(t, '_survey_limits', lambda hm: limits)
    monkeypatch.setattr(t, '_roof_look', lambda *args: None)
    planner = Planner(limits, home=t.start)
    assert not planner.free((8.0, 0.0, 4.5))                  # the next station, in front
    hm = type('HeightMapStub', (), {'ground_level': 0.0})()
    t._next_station((8.0, 7.0, 4.5, math.pi), hm)                 # from the one before it
    goal = t._queue[0].goal
    assert goal[2] == 4.5 and 8.0 <= goal[0] <= 11.0               # at most 3 m nearer
    assert -4.5 <= goal[1] < 0.0                                  # along the front, not past
    clear = SurveyConfig().station_clear                          # 1.5 m more than 3 m
    assert math.hypot(goal[0] - 8.0, goal[1] - 2.5) >= 1.0 + 3.0 + clear
    assert t._queue[0].face[0] == pytest.approx(15.0)             # faces the front wall


def test_a_bare_crown_keeps_more_while_surveying():
    """
    Surveying, a bare crown keeps bare_clear more than tree_margin; a dense one does not.

    tree_front in Gazebo: a high ring station 3.3 m from what had been seen of
    the bare tree hovered 2.7 m from its twigs, 2 cm thick and never seen. The
    photos, planned once the crown has been seen from all round, keep
    tree_margin.
    """
    from wukong_mission.house_task import SEEN_BARE
    from wukong_perception.heightmap import HeightMap
    t = HouseTask(world(), GutterRequest('x', 'nearest', []), (0.0, 0.0), '/tmp', FakeJudge(),
                  'x', facing=0.0)
    top = np.full((150, 150), np.nan)
    hm = HeightMap((0.0, 0.0), 0.2, top, 0.0)
    for deg in range(0, 360, 45):                    # a bare tree at (12, 12): eight branches
        for r in np.arange(0.0, 4.2, 0.1):
            a = math.radians(deg)
            top[hm.cell(12.0 + r * math.cos(a), 12.0 + r * math.sin(a))] = 7.0 + 0.8 * r
    for i in range(150):                             # a spruce at (24, 24), 4 m round
        for j in range(150):
            r = math.hypot((i + 0.5) * 0.2 - 24.0, (j + 0.5) * 0.2 - 24.0)
            if r <= 4.0:
                top[i, j] = 16.0 - 3.0 * r
    tree, clear = t.world.limits.tree_margin, t.survey.bare_clear
    surveying = t._seen_zones(hm, clear)
    assert [z.margin for z in surveying if z.name == SEEN_BARE] == [tree + clear]
    by_bare = (12.0 - 4.2 - 4.0, 12.0, 9.0)            # 4 m from the branch tip seen
    by_spruce = (24.0 - 4.0 - 4.0, 24.0, 9.0)          # 4 m from the spruce
    planner = Planner(t._limits(surveying), home=t.start)
    assert not planner.free(by_bare) and planner.free(by_spruce)
    assert Planner(t._limits(t._seen_zones(hm)), home=t.start).free(by_bare)


def _branch(at, cam=(0.0, 0.0, 6.0)):
    """Return a depth frame from cam whose rays end on a short upright branch at (north, east)."""
    ends = np.array([(at[0], at[1], z) for z in np.arange(5.6, 6.5, 0.2)])
    return tuple(cam), ends, np.ones(len(ends), bool)


def _bare(cells, margin=3.0):
    from wukong_mission.house_task import SEEN_BARE
    return HeightField((0.0, 0.0), 0.5, {c: 9.0 for c in cells}, SEEN_BARE, margin=margin)


def test_a_bare_crown_s_side_seen_only_in_flight_keeps_its_margin():
    """
    A branch of a bare crown seen only in flight keeps its margin, though the 1.5 m swept is free.

    tree_front offline: flying south between two stations along the bare
    crown's east side, the frames on the way saw its branches; the scans there
    faced the house, the no-fly zones were made of the scans, and a way check
    came 2.5 m from the branches, 5.4 m from every zone.
    """
    from wukong_mission.house_task import SEEN_BARE
    t = _class_a(_look_around((0.0, 0.0, 6.0)) + [_branch((4.5, 1.5))])
    crown = _bare([(9, 8), (9, 9)])                           # N 4.5..5, E 4..5
    limits = dataclasses.replace(world().limits, no_fly=(crown,))
    t._queue = [_photo(t, 'a', (8.0, -1.0, 6.0), (14.0, -1.0))]
    t._queue_kind = 'inspect'
    skills, lim, _ = t._run_queue((0.0, 0.0, 6.0, 0.0), limits, 'photos')
    assert TakePhoto('a') in skills
    assert [(z.name, z.margin) for z in lim.no_fly] == [(SEEN_BARE, 3.0)] * 2
    cur = (0.0, 0.0, 6.0)
    for g in (s for s in skills if isinstance(s, GoTo)):
        for k in range(21):                   # on main the way passed 2.77 m from it
            p = [cur[i] + (getattr(g, a) - cur[i]) * k / 20
                 for i, a in enumerate(('north', 'east', 'altitude'))]
            assert math.hypot(p[0] - 4.5, p[1] - 1.5) > 3.0
        cur = (g.north, g.east, g.altitude)
    assert check_plan(skills, lim, initial=(0.0, 0.0, 6.0)).ok


def test_what_is_seen_in_flight_of_a_bare_crown_or_a_neighbour_is_taken_in():
    """
    What a bare crown or a building off the house nearest along what was seen is theirs.

    A roof edge seen only in flight, one end by the bare crown and one by the
    house: the crown's end keeps the crown's margin; the house's end keeps 2 m from
    a metre out, and within it nothing new (the frames in flight are not lined up
    as the scans are). The neighbour's front, seen only in flight, keeps 2 m: in
    Gazebo the way to a tree_corner station stopped over it, 1.6 m from it. A post
    by itself, a dense crown's side, the ground: nothing new.
    """
    from wukong_mission.house_task import SEEN_BARE, SEEN_BUILDINGS, SEEN_OTHER
    from wukong_perception.voxels import VoxelMap
    t = _class_a([])
    roofs = {(i, j): 6.0 for i in range(20, 30) for j in range(-6, 6)}          # N 10..15
    roofs.update({(i, j): 6.0 for i in range(20, 30) for j in range(-18, -14)})  # E -9..-7
    built = HeightField((0.0, 0.0), 0.5, roofs, SEEN_BUILDINGS)
    t.full_rect = Rectangle((12.5, 0.0), 5.0, 6.0, 0.0)          # the house's outline
    bare = _bare([(8, 0)], margin=4.5)                        # N 4..4.5
    spruce = HeightField((0.0, 0.0), 0.5, {(40, -20): 12.0}, SEEN_OTHER, margin=3.0)
    t.voxels = VoxelMap(t.start)
    hits = [(n, 0.1, 3.1) for n in np.arange(6.1, 9.6, 0.25)]  # N 6..9.6, between them
    hits += [(n, -8.1, 5.1) for n in np.arange(6.6, 10.0, 0.25)]  # the neighbour's front
    hits += [(20.1, -8.5, 8.0), (0.1, -11.0, 3.1), (0.1, -14.0, 0.3)]  # spruce, post, ground
    for p in hits:
        t.voxels.add_rays((0.0, 0.0, 6.0), np.array([p]), np.array([True]))
    zones = {z.name: z for z in t._seen_in_flight((built, bare, spruce), ground=0.0)}
    assert set(zones) == {SEEN_BARE, SEEN_BUILDINGS}
    side, front = zones[SEEN_BARE], zones[SEEN_BUILDINGS]
    north = [side.origin[0] + i * side.res for i, _ in side.cells]
    assert side.margin == 4.5 and min(north) == pytest.approx(6.0) and max(north) < 8.0
    assert front.margin is None                                   # the buildings' 2 m
    at = [(front.origin[0] + i * front.res, front.origin[1] + j * front.res)
          for i, j in front.cells]
    assert {round(e, 2) for _, e in at} == {-8.25, 0.0}
    assert min(n for n, e in at if e < -8.0) == pytest.approx(6.5)        # the neighbour's
    house_end = [n for n, e in at if e == 0.0]
    assert min(house_end) == pytest.approx(7.25) and max(house_end) < 9.0  # 1 m off the house
    t.full_rect = None                                            # no house yet: no neighbour
    assert [z.name for z in t._seen_in_flight((built, bare, spruce), ground=0.0)] == [SEEN_BARE]
    assert t._seen_in_flight((built, spruce), ground=0.0) == ()


def test_a_dense_crown_is_as_tall_as_it_was_seen_in_flight():
    """
    Seen over the crown: the crown, with its margin; beside it, nothing new.

    In Gazebo (tree_corner, 20261219-233819) the scans had the spruce 14 m tall and the
    frames on the way 16 m: a photo from above was taken 2.6 m from its tip.
    """
    from wukong_mission.house_task import SEEN_OTHER
    from wukong_perception.voxels import VoxelMap
    t = _class_a([])
    spruce = HeightField((0.0, 0.0), 0.5, {(i, j): 14.0 for i in range(18, 22)
                                           for j in range(-22, -18)}, SEEN_OTHER, margin=3.0)
    t.voxels = VoxelMap(t.start)
    tip = [(10.1, -9.9, z) for z in (14.1, 14.6, 15.1, 15.6, 15.9)]
    for p in tip + [(10.1, -7.8, 8.0)]:               # and a branch 1.2 m out of its side
        t.voxels.add_rays((0.0, 0.0, 20.0), np.array([p]), np.array([True]))
    top, = t._seen_in_flight((spruce,), ground=0.0)
    assert top.name == SEEN_OTHER and top.margin == 3.0
    assert top.height_at(10.1, -9.9) == pytest.approx(16.0, abs=0.15) and len(top.cells) == 1
    beside = (11.0, -7.9, 17.4)                     # clear of 14 m and 3 m, not of the tip
    assert not spruce.inflated(3.0).contains(*beside)
    assert top.inflated(3.0).contains(*beside)


def test_a_side_view_is_kept_from_the_edge_of_another_building_only():
    """The survey's 0.5 m cells and the voxels' 0.25 m ones, side by side: their outline."""
    from wukong_mission.house_task import _edges
    survey = [(n * 0.5 + 0.25, e * 0.5 + 0.25, 5.0) for n in range(10) for e in range(10)]
    flight = [(n * 0.25 + 0.125, 5.0 + e * 0.25 + 0.125, 5.5) for n in range(20)
              for e in range(20)]
    edge = _edges(np.array(survey + flight))
    assert len(edge) == 2 * 10 + 2 * 20 - 4                  # round a 10 x 20 block of cells
    assert not any(1.0 < n < 4.0 and 1.0 < e < 9.0 for n, e, _ in edge)
    assert max(z for _, _, z in edge) == 5.5


def test_a_crown_by_another_building_may_hide_its_edge():
    """Within the tree margin of a neighbour's edge, a crown stands for it, at its eave."""
    from wukong_mission.house_task import HouseTask, SEEN_OTHER
    low = [(14.75, -8.75, 5.5), (15.25, -8.75, 5.6), (16.0, -12.0, 7.2)]    # by the crown
    tall = [(n, -30.0, 11.5) for n in np.arange(5.0, 20.0, 0.5)]           # another, 17 m off
    edge = np.array(low + tall)
    spruce = HeightField((0.0, 0.0), 0.5, {(i, j): 16.0 for i in range(14, 26)   # N 7..13
                                           for j in range(-22, -10)}, SEEN_OTHER, 3.0)
    house = HeightField((0.0, 0.0), 0.5, {(i, j): 8.0 for i in range(24, 44)     # N 12..22
                                          for j in range(-13, 12)}, 'the house')
    hidden = HouseTask._against(edge, [spruce], house.inflated(1.0))
    assert len(hidden) and set(hidden[:, 2]) <= {5.5, 5.6, 7.2}   # the near one's, not 11.5
    assert min(hidden[:, 2]) == 5.5                                # its eave
    near = np.hypot(hidden[:, None, 0] - edge[None, :, 0], hidden[:, None, 1] - edge[None, :, 1])
    assert near.min(axis=1).max() <= 3.0                           # the tree margin
    assert not any(house.inflated(1.0).contains(n, e, z) for n, e, z in hidden)
    assert not len(HouseTask._against(edge[:0], [spruce], house.inflated(1.0)))  # no neighbour


def test_a_station_moved_aside_stays_within_a_townhouse_window():
    """At a party wall the ring stops; a station moved from there does not go on past it."""
    from wukong_mission.house_task import SEEN_OTHER
    t = _row_task(Rectangle((16.0, 0.0), 32.5, 10.0, 90.0), ((16.0, -3.25), (16.0, 3.25)))
    w = t.rect
    assert t._ring_end_offsets(7.0) == (0.0, 0.0)               # a middle unit's window
    at = w.to_ne(w.length / 2, -w.width / 2 - 7.0)               # the ring's corner there
    c = w.to_ne(w.length / 2 - 2.0, -w.width / 2 - 7.0)          # a tree beside it
    cells = {(int(np.floor(n / 0.5)), int(np.floor(e / 0.5))): 10.0
             for n in np.arange(c[0] - 1.0, c[0] + 1.0, 0.25)
             for e in np.arange(c[1] - 1.0, c[1] + 1.0, 0.25)
             if math.hypot(n - c[0], e - c[1]) <= 1.0}
    limits = dataclasses.replace(world().limits, no_fly=(
        HeightField((0.0, 0.0), 0.5, cells, SEEN_OTHER, margin=3.0),))
    planner = Planner(limits, home=t.start)
    assert not planner.free((*at, 4.5))
    moved = t._station_near(t._wider(planner), at, 4.5, 7.0)
    assert moved is None or abs(w.to_uv(moved[0])[0]) <= w.length / 2 + 1e-6


def test_class_a_cuts_the_corners_of_the_way_home_where_it_may_fly_straight():
    """Seen free, not too steep and clear: straight home; a house in the way keeps the corner."""
    t = _class_a(_look_around((0.0, 0.0, 7.5)))
    way = [(8.0, 4.0, 7.0), (0.0, 4.0, 7.0), (0.0, 0.0, 7.0)]   # within a 10 m depth range
    clear = Planner(world().limits, home=(0.0, 0.0))
    assert t._corners_cut((8.0, 0.0, 7.0), way, clear) == [(0.0, 0.0, 7.0)]
    house = Box(3.0, 5.0, -1.0, 1.0, 8.0, 'house')
    walled = Planner(dataclasses.replace(world().limits, no_fly=(house,)), home=(0.0, 0.0))
    assert t._corners_cut((8.0, 0.0, 7.0), way, walled) == way


def test_class_a_goes_home_another_way_than_a_leg_flown_before_now_too_near_something():
    """
    The trail back climbs a slope now within the margin of a corner seen since: level home.

    row_end at 10 m in Gazebo: the way home went back up the slope flown from
    the high ring, the plan check rejected the step, and the mission held.
    """
    t = _class_a(_look_around((0.0, 0.0, 6.0)))         # seen free within 10 m of home
    # Out high, down a slope to (6, 2, 6), then on beyond what the look-around saw,
    # so the planned way home is not seen free and the trail is followed back.
    # 先高飞出去，沿坡下到 (6, 2, 6)，再飞到环视没看到的地方：规划的回家路线未确认为空，沿来路返回。
    t.trail = [(0.0, 0.0, 9.5), (-1.0, -7.0, 9.5), (6.0, 2.0, 6.0), (12.0, 6.0, 6.0)]
    corner = Box(1.5, 3.5, -4.0, -2.5, 8.0, 'corner seen since')
    planner = Planner(dataclasses.replace(world().limits, no_fly=(corner,)), home=(0.0, 0.0))
    end = (12.0, 6.0, 6.0)
    assert not planner.segment_free((6.0, 2.0, 6.0), (-1.0, -7.0, 9.5))   # the slope flown
    way = t._way_home(end, planner, [])
    assert way == [(6.0, 2.0, 6.0), (0.0, 0.0, 6.0)]    # then level to the open column
    legs = list(zip([end] + way[:-1], way))
    assert all(planner.segment_free(a, b) for a, b in legs)


def test_class_a_goes_home_along_a_leg_flown_now_too_near_something_when_no_other_way():
    """
    No other way home seen free: back along the trail, past the margin of what was seen since.

    tree_corner in Gazebo (2026-12-15): walls taken for bare crowns late in the survey
    put 4.5 m over the trail; the step was rejected, and the drone held, then flew
    that trail home without a photo. Mission holds a leg flown to what was seen
    itself, not to its margin (check_plan).
    """
    t = _class_a(_look_around((30.0, 30.0, 6.0)))       # nothing seen free near the way
    logs = []
    t.log = logs.append
    t.trail = [(0.0, 0.0, 6.0), (6.0, 0.0, 6.0), (12.0, 0.0, 6.0)]
    corner = Box(5.0, 7.0, 1.0, 2.5, 8.0, 'corner seen since')      # 1 m east of the trail
    planner = Planner(dataclasses.replace(world().limits, no_fly=(corner,)), home=(0.0, 0.0))
    end = (12.0, 0.0, 6.0)
    assert not planner.segment_free(end, (6.0, 0.0, 6.0))
    way = t._way_home(end, planner, [])
    assert way == [(6.0, 0.0, 6.0), (0.0, 0.0, 6.0)]
    assert len(logs) == 1 and 'keeps to the trail flown' in logs[0]
    skills = [GoTo(*p) for p in way] + [Land()]
    limits = t._flight_limits(planner.limits)
    assert check_plan(skills, limits, initial=end, flown=t.trail).ok        # as Mission checks
    assert not check_plan(skills, limits, initial=end).ok                   # not unflown
    # Through the corner itself there is no way. 穿过那个角本身就没有路。
    on_it = Planner(dataclasses.replace(world().limits, no_fly=(
        Box(5.0, 7.0, -0.5, 0.5, 8.0, 'corner seen since'),)), home=(0.0, 0.0))
    logs.clear()
    way = t._way_home(end, on_it, [])
    assert 'fails the check' in logs[0]
    assert not check_plan([GoTo(*p) for p in way] + [Land()], t._flight_limits(on_it.limits),
                          initial=end, flown=t.trail).ok


def test_class_a_goes_home_round_a_leg_flown_before_and_rejoins_the_way(monkeypatch):
    """
    No planned way home seen free: round the leg now too near, on to above the takeoff point.

    tree_front in Gazebo: the trail went down a slope that a street light's lamp,
    seen only later, put within the tree margin. With no way home passing the
    check, every plan was refused and the drone landed where it was.
    """
    from wukong_flight.skills import Cylinder
    t = _class_a(_look_around((0.0, 0.0, 6.0)))
    monkeypatch.setattr(t, '_planned_home', lambda *args: None)     # level home not seen free
    monkeypatch.setattr(t, '_seen_free', lambda *args: True)        # any way round is
    t.trail = [(0.0, 0.0, 6.0), (-4.0, -1.0, 7.0), (-3.5, -9.0, 4.5), (5.0, -14.0, 4.5)]
    lamp = Cylinder((-1.5, -5.5), 0.3, 8.5, 'lamp seen since', margin=3.0)
    limits = dataclasses.replace(world().limits, no_fly=(lamp,))
    planner = Planner(limits, home=(0.0, 0.0))
    assert not planner.segment_free((-3.5, -9.0, 4.5), (-4.0, -1.0, 7.0))   # the slope flown
    end = (5.0, -14.0, 4.5)
    way = t._way_home(end, planner, [])
    assert (-4.0, -1.0, 7.0) not in way and way[-1] == (0.0, 0.0, 6.0)
    skills = [GoTo(*p) for p in way] + [ReturnHome()]
    assert check_plan(skills, limits, initial=end).ok
    assert t._legal(end, way)


def test_class_a_goes_home_along_a_leg_flown_that_the_site_prior_placed_again_comes_near(
        monkeypatch):
    """
    A margin of the site prior moved over the trail: back along it all the same, as flown.

    The owner's scene in Gazebo: placed again by more of what was measured, the prior
    moved a neighbour's chimney and grew its margin over a leg flown 4.3 m from it; with
    no other way seen free, every plan was refused and the survey ended. A thing seen
    there still sends the way home round the leg, as before.
    """
    from wukong_mission.prior import PRIOR_OTHER
    t = _class_a(_look_around((0.0, 0.0, 6.0)))
    monkeypatch.setattr(t, '_planned_home', lambda *args: None)     # level home not seen free
    monkeypatch.setattr(t, '_seen_free', lambda *args: True)        # any way round is
    t.trail = [(0.0, 0.0, 6.0), (-4.0, -1.0, 7.0), (-3.5, -9.0, 4.5), (5.0, -14.0, 4.5)]
    end = (5.0, -14.0, 4.5)

    def chimney(prior):                                  # N -1.75..-1.25, E -5.75..-5.25
        return HeightField((-1.75, -5.75), 0.5, {(0, 0): 8.5}, PRIOR_OTHER, margin=3.0,
                           prior=prior)

    limits = dataclasses.replace(world().limits, no_fly=(chimney(True),))
    planner = Planner(limits, home=(0.0, 0.0))
    assert not planner.segment_free((-3.5, -9.0, 4.5), (-4.0, -1.0, 7.0))   # the slope flown
    way = t._way_home(end, planner, [])
    assert (-3.5, -9.0, 4.5) in way and (-4.0, -1.0, 7.0) in way           # as flown
    skills = [GoTo(*p) for p in way] + [ReturnHome()]
    assert check_plan(skills, limits, initial=end, flown=t.trail).ok        # as Mission checks
    assert not check_plan(skills, limits, initial=end).ok
    seen = dataclasses.replace(world().limits, no_fly=(chimney(False),))
    way = t._way_home(end, Planner(seen, home=(0.0, 0.0)), [])
    assert (-4.0, -1.0, 7.0) not in way and way[-1] == (0.0, 0.0, 6.0)      # round it
    assert check_plan([GoTo(*p) for p in way] + [ReturnHome()], seen, initial=end,
                      flown=t.trail).ok


def test_what_is_not_a_building_is_put_on_the_survey_maps_grid_as_high_as_it_was_seen():
    """The rest and bare crowns, over the coarser zones' cells; buildings left out (_over)."""
    hm = HeightMap((0.0, 0.0), 0.2, np.full((10, 10), np.nan), ground_level=1.0)
    zones = (HeightField((0.0, 0.0), 0.5, {(1, 1): 9.0}, SEEN_BUILDINGS),
             HeightField((0.0, 0.0), 0.5, {(0, 0): 4.0, (1, 0): 5.0}, SEEN_OTHER),
             HeightField((0.0, 0.0), 0.5, {(0, 0): 6.0}, SEEN_BARE))
    over = HouseTask._over(hm, zones)
    # Heights above the map's ground; the higher where two zones hold a cell.
    # Zone cell (0, 0) holds the map's cells with centres north and east of 0..0.5 m.
    assert over[0, 0] == pytest.approx(5.0) and over[1, 1] == pytest.approx(5.0)
    assert over[2, 0] == pytest.approx(4.0) and over[4, 1] == pytest.approx(4.0)
    assert np.isnan(over[0, 3]) and np.isnan(over[6, 0])
    assert np.isnan(over[3, 3])                                        # the building's


def test_class_a_rejoins_the_way_home_straight_where_the_planner_keeps_more_than_the_margin(
        monkeypatch):
    """
    Stepped just out of a margin: home straight along its edge, as the check measures it.

    The owner's scene in Gazebo: at the roof ring's back corner a margin was seen
    beside the trail; the step out of it ended just clear, the planner (a cell's
    diagonal more than the margin) refused the straight leg back along its edge,
    its way round crossed space never seen, and every plan was refused.
    """
    from wukong_mission.house_task import _in_margin, _leg_errors, SEEN_BARE
    t = _class_a([_frame((6.0, 0.0, 6.0), 0.0), _frame((12.0, 0.0, 6.0), math.pi)])
    for p in [(6.0, 0.0, 6.0), (12.0, 0.0, 6.0)]:            # flown north
        t._record_trail(p)
    # Seen at the end, beside the last leg: a roof's edge taken for a bare crown.
    edge = HeightField((0.0, 0.0), 0.5, {(i, j): 4.0 for i in range(16, 28) for j in range(9, 11)},
                       SEEN_BARE, margin=4.5)                # N 8..14, E 4.5..5.5
    limits = dataclasses.replace(world().limits, no_fly=(edge,))
    planner = Planner(limits, home=t.start)
    cur = (12.0, 0.0, 6.0)
    assert _in_margin(planner, cur)
    t._update_voxels()                                      # as _run_queue does first
    out = t._back_out(cur, planner)
    end = out[-1]
    assert len(out) == 1 and not _in_margin(planner, end)   # a step out, just clear
    home = (0.0, 0.0, 6.0)
    assert not planner.segment_free(end, home)              # within the planner's slack
    assert not _leg_errors(t._flight_limits(limits), t.start, end, home)
    monkeypatch.setattr(t, '_planned_home', lambda *args: None)     # no way home seen free
    monkeypatch.setattr(planner, 'path', lambda *args: None)        # nor a way round
    way = t._way_home(end, planner, [])
    assert cur not in way and way[-1] == home
    assert check_plan([GoTo(*p) for p in way] + [ReturnHome()], limits, initial=end).ok
    assert t._seen_free(end, way) and t._legal(end, way)


def test_a_way_cut_short_ends_where_its_last_leg_passes_the_check_on_its_own():
    """The cut leg is checked at other points than the whole one was: pull its end back."""
    wall = Box(11.0, 13.0, -3.0, 3.0, 8.0, 'wall')                  # margin from 9 m north
    planner = Planner(dataclasses.replace(world().limits, no_fly=(wall,)), home=(0.0, 0.0))
    cur = (0.0, 0.0, 6.0)
    assert HouseTask._checked_part(cur, [(4.0, 0.0, 6.0), (10.0, 0.0, 6.0)], planner) == \
        [(4.0, 0.0, 6.0), (8.75, 0.0, 6.0)]
    assert HouseTask._checked_part(cur, [(4.0, 0.0, 6.0)], planner) == [(4.0, 0.0, 6.0)]
    assert HouseTask._checked_part((9.5, 0.0, 6.0), [(10.0, 0.0, 6.0)], planner) == []


def test_class_a_goes_home_along_the_trail_only_as_far_as_the_open_column():
    """Above the takeoff point since, then round the house again: home from the column."""
    t = _class_a([])
    t.trail += [(10.0, 0.0, 6.0), (10.0, 10.0, 6.0), (0.5, 0.5, 6.0)]
    way = t._way_home((0.5, -5.0, 6.0), Planner(world().limits, home=(0.0, 0.0)), [])
    assert way == [(0.5, 0.5, 6.0), (0.0, 0.0, 6.0)]


def _row_front(depth_rays=()):
    """Return a class A task that has seen a row's front 3 m only, and its height map."""
    from wukong_perception.heightmap import building_rectangle, buildings, HeightMap
    n, e = np.meshgrid(np.arange(-2.0, 10.4, 0.1), np.arange(-12.0, 12.0, 0.1))
    ground = np.column_stack([n.ravel(), e.ravel(), np.zeros(n.size)])
    far = [(30.0, -12.0, 0.0), (30.0, 12.0, 0.0)]       # the grid reaches past the roof
    hm = HeightMap.from_points(np.vstack([_block((12.0, 0.0), (3.0, 20.0), 6.8), ground, far]),
                               res=0.2)
    t = _class_a(list(depth_rays))
    t.is_row = True
    t.full_rect = t.rect = building_rectangle(hm, buildings(hm, (0.0, 0.0), min_height=2.5)[0])
    t.building_top = 6.8 + hm.ground_level
    return t, hm, Planner(t._survey_limits(hm), home=t.start)


def test_before_going_over_a_roof_not_all_seen_class_a_looks_across_it_from_above():
    t, hm, planner = _row_front()
    here, goal = (2.0, 0.0, 7.9), (24.0, 0.0, 7.9)
    (n, e, alt), face = t._roof_look(here, goal, hm, planner)
    assert 10.5 <= n <= 11.5 and e == pytest.approx(0.0)   # over the seen roof, near its front
    assert alt == pytest.approx(6.8 + 2.0 + 0.5)            # margin and half a metre above
    assert face == (24.0, 0.0)
    assert not any(z.contains(n, e, alt) for z in planner.zones)
    t._roof_looks.append((n, e, alt))
    assert t._roof_look(here, goal, hm, planner) is None    # looked from there already
    assert t._roof_look((10.0, 0.0, 9.3), goal, hm, planner) is None   # as near already


def test_a_roof_looked_over_from_above_needs_no_look():
    t, hm, planner = _row_front([_frame((10.0, 0.0, 9.3), 0.0)])
    assert t._roof_look((2.0, 0.0, 7.9), (24.0, 0.0, 7.9), hm, planner) is None


@pytest.mark.parametrize('end_unit, east_end', [(True, 13.0 + 1.0), (False, 13.0 + 15.0)])
def test_an_end_unit_row_does_not_go_on_past_its_own_end(end_unit, east_end):
    """Unseen cells reach 15 m past each end of a row, but only a metre past an end unit's end."""
    from wukong_perception.heightmap import HeightMap
    row = Rectangle((15.0, 0.0), 26.0, 10.0, 90.0)            # east -13 .. +13
    t = _row_task(row, ((10.0, 6.5), (10.0, 13.0)) if end_unit else ((10.0, -3.25), (10.0, 3.25)))
    t.house.end_unit = end_unit
    hm = HeightMap.from_points(np.array([[-10.0, -45.0, 0.0], [45.0, 45.0, 0.0]]), res=0.2)
    cells = t._unknown_cells(hm, 0.5).cells
    east = [hm.origin[1] + (j + 0.5) * 0.5 for _, j in cells]
    assert max(east) == pytest.approx(east_end, abs=0.5)
    assert min(east) == pytest.approx(-13.0 - 15.0, abs=0.5)  # the row goes on westwards


def test_a_tree_against_the_house_is_no_part_of_it_but_still_in_the_way():
    # The building no longer takes the crown in (heightmap.roof_cells); the planner's
    # no-fly zones must. 树冠不再算作建筑的一部分，但必须仍在规划器的禁飞区里。
    from wukong_perception.heightmap import building_rectangle, buildings, HeightMap
    rng = np.random.default_rng(0)
    a, t = rng.uniform(0, 2 * math.pi, 6000), np.sqrt(rng.uniform(0, 1, 6000)) * 2.0
    crown = np.column_stack([9.0 + t * np.cos(a), -5.0 + t * np.sin(a),
                             12.0 - 5.0 * t + rng.uniform(-0.8, 0.8, 6000)])
    crown = crown[crown[:, 0] < 10.9]                       # trimmed at the wall
    n, e = np.meshgrid(np.arange(-2.0, 10.9, 0.2), np.arange(-14.0, 14.0, 0.2))
    ground = np.column_stack([n.ravel(), e.ravel(), np.zeros(n.size)])
    hm = HeightMap.from_points(np.vstack([_block((16.0, 0.0), (10.0, 14.0), 6.0), crown,
                                          ground]), res=0.2)
    t = _row_task(Rectangle((16.0, 0.0), 14.0, 10.0, 90.0), None)
    t.is_row = False
    t.depth = _Scans(ground)
    house = buildings(hm, (0.0, 0.0), min_height=2.5, min_area=20.0)[0]
    t.full_rect = t.rect = building_rectangle(hm, house)
    assert 6.0 <= house.top <= 6.5                     # the roof's, not the tree's (12 m)
    limits = t._survey_limits(hm)
    built, other = limits.no_fly[:2]
    assert built.contains(16.0, 0.0, 5.5) and not built.contains(9.0, -5.0, 8.0)
    # The crown is in the rest, under it too, and keeps the tree margin.
    assert other.contains(9.0, -5.0, 8.0) and other.contains(8.0, -5.0, 5.0)
    assert not other.contains(4.0, -5.0, 5.0)
    assert margin_of(built, limits) == 2.0 and margin_of(other, limits) == 3.0
    # 3 m out: from the wall (north 11) it may fly, from the crown's edge (north 7) not.
    planner = Planner(limits, home=t.start)
    assert planner.free((8.0, 5.0, 3.0)) and not planner.free((4.0, -5.0, 3.0))


def test_a_flat_patch_of_branches_in_a_crown_is_crown_not_a_roof():
    """
    Branches lying flat at a crown's edge look like a small roof: they keep the tree margin.

    In a Gazebo flight of tree_front a 2.5 m^2 patch in the bare tree's crown was
    taken for a building (a piece of roof of any size is one), and cut out of the
    crown: it kept 2 m, not 3.
    """
    from wukong_perception.heightmap import buildings, HeightMap
    rng = np.random.default_rng(0)
    a, r = rng.uniform(0, 2 * math.pi, 6000), np.sqrt(rng.uniform(0, 1, 6000)) * 3.0
    crown = np.column_stack([6.0 + r * np.cos(a), -5.0 + r * np.sin(a),
                             12.0 - 2.5 * r + rng.uniform(-0.8, 0.8, 6000)])
    n, e = np.meshgrid(np.arange(5.4, 7.0, 0.1), np.arange(-3.6, -2.0, 0.1))
    patch = np.column_stack([n.ravel(), e.ravel(), np.full(n.size, 10.5)])  # at its edge
    n, e = np.meshgrid(np.arange(-2.0, 10.9, 0.2), np.arange(-14.0, 14.0, 0.2))
    ground = np.column_stack([n.ravel(), e.ravel(), np.zeros(n.size)])
    hm = HeightMap.from_points(np.vstack([_block((16.0, 0.0), (10.0, 14.0), 6.0), crown, patch,
                                          ground]), res=0.2)
    assert len(buildings(hm, (0.0, 0.0), min_height=2.5, min_area=0.0)) == 2   # house, patch
    t = _row_task(Rectangle((16.0, 0.0), 14.0, 10.0, 90.0), None)
    t.is_row = False
    built, other = t._seen_zones(hm)
    assert built.contains(16.0, 0.0, 5.5)
    assert not built.contains(6.2, -2.8, 9.0) and other.contains(6.2, -2.8, 9.0)


def test_what_the_down_camera_saw_looking_round_is_measured(tmp_path):
    """
    A porch canopy seen only by the down camera's looks round is measured; not lined up.

    In the owner's scene in Gazebo (2026-12-12) no survey scan saw the canopy by
    the takeoff point, the down camera looking round over it had, and its gutter
    was never photographed. What the forward camera saw looking round, far and
    coarse, still measures nothing.
    """
    n, e = np.meshgrid(np.arange(6.0, 11.0, 0.1), np.arange(-7.0, 7.0, 0.1))
    ground = np.column_stack([n.ravel(), e.ravel(), np.zeros(n.size)])
    canopy = _block((10.6, 0.0), (0.8, 4.0), 2.7)             # before the wall at n = 11
    ground = ground[(ground[:, 0] < 10.2) | (abs(ground[:, 1]) > 2.0)]
    t = HouseTask(world(), GutterRequest('x', 'nearest', []), (0.0, 0.0), str(tmp_path),
                  FakeJudge(), 'x', facing=0.0)
    t.register = False
    t.depth = _Scans(_block((10.6, 5.0), (0.8, 2.0), 2.7), np.vstack([canopy, ground]),
                     *np.array_split(_block((16.0, 0.0), (10.0, 14.0), 6.0), 4))
    t.depth.labels = ['look around 1', 'look around 1 (down)', 'high ring 1', 'high ring 2',
                      'high ring 3', 'high ring 4']
    hm = t._heightmap(survey_only=True)
    assert hm.top[hm.cell(10.6, 0.0)] == pytest.approx(2.7)
    assert hm.top[hm.cell(10.6, 5.0)] == pytest.approx(0.0)         # the ground's
    assert t._target(hm).cells[hm.cell(10.6, 0.0)]                   # the house's
    assert t._survey_scans() == [False, False, True, True, True, True]
    t.depth.labels[1] = 'look around 2'                                # the forward camera's
    top = t._heightmap(survey_only=True).top
    assert not ((top > 2.0) & (top < 3.0)).any()


def test_photos_keep_the_tree_margin_from_a_tree_seen_only_after_takeoff(tmp_path):
    """
    The photo route keeps 3 m from what any scan saw, not only the survey scans.

    On tree_front in Gazebo the scans after takeoff saw most of a bare crown, the
    survey scans little of it, and photo legs passed 0.4 m from branches seen.
    """
    from wukong_flight.skills import Cylinder
    rng = np.random.default_rng(1)
    n, e = np.meshgrid(np.arange(-6.0, 26.0, 0.2), np.arange(-14.0, 14.0, 0.2))
    ground = np.column_stack([n.ravel(), e.ravel(), np.zeros(n.size)])
    ground = ground[(ground[:, 0] < 10.5) | (ground[:, 0] > 21.5) | (abs(ground[:, 1]) > 7.5)]
    a, r = rng.uniform(0, 2 * math.pi, 3000), np.sqrt(rng.uniform(0, 1, 3000))
    crown = np.column_stack([3.0 + r * np.cos(a), 4.0 + r * np.sin(a),   # 1 m round (3, 4)
                             8.0 - 4.0 * r + rng.uniform(-0.8, 0.8, 3000)])
    t = HouseTask(world(), GutterRequest('x', 'nearest', []), (0.0, 0.0), str(tmp_path),
                  FakeJudge(), 'x', facing=0.0)
    t.register = False
    t.survey = dataclasses.replace(t.survey, seen_free_only=False)
    t.depth = _Scans(crown, ground, *np.array_split(_block((16.0, 0.0), (10.0, 14.0), 6.0), 4))
    t.depth.labels = ['look around 1', 'high ring 1', 'high ring 2', 'high ring 3',
                      'high ring 4']
    hm = t._heightmap(survey_only=True)
    t._update_building(hm, t._target(hm))
    here = (5.0, -12.0, 6.0)
    skills, limits, _ = t._after_survey((*here, 0.0))
    assert any(isinstance(k, TakePhoto) for k in skills)
    tree = Cylinder((3.0, 4.0), 1.0, 8.8, 'tree', margin=3.0)
    assert check_plan(skills, Limits(max_altitude=18, max_distance=45, max_skills=500,
                                     no_fly=(tree,)), initial=here).ok


def test_after_the_survey_the_outline_has_its_heights_and_the_plan_is_the_same(tmp_path):
    """Marked from above and placed 2 m too high; measured, it lies on the roof's edge."""
    import json
    from wukong_mission import outline
    roof = [(21.0, 7.0), (21.0, -7.0), (11.0, -7.0), (11.0, 7.0)]
    over = (13.0, 2.0, 30.0, 0.0, 0.0, 0.0, math.radians(-90.0), 0.0)
    n, e = np.meshgrid(np.arange(-6.0, 26.0, 0.2), np.arange(-14.0, 14.0, 0.2))
    ground = np.column_stack([n.ravel(), e.ravel(), np.zeros(n.size)])
    ground = ground[(ground[:, 0] < 10.5) | (ground[:, 0] > 21.5) | (abs(ground[:, 1]) > 7.5)]
    plans = []
    for marked in (False, True):
        t = HouseTask(world(), GutterRequest('x', 'nearest', []), (0.0, 0.0), str(tmp_path),
                      FakeJudge(), 'x', facing=0.0)
        t.register = False
        t.survey = dataclasses.replace(t.survey, seen_free_only=False)
        t.depth = _Scans(ground, *np.array_split(_block((16.0, 0.0), (10.0, 14.0), 6.0), 4))
        t.depth.labels = ['look around 1'] + [f'high ring {k}' for k in range(1, 5)]
        if marked:
            t.outline = outline.place('a.jpg', over, 1.0, _roof_answer(roof, over, 6.0), 8.0)
            t.marks = [t.outline]
        hm = t._heightmap(survey_only=True)
        t._update_building(hm, t._target(hm))
        plans.append(t._after_survey((5.0, -12.0, 6.0, 0.0))[0])
    assert plans[0] == plans[1]
    saved = json.load(open(tmp_path / 'outline.json'))[0]
    off = [min(math.dist(c, p[:2]) for p in saved['outline']) for c in roof]
    assert max(off) > 0.5                                       # on one level: too near
    assert len(saved['corners']) == 4 and all(seen for *_, seen in saved['corners'])
    for c in roof:
        assert min(math.dist(c, p[:2]) for p in saved['corners']) < 0.1
    assert all(abs(h - 6.0) < 0.1 for _, _, h, _ in saved['corners'])


def _marked(t, roof, others=(), level=6.0, **answer):
    """Give a task the outline of a roof marked from above, and judge the house detached."""
    from wukong_mission import outline
    over = (15.0, 0.0, 30.0, 0.0, 0.0, 0.0, math.radians(-90.0), 0.0)
    a = _roof_answer(roof, over, level)
    a['others'] = [_roof_answer(o, over, level)['target'] for o in others]
    a.update(answer)
    t.outline = outline.place('a.jpg', over, 1.0, a, level)
    t.marks = [t.outline]
    t.house = type('C', (), {'unit': None, 'end_unit': None})()


WHOLE = [(21.0, 7.0), (21.0, -7.0), (11.0, -7.0), (11.0, 7.0)]


def _front_seen():
    """Return a task that has seen the front 3 m of a house 10 m deep, and its height map."""
    n, e = np.meshgrid(np.arange(-6.0, 10.5, 0.2), np.arange(-14.0, 14.0, 0.2))
    ground = np.column_stack([n.ravel(), e.ravel(), np.zeros(n.size)])
    t = HouseTask(world(), GutterRequest('x', 'nearest', []), (0.0, 0.0), '/tmp', FakeJudge(),
                  'x', facing=0.0)
    t.depth = _Scans(ground, _block((12.5, 0.0), (3.0, 14.0), 6.0))
    return t, t._heightmap()


def test_once_the_house_is_judged_the_survey_goes_round_its_outline_from_above():
    t, hm = _front_seen()
    _marked(t, WHOLE)
    judged, t.house = t.house, None
    t._update_building(hm, t._target(hm))
    assert min(t.rect.length, t.rect.width) < 4.0                # before that: what was seen
    t.house = judged
    t._update_building(hm, t._target(hm))
    assert t.rect is t.full_rect
    assert sorted((t.rect.length, t.rect.width)) == pytest.approx([10.0, 14.0], abs=0.3)
    assert t.anchor == pytest.approx((16.0, 0.0), abs=0.2)       # progress about its middle
    # Cut by the picture, or one of a row, it lays nothing out.
    for wrong in ({'cut_by_picture': True}, {'kind': 'row'}):
        _marked(t, WHOLE, **wrong)
        t._update_building(hm, t._target(hm))
        assert min(t.rect.length, t.rect.width) < 4.0


def test_an_outline_only_adds_to_what_the_drone_keeps_away_from():
    """Wrong, it leaves out half of what was measured: that half still counts as before."""
    def closed(t):
        cells = t._unknown_cells(hm, 0.5).cells
        return {(hm.origin[0] + (i + 0.5) * 0.5, hm.origin[1] + (j + 0.5) * 0.5)
                for i, j in cells}
    t, hm = _front_seen()
    t._update_building(hm, t._target(hm))
    before = closed(t)
    half = [(21.0, 2.0), (21.0, -7.0), (11.0, -7.0), (11.0, 2.0)]
    shed = [(14.0, 4.0), (14.0, 7.5), (10.0, 7.5), (10.0, 4.0)]     # on the measured half
    _marked(t, half, [shed])
    t._update_building(hm, t._target(hm))
    assert t.full_rect.to_uv((12.5, 6.5)) != pytest.approx((0, 0))
    after = closed(t)
    reach = {p for p in before if not any(math.dist(p, q) < 0.5 for q in after)}
    assert not reach                                             # nothing opened
    assert any(n > 19.0 for n, _ in after) and not any(n > 16.0 for n, _ in before)
    # Nor does what was measured of the house pass for a neighbour's, its margin less.
    assert not t._off_the_house((12.5, 6.5), 1.0) and t._off_the_house((12.5, 12.0), 1.0)


def test_no_ring_station_stands_over_a_building_marked_beside_the_home():
    from wukong_mission.house_task import MARKED_OTHERS
    from wukong_mission.outline import OFF
    beside = [(22.0, -10.5), (22.0, -20.0), (12.0, -20.0), (12.0, -10.5)]
    t, hm = _front_seen()
    _marked(t, WHOLE, [beside])
    t._update_building(hm, t._target(hm))
    zone, = t._marked_others(hm)
    assert zone.name == MARKED_OTHERS and zone.margin == t.world.limits.margin + OFF
    assert zone.contains(17.0, -15.0, t._tallest(hm)) and not zone.contains(17.0, -8.0, 1.0)
    assert t._marked_others(hm)[0] is zone                       # worked out once
    chosen = []
    t._to_station = lambda pose, here, planner, limits, goal, *_: chosen.append(
        (goal, limits)) or None
    t._after_survey = lambda pose: (None, None, '')
    t.survey = dataclasses.replace(t.survey, seen_free_only=False)
    t._next_station((1.5, 0.0, 6.0, 0.0), hm)
    high = [g for g, _ in chosen]
    assert high and not any(12.0 - 3.0 < n < 22.0 + 3.0 and -23.0 < e < -7.5 for n, e, _ in high)
    # For choosing only: what the way is checked against holds nothing of it.
    assert not any(z.name == MARKED_OTHERS for _, lim in chosen for z in lim.no_fly)


def test_roof_inside_the_outline_that_no_scan_saw_is_looked_at_from_above():
    """two_storey offline: the main roof behind the garage was out of range all round."""
    t, hm = _front_seen()
    open_air = Planner(t.world.limits, home=t.start)
    t._update_building(hm, t._target(hm))
    assert t._top_stations(open_air) == []                       # no outline, nothing to miss
    _marked(t, WHOLE)
    t._update_building(hm, t._target(hm))
    over = t._top_stations(open_air)                             # 7 m by 14 m not seen
    assert 2 <= len(over) <= 12                                   # one flown, then chosen again
    for (n, e), face in over:
        assert 14.0 < n < 21.0 and abs(e) < 7.0
        assert math.dist((n, e), face) == pytest.approx(10.0, abs=0.1)
        assert e * (face[1] - e) <= 0.0                          # along the house, inwards
    # What was not seen may stand as tall as any house: from beside it, facing it.
    planner = Planner(t._survey_limits(hm), home=t.start)
    beside = t._top_stations(planner)
    assert beside and len(beside) < len(over)
    for (n, e), face in beside:
        assert planner.free((n, e, t._roof_altitude()))
        assert n < 14.0 < face[0]
    # Not again from where it stood, nor over roof seen since.
    for k, (at, face) in enumerate(beside):
        t._faces[f'top ring station {k}'] = ('top', face, (*at, t._roof_altitude()))
    again = t._top_stations(planner)
    assert all(math.dist(p, q) >= t.survey.top_apart for p, _ in again for q, _ in beside)
    t._faces.clear()
    t.depth.clouds.append(_block((17.5, 0.0), (7.0, 14.0), 6.0))
    t.depth.labels = ['high ring station 1'] * len(t.depth.clouds)
    assert t._top_stations(open_air) == []


def test_what_of_the_outline_no_eave_was_measured_along_goes_in_the_report(tmp_path):
    """The back third of the roof was never seen: its edges are named, not left out."""
    from wukong_mission.inspection import OUTLINE_STRETCHES
    from wukong_mission.report import skipped_extra
    n, e = np.meshgrid(np.arange(-6.0, 26.0, 0.2), np.arange(-14.0, 14.0, 0.2))
    ground = np.column_stack([n.ravel(), e.ravel(), np.zeros(n.size)])
    ground = ground[(ground[:, 0] < 10.5) | ((ground[:, 0] < 17.0) & (abs(ground[:, 1]) > 7.5))]
    t = HouseTask(world(), GutterRequest('x', 'nearest', []), (0.0, 0.0), str(tmp_path),
                  FakeJudge(), 'x', facing=0.0)
    t.register = False
    t.survey = dataclasses.replace(t.survey, seen_free_only=False)
    t.depth = _Scans(ground, *np.array_split(_block((14.0, 0.0), (6.0, 14.0), 6.0), 4))
    t.depth.labels = ['look around 1'] + [f'high ring {k}' for k in range(1, 5)]
    _marked(t, WHOLE)
    hm = t._heightmap(survey_only=True)
    t._update_building(hm, t._target(hm))
    t._after_survey((5.0, -12.0, 6.0, 0.0))
    named = [sk for sk in t.skipped if sk.gutter == OUTLINE_STRETCHES]
    assert named and all('no eave was measured there' in sk.reason for sk in named)
    back, = [sk for sk in named if 'facing north' in sk.reason]
    assert back.start[0] == pytest.approx(21.0, abs=0.5) and math.dist(back.start, back.end) > 12
    x = skipped_extra(back, hm.ground_level)
    assert x['height'] == pytest.approx(6.0, abs=0.2) and 'edge' not in x


def test_class_a_d_goes_straight_down_anywhere_and_back_up_only_a_column_it_came_down():
    """docs/OBSTACLE_AVOIDANCE.md section 3: its down camera sees below, nothing sees above."""
    t = _class_a([])
    top, low, higher = (8.0, 0.0, 9.0), (8.0, 0.0, 6.0), (8.0, 0.0, 9.5)
    assert not t._steep_ok(top, low) and not t._steep_ok(low, top)     # class A
    t.down_camera = True
    assert t._steep_ok(top, low)                                       # straight down
    assert not t._steep_ok(low, top)                                   # up: never came down here
    assert not t._steep_ok(top, (9.0, 0.0, 6.0))                       # down, but not straight
    t._record_trail(top)
    t._record_trail(low)
    assert t._steep_ok(low, top) and t._steep_ok((8.0, 0.0, 7.0), top)   # back up that column
    assert not t._steep_ok(low, higher)                                # not past its top
    assert t._column_top(low) == pytest.approx(9.0)
    # Come down in two steps, a look between them: one column (row_middle).
    # 分两段降下来、中间看了一眼：仍是同一条通道。
    t._record_trail((14.0, 0.0, 9.6))
    t._record_trail((14.0, 0.0, 8.3))
    t._record_trail((14.0, 0.0, 4.5))
    assert t._column_top((14.0, 0.0, 4.5)) == pytest.approx(9.6)
    assert t._steep_ok((14.0, 0.0, 4.5), (14.0, 0.0, 9.6))
    assert t._steep_ok((0.0, 0.0, 6.0), (0.0, 0.0, 12.0))             # the open column, as A


def test_class_a_d_flies_level_to_above_a_viewpoint_then_straight_down():
    """Class A needs a run three times the drop; class A+D comes straight down to it."""
    t = _class_a([])
    planner = Planner(world().limits, home=t.start)
    cur, goal = (8.0, 0.0, 9.0), (12.0, 0.0, 6.0)
    sloping = t._route(planner, cur, goal)
    assert len(sloping) > 1 and t._legal(cur, sloping)
    t.down_camera = True
    way = t._route(planner, cur, goal)
    # Down here, or over there: as long, both straight down. 在这里或那里竖直下降，一样长。
    assert way in ([(12.0, 0.0, 9.0), goal], [(8.0, 0.0, 6.0), goal]) and t._legal(cur, way)
    # Where it may not go down here, it goes down there. 这里不能下降时，到那里再降。
    wall = Box(6.0, 10.0, -3.0, 3.0, 7.5, 'shed')
    planner = Planner(dataclasses.replace(world().limits, no_fly=(wall,), margin=0.5),
                      home=t.start)
    assert t._route(planner, cur, goal) == [(12.0, 0.0, 9.0), goal]


def test_class_a_d_looks_down_the_column_before_going_down_it_unseen():
    """Not seen free below: from the top of the descent, the down camera looks first."""
    import wukong_mission.house_task as house_task
    t = _class_a([_frame((8.0, 0.0, 9.0), 0.0)])          # level, looking north, nothing below
    t.down_camera = True
    t._record_trail((8.0, 0.0, 9.0))
    t._queue = [_photo(t, 'low', (12.0, 0.0, 4.0), (18.0, 0.0))]
    t._queue_kind = 'inspect'
    skills, _, note = t._run_queue((8.0, 0.0, 9.0, 0.0), world().limits, 'photos')
    kinds = [type(k).__name__ for k in skills]
    assert 'TakePhoto' not in kinds and kinds[kinds.index('Scan') + 1] == 'Decide'
    before = [g for g in skills[:kinds.index('Scan')] if isinstance(g, GoTo)]
    at = (before[-1].north, before[-1].east, before[-1].altitude) if before else (8.0, 0.0, 9.0)
    assert at[2] == 9.0 and all(g.look_at is None or g is not before[-1] for g in before)
    assert t._looks[-1][1] == house_task.DOWN                  # looking down, not along
    assert 'looking along the way to low' in note
    # Nothing new seen: it may look along the other way, then skips; never looks twice
    # from one place the same way. 没有看到新的东西：可能再沿另一条路看一眼，然后跳过；
    # 同一处同一方向不看两次。
    for _ in range(4):
        skills, _, _ = t.on_decide(CONTINUE, (*at, 0.0))
        if t.skipped:
            break
        assert not any(isinstance(k, TakePhoto) for k in skills)
        kinds = [type(k).__name__ for k in skills]
        before = [g for g in skills[:kinds.index('Scan')] if isinstance(g, GoTo)]
        at = (before[-1].north, before[-1].east, before[-1].altitude) if before else at
    assert [k.label for k in t.skipped] == ['low']
    assert len(t._looks) == len({(p, b) for p, b in t._looks})


def test_discovery_climbs_in_the_open_column_to_look_over_a_gable_wall():
    """A gable end 5 m ahead, too little of it a building: back in the column, up over it."""
    t = HouseTask(world(), GutterRequest('x', 'nearest', []), (0.0, 0.0), '/tmp', FakeJudge(),
                  'x', facing=0.0)
    gable = [(8.5, e, z) for e in np.arange(-4.5, 4.5, 0.1)
             for z in np.arange(0.0, 9.0 - abs(e) * 0.8, 0.1)]
    t.depth = _Scans(_open_ground(), gable)
    t._record_trail((0.0, 0.0, 6.0))
    t._record_trail((3.0, 0.0, 6.0))                         # moved on, out of the column
    skills, _, note = t.on_decide(DISCOVERY, (3.0, 0.0, 6.0, 0.0))
    legs = [g for g in skills if isinstance(g, GoTo)]
    assert (legs[-1].north, legs[-1].east) == (0.0, 0.0)                   # back in the column
    assert legs[-1].altitude == pytest.approx(9.0 + 3.0 + 0.5, abs=0.15)  # over it, and more
    assert isinstance(skills[len(legs)], Scan) and 'look over it' in note


def test_the_roof_ring_goes_above_the_edges_no_high_ring_station_faced():
    """Faced from the front only: the roof ring covers the sides and the back, facing out."""
    t = HouseTask(world(), GutterRequest('x', 'nearest', []), (0.0, 0.0), '/tmp', FakeJudge(),
                  'x', facing=0.0)
    t.rect = Rectangle((15.0, 0.0), 17.0, 9.0, 0.0)           # north 6.5 .. 23.5, east -4.5 .. 4.5
    t._faces = {'high ring station 1': ('high', (6.5, -3.0), (-3.0, -3.0, 10.0)),
                'high ring station 2': ('high', (6.5, 3.0), (-3.0, 3.0, 10.0))}
    stations = t._roof_stations()
    assert stations
    for (n, e), face in stations:
        assert 6.5 < n < 23.5 and -4.5 < e < 4.5                       # above the roof
        assert n > 6.5 + 4.5 - 0.5                                     # not at the front
        out = (face[0] - n, face[1] - e)
        assert min(abs(math.hypot(*out) - d) for d in (10.0, 10.0 * math.sqrt(2))) < 0.1
        # ... facing out (a corner diagonally) ... 朝外（转角处斜向）
        assert (abs(e) > 3.9 and out[1] * e > 0) or (n > 22.9 and out[0] > 0)   # ... from its edge
    assert {round(e) for (_, e), _ in stations} >= {-4, 4}             # both sides
    assert any(n > 22.9 for (n, _), _ in stations)                     # and the back
    # A high ring station moved over the roof's corner, facing the west eave's middle,
    # did not face it: the roof ring covers it still.
    t._faces['high ring station 3'] = ('high', (15.0, -4.5), (22.0, -4.3, 11.5))
    assert any(abs(n - 15.0) < 3.0 and e < -3.9 for (n, e), _ in t._roof_stations())
    t._faces['high ring station 3'] = ('high', (15.0, -4.5), (15.0, -14.5, 11.5))
    assert not any(abs(n - 15.0) < 3.0 and e < -3.9 for (n, e), _ in t._roof_stations())


def test_after_the_low_ring_class_a_d_goes_above_where_nothing_past_the_edge_was_seen():
    """The ground seen all round but for 2 m past 3 m of the front edge: one station there."""
    t = HouseTask(world(), GutterRequest('x', 'nearest', []), (0.0, 0.0), '/tmp', FakeJudge(),
                  'x', facing=0.0)
    house = _block((15.0, 0.0), (12.0, 9.0), 6.0)            # north 9 .. 21, east -4.5 .. 4.5
    n, e = np.meshgrid(np.arange(3.0, 27.0, 0.1), np.arange(-10.0, 10.0, 0.1), indexing='ij')
    n, e = n.ravel(), e.ravel()
    keep = ~(((n >= 8.9) & (n < 21.1) & (np.abs(e) < 4.6))   # under the house
             | ((n >= 7.0) & (n < 9.0) & (e > -3.0) & (e < 0.0)))   # not seen
    t.depth = _Scans(house, np.column_stack([n[keep], e[keep], 0.0 * n[keep]]))
    t.depth.labels = ['high ring station 1', 'low ring station 2']
    [(at, face)] = t._edge_stations()
    assert at == pytest.approx((9.0 + 0.5, -1.5), abs=0.15)            # above the edge, inside
    assert face == pytest.approx((9.0 - 10.0, -1.5), abs=0.15)         # facing out
    # Seen there too: nothing to look at. 那里也看到了：不用再看。
    under = (n >= 8.9) & (n < 21.1) & (np.abs(e) < 4.6)
    t.depth = _Scans(house, np.column_stack([n, e, 0.0 * n])[~under])
    t.depth.labels = ['high ring station 1', 'low ring station 2']
    assert t._edge_stations() == []


def test_a_roof_station_with_no_room_towards_the_ridge_moves_along_the_edge():
    """
    A tree's zone covers the station and the way towards the ridge: it moves along the edge.

    The owner's scene in Gazebo: a spruce's zone covered the edge station meant
    for the front gap between the wings, and every spot up to 3 m towards the
    ridge; the station was dropped and the gap's gutter never seen from above.
    """
    from wukong_mission.house_task import SEEN_OTHER, SurveyConfig
    t = HouseTask(world(), GutterRequest('x', 'nearest', []), (0.0, 0.0), '/tmp', FakeJudge(),
                  'x', facing=0.0)
    cells = {(int(np.floor(n / 0.5)), int(np.floor(e / 0.5))): 10.0         # 1 m round (8.5, -2.5)
             for n in np.arange(7.5, 9.5, 0.25) for e in np.arange(-3.5, -1.5, 0.25)
             if math.hypot(n - 8.5, e + 2.5) <= 1.0}
    tree = HeightField((0.0, 0.0), 0.5, cells, SEEN_OTHER, margin=3.0)
    planner = Planner(dataclasses.replace(world().limits, no_fly=(tree,)), home=t.start)
    at, face = (10.0, 0.0), (20.0, 0.0)                   # the edge runs east, out is north
    assert not any(planner.free((10.0 - k * 0.5, 0.0, 11.0)) for k in range(7))
    n, e = t._roof_spot(planner, at, face, 11.0)
    assert planner.free((n, e, 11.0))
    assert 0.0 < e <= SurveyConfig().roof_shift              # away from the tree, not past
    assert 7.0 <= n <= 10.0                                  # not out past the edge
    t.survey = dataclasses.replace(t.survey, roof_shift=0.0)
    assert t._roof_spot(planner, at, face, 11.0) is None     # as before: dropped


def test_the_house_is_on_the_owner_s_lot_however_a_neighbour_joins_on():
    """Two roofs across a gap filled by noise: one building, split where the lot ends."""
    from wukong_perception.heightmap import buildings, HeightMap
    house = _block((15.0, 0.0), (12.0, 9.0), 6.0)
    neighbour = _block((15.0, 11.0), (12.0, 9.0), 6.0)
    gap = _block((15.0, 5.5), (12.0, 2.2), 6.0)              # noise across the 2 m gap
    hm = HeightMap.from_points(np.vstack([house, neighbour, gap]), res=0.2)
    lim = dataclasses.replace(world().limits, lot=((-4.0, -5.5), (-4.0, 5.5), (30.0, 5.5),
                                                   (30.0, -5.5)))
    t = HouseTask(WorldMap('test', (), lim, 69, 42, search_radius=30.0),
                  GutterRequest('x', 'nearest', []), (0.0, 0.0), '/tmp', FakeJudge(), 'x')
    t.depth = _Scans(_open_ground())
    joined = buildings(hm, (0.0, 0.0), min_height=2.5, min_area=20.0)
    assert len(joined) == 1
    found = t._by_lot(hm, joined, 20.0)
    assert len(found) == 2
    e = hm.origin[1] + (np.argwhere(found[0].cells)[:, 1] + 0.5) * hm.res
    assert e.max() <= 5.5 and e.min() >= -4.6                # the house, on the lot, first
    assert t._found(hm)[0].cells.sum() == found[0].cells.sum()
    t.world = world()                                        # no lot: as it was
    assert len(t._by_lot(hm, joined, 20.0)) == 1


def test_a_neighbour_seen_whole_is_not_taken_for_the_house_on_the_lot():
    """Codex, PR 19: the neighbour's roof seen whole, too little of the house's yet."""
    from wukong_perception.heightmap import HeightMap
    neighbour = _block((15.0, 11.0), (12.0, 9.0), 6.0)       # past the lot's east edge
    house = _block((5.0, 0.0), (3.0, 3.0), 6.0)              # 9 m^2 of roof seen so far
    hm = HeightMap.from_points(np.vstack([house, neighbour]), res=0.2)
    lim = dataclasses.replace(world().limits, lot=((-4.0, -5.5), (-4.0, 5.5), (30.0, 5.5),
                                                   (30.0, -5.5)))
    t = HouseTask(WorldMap('test', (), lim, 69, 42, search_radius=30.0),
                  GutterRequest('x', 'nearest', []), (0.0, 0.0), '/tmp', FakeJudge(), 'x')
    t.depth = _Scans(_open_ground())
    assert t._found(hm) == []                                # discovery goes on looking
    t.world = world()                                        # no lot: the neighbour
    assert len(t._found(hm)) == 1


def test_off_the_lot_by_drift_plans_start_back_over_it():
    """Codex, PR 19: drifted 0.3 m past the lot's edge, every plan from there was refused."""
    lot = ((-4.0, -5.5), (-4.0, 5.5), (30.0, 5.5), (30.0, -5.5))
    trail = [(4.0, 0.0, 6.0), (10.0, 0.0, 6.0), (10.0, 5.0, 6.0)]
    t = _class_a(sum((_look_around(p) for p in trail), []))
    t.world = dataclasses.replace(t.world, limits=dataclasses.replace(t.world.limits, lot=lot))
    for p in trail:
        t._record_trail(p)
    t._update_voxels()
    planner = Planner(t.world.limits, home=t.start)
    here = (10.0, 5.8, 6.0)
    assert planner.path(here, (20.0, 0.0, 6.0)) is None    # from off the lot: nothing
    start = t._plan_start(here, planner)
    assert on_lot(lot, start[0], start[1]) and math.dist(start, here) < 1.0
    assert planner.path(start, (20.0, 0.0, 6.0)) is not None


def test_out_of_a_margin_the_shorter_way_a_step_rather_than_the_trail_round():
    """close_neighbours: a margin seen at the roof ring's corner; 15 m back, or a step out."""
    trail = [(4.0, 0.0, 6.0), (4.0, 8.0, 6.0), (10.0, 8.0, 6.0), (10.0, 2.0, 6.0)]
    t = _class_a(sum((_look_around(p) for p in trail), []))
    for p in trail:
        t._record_trail(p)
    # Woods north of the last stretch: at N 10 E 2 the drone is 1.2 m inside their margin;
    # back along the trail the first point clear of it is 6 m back, a step south is out.
    # 最后一段北边是树林：飞机在其余量内 1.2 米；沿来路要退 6 米，向南一步就出来了。
    woods = HeightField((0.0, 0.0), 0.5, {(i, j): 12.0 for i in range(22, 26)       # N 11..13
                                          for j in range(-6, 12)}, 'trees and the rest (seen)')
    planner = Planner(dataclasses.replace(world().limits, no_fly=(woods,)), home=t.start)
    here = (10.0, 2.0, 6.0)
    assert _in_margin_of(planner, here)
    t._update_voxels()                                      # as _run_queue does first
    way = t._out_of_margin(here, planner)
    assert len(way) == 1 and math.dist(way[0], here) < 2.5 and not _in_margin_of(planner, way[0])


def _in_margin_of(planner, p):
    return any(z.contains(*p) for z in planner.zones)


def test_the_unseen_part_of_the_house_is_on_the_owner_s_lot():
    from wukong_perception.heightmap import HeightMap
    t = _row_task(Rectangle((15.0, 0.0), 13.0, 9.0, 0.0), None)
    t.is_row = False
    hm = HeightMap.from_points(np.array([[-10.0, -20.0, 0.0], [45.0, 20.0, 0.0]]), res=0.2)
    east = lambda cells: max(hm.origin[1] + (j + 0.5) * 0.5 for _, j in cells)  # noqa: E731
    assert east(t._unknown_cells(hm, 0.5).cells) == pytest.approx(4.5 + 1.0, abs=0.3)
    t.world = dataclasses.replace(t.world, limits=dataclasses.replace(
        t.world.limits, lot=((-4.0, -5.0), (-4.0, 5.0), (30.0, 5.0), (30.0, -5.0))))
    assert east(t._unknown_cells(hm, 0.5).cells) <= 5.0 + 0.25     # a cell holding the edge


def test_a_piece_of_eave_not_measured_is_reported_where_it_is_as_not_inspected():
    # The owner's scene in Gazebo (2026-12-11): the back of a corner 1.8 m wide where
    # two wings meet, its cells turning with it, was in no eave and left out of the
    # report.
    from wukong_mission.report import skipped_extra
    from wukong_perception.heightmap import EdgePiece
    building = np.zeros((100, 100), bool)
    building[10:70, 10:70] = True                       # the roof: north and east 2 to 14 m
    hm = HeightMap((0.0, 0.0), 0.2, np.where(building, 7.0, 0.0), ground_level=0.3)
    back = EdgePiece([(12.1, 7.4 + 0.2 * k) for k in range(7)], 6.4, (12.1, 7.4), (12.1, 8.6))
    found = HouseTask._eave_pieces(None, hm, [back], building)
    assert len(found) == 1
    sk = found[0]
    assert (sk.label, sk.gutter) == ('eave piece 1 of 1', 'eave pieces')
    assert (sk.segment, sk.segments, sk.points) == (1, 1, back.points)
    assert sk.reason.startswith("1.2 m of the roof's lower edge, 6.1 m up, on the north side")
    x = skipped_extra(sk, ground=0.3)
    assert x['height'] == pytest.approx(6.1) and x['edge'][0] == [12.1, 7.4]
    assert HouseTask._eave_pieces(None, hm, [], building) == []


def test_a_cell_not_seen_is_no_taller_than_the_air_seen_free_over_all_that_was_seen():
    # Gazebo, tree_corner (2026-12-16): over the 3.5 m gap to the neighbour the rays of a
    # whole survey reached up to 12.1 to 13.9 m, the tallest house allowed being 12.0 m.
    # Cells side by side, each seen free from 4.9 m up, were taken 4.5 m and 12 m tall,
    # and the 12 m ones closed every viewpoint over 5.5 m of the west gutter.
    from wukong_mission.house_task import SEEN_BUILDINGS
    from wukong_perception.heightmap import HeightMap
    t = HouseTask(world(), GutterRequest('x', 'nearest', []), (0.0, 0.0), '/tmp',
                  FakeJudge(), 'x')
    t.full_rect = t.rect = Rectangle((20.0, 0.0), 10.0, 8.0, 90.0)     # east -5 .. +5
    hm = HeightMap.from_points(np.array([[-10.0, -30.0, 0.0], [45.0, 30.0, 0.0]]), res=0.2)
    tallest = t._tallest(hm)

    class Seen:
        """Air seen free from 1 m up to `to`, over every cell."""

        res = 0.25

        def __init__(self, to):
            self.to = to

        def open_down_from(self, north, east, height):
            return 1.0 if height <= self.to else math.inf

    def tops(to, roof):
        t._update_voxels = lambda: Seen(to)
        seen = (HeightField((0.0, 0.0), 0.5, {(40, 0): roof}, SEEN_BUILDINGS),)
        return {round(h, 3) for h in t._unknown_cells(hm, 0.5, seen).cells.values()}

    # Seen free up to 1 m short of the tallest house allowed: as tall as that, as before,
    # when nothing was seen of the house, or what was seen comes within 2 m of it.
    t._update_voxels = lambda: Seen(tallest - 1.0)
    assert set(t._unknown_cells(hm, 0.5).cells.values()) == {tallest}
    assert tops(tallest - 1.0, tallest - 2.5) == {round(tallest, 3)}
    # The house seen 6 m tall, the air free to 2 m above that or more: nothing of it
    # stands there above the bottom of that air.
    assert tops(tallest - 1.0, 6.0) == {0.7}
    assert tops(8.0, 6.0) == {0.7}
    assert tops(7.5, 6.0) == {round(tallest, 3)}

    # Seen free only from the tallest house allowed down to 11 m, over air not seen:
    # nothing stands above 11 m, as before the lower height was tried too.
    class High(Seen):
        def open_down_from(self, north, east, height):
            return 11.0 if tallest <= height <= tallest + 2.0 else math.inf

    t._update_voxels = lambda: High(0.0)
    seen = (HeightField((0.0, 0.0), 0.5, {(40, 0): 6.0}, SEEN_BUILDINGS),)
    assert {round(h, 3) for h in t._unknown_cells(hm, 0.5, seen).cells.values()} == {10.7}


# -- the target's outline first: the photo from above -----------------------------------

def _roof_answer(corners, pose, height, cut=False):
    """Return what a model would answer for a roof with these corners (north, east)."""
    from wukong_mission import outline
    from wukong_perception.geometry import photo_project
    pts = np.array([(n, e, height) for n, e in corners])
    px = photo_project(pts, pose)[:, :2] * (outline.PIC_W / 1920)
    return {'target': [{'x': float(x), 'y': float(y)} for x, y in px], 'cut_by_picture': cut,
            'hidden': [], 'others': [], 'trees': [], 'top_height_m': 5.0, 'kind': 'detached',
            'note': 'a test', 'seconds': 1.0}


class _Marks(_Classifier):
    """Marks a roof on the photo from above, as ModelClassifier.mark_target would."""

    def __init__(self, corners, height=5.0, error=None):
        super().__init__()
        self.corners, self.height, self.fails = corners, height, error
        self.asked = []

    def mark_target(self, photo, out, ground, hfov_deg, site=None):
        self.asked.append((photo, ground, site))
        if self.fails:
            raise self.fails
        return _roof_answer(self.corners, photo[1], self.height)


ROOF = [(19.0, 4.0), (19.0, -4.0), (11.0, -4.0), (11.0, 4.0)]


def _above(tmp_path, classifier, max_altitude=30.0):
    """Return a task that has just looked round and found a house 11 m to 19 m north."""
    w = WorldMap('test', (), Limits(max_altitude=max_altitude, max_distance=45), 69, 42,
                 search_radius=30.0, house_kind='detached')
    t = HouseTask(w, GutterRequest('x', 'nearest', []), (0.0, 0.0), str(tmp_path), FakeJudge(),
                  'x')
    t.classifier, t.gimbal = classifier, True
    # Discovery saw the near half of the roof only.
    t.depth = _Scans(_open_ground(radius=9.0), _block((13.0, 0.0), (4.0, 8.0), 5.0),
                     rays=_look_around((0.0, 0.0, 6.0)))
    t._record_trail((0.0, 0.0, 6.0))
    return t


def _fly(t, skills, pose):
    """Fly skills up to the first Decide; return (its label, the pose there, the photos)."""
    photos = []
    heading = pose[3]
    at = pose[:3]
    for s in skills:
        if isinstance(s, GoTo):
            at = (s.north, s.east, s.altitude)
            if s.look_at is not None:
                heading = math.atan2(s.look_at[1] - at[1], s.look_at[0] - at[0])
        elif isinstance(s, Scan):
            t.depth.rays.append(_frame(at, heading))
        elif isinstance(s, TakePhoto):
            shot = (*at, heading, 0.0, 0.0)
            if s.gimbal_pitch is not None:            # straight down its roll says nothing
                shot += (math.radians(s.gimbal_pitch), 1.2 if s.gimbal_pitch == -90.0 else 0.0)
            photos.append(s)
            t.on_photo(s.label, f'/tmp/{s.label}.jpg', shot)
        elif isinstance(s, Decide):
            return s.label, (*at, heading), photos
    return None, (*at, heading), photos


def _to_outline(t, monkeypatch):
    """Fly from discovery to the decision that marks the target; return (pose, plans)."""
    from wukong_mission import house_task, outline
    monkeypatch.setattr(outline, 'draw', lambda marked, out, pixels: out)
    pose, label, plans = (0.0, 0.0, 6.0, 0.0), DISCOVERY, []
    for _ in range(8):
        skills, limits, note = t.on_decide(label, pose)
        assert skills is not None, note
        assert check_plan(skills, limits, initial=pose[:3], flown=t.trail).ok
        plans.append(skills)
        label, pose, photos = _fly(t, skills, pose)
        if label == house_task.OUTLINE:
            return pose, plans, photos
    raise AssertionError('never came to mark the target')


def test_the_target_is_photographed_from_above_before_anything_else(tmp_path, monkeypatch):
    """Up the open column to 30 m, over what was seen of it, the gimbal straight down."""
    from wukong_mission.house_task import TOP_VIEW
    t = _above(tmp_path, _Marks(ROOF))
    pose, plans, photos = _to_outline(t, monkeypatch)
    first = [s for s in plans[0] if isinstance(s, GoTo)][0]
    assert (first.north, first.east, first.altitude) == (0.0, 0.0, 30.0)   # up the column
    goes = [s for plan in plans for s in plan if isinstance(s, GoTo)]
    assert all(g.altitude in (6.0, 30.0) or (g.north, g.east) == (0.0, 0.0) for g in goes)
    assert [p.label for p in photos] == [TOP_VIEW] and photos[0].gimbal_pitch == -90.0
    assert pose[2] == 30.0 and 11.0 <= pose[0] <= 15.0 and abs(pose[1]) < 0.5
    assert math.cos(pose[3]) > 0.99                       # the roof's long side across: north up
    # Having been 30 m above it says nothing of what stands there.
    assert all(math.hypot(n, e) < 1.0 for n, e in t.visited)


def test_the_model_s_outline_is_kept_and_the_flight_goes_on(tmp_path, monkeypatch):
    """Marked, placed by the photo's pose, saved; then the house is judged as before."""
    import json
    c = _Marks(ROOF)
    t = _above(tmp_path, c)
    t.survey = dataclasses.replace(t.survey, top_view_retakes=0)
    pose, _, _ = _to_outline(t, monkeypatch)
    skills, limits, _ = t.on_decide('target outline', pose)
    assert len(c.asked) == 1 and c.asked[0][2] == 'detached'     # what the owner said
    assert np.allclose(sorted(t.outline.outline), sorted(ROOF), atol=0.05)
    saved = json.load(open(tmp_path / 'outline.json'))
    assert len(saved) == 1 and saved[0]['pose'][2] == 30.0 and len(saved[0]['outline']) == 4
    # On: back to the open column, down it, and the photos that judge the kind of house.
    assert check_plan(skills, limits, initial=pose[:3], flown=t.trail).ok
    k = next(k for k, s in enumerate(skills) if isinstance(s, Decide))
    assert OVERVIEW in [s.label for s in skills[:k] if isinstance(s, TakePhoto)]
    down = [s for s in skills[:k] if isinstance(s, GoTo)][-1]
    assert (down.north, down.east) == (0.0, 0.0) and down.altitude < 6.0


def test_an_outline_off_the_middle_is_photographed_again_from_above_it(tmp_path, monkeypatch):
    """Discovery saw the near half: the second photo is taken over the outline's middle."""
    from wukong_mission.house_task import OUTLINE, TOP_VIEW
    c = _Marks(ROOF)
    t = _above(tmp_path, c)
    pose, _, _ = _to_outline(t, monkeypatch)
    assert t.marks == [] and math.hypot(pose[0] - 15.0, pose[1]) > 1.5
    label, photos = OUTLINE, []
    for _ in range(4):
        skills, limits, note = t.on_decide(label, pose)
        assert check_plan(skills, limits, initial=pose[:3], flown=t.trail).ok
        label, pose, photos = _fly(t, skills, pose)
        if label == OUTLINE:
            break
    assert [p.label for p in photos] == [f'{TOP_VIEW} 2']
    assert pose[:3] == pytest.approx((15.0, 0.0, 30.0), abs=0.1)
    skills, _, _ = t.on_decide(label, pose)                      # no third: on with the flight
    assert len(t.marks) == 2 and t.outline is t.marks[-1]
    assert OVERVIEW in [s.label for s in skills if isinstance(s, TakePhoto)]


@pytest.mark.parametrize('classifier, max_altitude, gimbal', [
    (_Marks(ROOF), 18.0, True),            # the map allows no such height
    (_Marks(ROOF), 30.0, False),           # no gimbal camera
    (_Classifier(), 30.0, True),           # nothing that marks
])
def test_without_what_it_needs_no_photo_from_above_is_taken(tmp_path, classifier, max_altitude,
                                                            gimbal):
    """Then the flight is as it was: straight to the photos that judge the house."""
    t = _above(tmp_path, classifier, max_altitude)
    t.gimbal = gimbal
    skills, _, _ = t.on_decide(DISCOVERY, (0.0, 0.0, 6.0, 0.0))
    assert all(s.altitude <= 6.0 for s in skills if isinstance(s, GoTo))
    assert OVERVIEW in [s.label for s in skills if isinstance(s, TakePhoto)]


def test_a_model_that_fails_leaves_no_outline_and_the_flight_goes_on(tmp_path, monkeypatch):
    """No answer changes nothing the drone keeps away from: it goes on without one."""
    t = _above(tmp_path, _Marks(ROOF, error=RuntimeError('no network')))
    pose, _, _ = _to_outline(t, monkeypatch)
    skills, limits, _ = t.on_decide('target outline', pose)
    assert t.outline is None and t.marks[0].why == 'no network'
    assert check_plan(skills, limits, initial=pose[:3], flown=t.trail).ok
    assert OVERVIEW in [s.label for s in skills if isinstance(s, TakePhoto)]


# -- roof inside the outline that no scan saw: looked at from its rim, or told of ---------

def _grid(n0, n1, e0, e1, res=0.5):
    n, e = np.meshgrid(np.arange(n0 + res / 2, n1, res), np.arange(e0 + res / 2, e1, res),
                       indexing='ij')
    return np.column_stack([n.ravel(), e.ravel()])


def test_a_place_to_stand_is_found_whenever_one_has_some_of_the_piece_in_reach():
    """Against a search of its own: any place allowed, within reach of any of the piece."""
    from wukong_mission.house_task import stand_by
    rng = np.random.default_rng(3)
    at = _grid(0.0, 12.0, 0.0, 16.0)
    counts = {'stood': 0, 'nowhere': 0, 'middle too far': 0}
    for _ in range(300):
        lo = rng.uniform((0.0, 0.0), (8.0, 10.0))
        size = rng.uniform(1.0, 9.0, 2)
        piece = at[((at >= lo) & (at <= lo + size)).all(axis=1)]
        if not len(piece):
            continue
        margin = float(rng.uniform(0.5, 3.5))
        open_at = np.linalg.norm(at[:, None] - piece[None], axis=2).min(axis=1) > margin
        open_at &= rng.random(len(at)) > rng.choice([0.3, 0.998])
        allowed = {tuple(p) for p in at[open_at]}
        got = stand_by(piece, at, 4.5, lambda p: tuple(p) in allowed)
        reach = [p for p in allowed if min(math.dist(p, q) for q in piece) <= 4.5]
        if not reach:
            counts['nowhere'] += 1
            assert got is None
            continue
        counts['stood'] += 1
        assert tuple(got) in reach
        mid = piece.mean(axis=0)
        assert math.dist(got, mid) == pytest.approx(min(math.dist(p, mid) for p in reach))
        counts['middle too far'] += math.dist(got, mid) > 4.5
    assert counts['stood'] > 150 and counts['nowhere'] > 30, counts
    assert counts['middle too far'] > 30, counts         # where the old rule gave no station


@pytest.mark.parametrize('width', [3.0, 6.0, 9.0])
@pytest.mark.parametrize('margin', [1.0, 2.0])
def test_a_band_of_roof_not_seen_is_seen_from_its_rim_inwards_whatever_its_width(width, margin):
    """
    two_storey, 20261221-193848: a band 6 m wide and 14 m long, closed with 2 m round it.

    The stations are chosen as _top_stations chooses them, with a camera that sees what
    lies within top_near of where it stands: nothing the report would tell of is left.
    """
    from wukong_mission.house_task import roof_to_see, stand_by, SurveyConfig
    s = SurveyConfig()
    at = _grid(0.0, width + 8.0, 0.0, 22.0)
    left = at[(at[:, 0] > 4.0) & (at[:, 0] < 4.0 + width) & (at[:, 1] > 4.0) & (at[:, 1] < 18.0)]
    stood = []
    for _ in range(60):
        to_see = roof_to_see(left, 0.5, s.roof_told, s.top_reach)
        if not to_see:
            break
        p = stand_by(to_see[0], at, s.top_near, lambda q: (
            np.linalg.norm(left - q, axis=1).min() > margin
            and all(math.dist(q, o) >= s.top_apart for o in stood)))
        assert p is not None, (len(left) * 0.25, stood)
        stood.append(tuple(p))
        left = left[np.linalg.norm(left - p, axis=1) > s.top_near]
    # Nothing is left for the report to name.
    assert not to_see and 2 <= len(stood) < 60, len(stood)
    assert len(left) <= 4                              # single places, each a piece of its own


def test_every_place_of_the_roof_inside_the_outline_was_seen_or_is_told_of():
    """
    At random, with a search of its own: roofs seen in patches, an outline round them.

    A place inside the outline has a height measured near it, or lies in a piece the
    report names cell by cell, with what lies by it, or in a piece smaller than is told
    of. No cell is told of further than a metre from a patch that was not seen. The
    counts say that each of these was met.
    """
    from wukong_mission.house_task import roof_not_seen
    from wukong_mission.inspection import ROOF_NOT_SEEN
    rng = np.random.default_rng(11)
    counts = {'places': 0, 'seen': 0, 'told': 0, 'small': 0, 'pieces': 0, 'worlds': 0,
              'blind': 0, 'by': 0}
    for _ in range(25):
        n1, e1 = rng.uniform(7.0, 12.0), rng.uniform(7.0, 13.0)
        box = [(0.0, 0.0), (n1, 0.0), (n1, e1), (0.0, e1)]
        n, e = (v.ravel() for v in np.meshgrid(np.arange(-3.0, n1 + 3.0, 0.1),
                                               np.arange(-3.0, e1 + 3.0, 0.1), indexing='ij'))
        hide = np.zeros(len(n), bool)
        for _ in range(int(rng.integers(0, 7))):       # patches no scan saw, of any size
            c, r = rng.uniform((0.0, 0.0), (n1, e1)), rng.uniform(0.3, 4.0, 2)
            hide |= (abs(n - c[0]) < r[0]) & (abs(e - c[1]) < r[1])
        patches = np.column_stack([n, e])[hide]
        hide |= rng.random(len(n)) < 0.05              # and rays that missed
        on = (n > 0.0) & (n < n1) & (e > 0.0) & (e < e1)
        hm = HeightMap.from_points(np.column_stack([n, e, np.where(on, 5.0, 0.0)])[~hide],
                                   res=0.2, ground_level=0.0)
        told = roof_not_seen(box, hm, 0.6, 0.5, 1.0)
        counts['worlds'] += 1
        counts['pieces'] += len(told)
        cells = np.array([q for sk in told for q in sk.points]).reshape(-1, 2)
        assert all(sk.gutter == ROOF_NOT_SEEN and sk.cell == 0.5 and sk.height is None
                   for sk in told)
        seen_at = np.column_stack([n, e])[~hide]
        for q in cells[rng.permutation(len(cells))[:20]]:      # told of: not seen, or by it
            assert np.linalg.norm(patches - q, axis=1).min() <= 1.0 + 0.36, q
        # Its own search, on a finer grid: a place is blind with nothing measured within
        # 0.9 m of it; blind places that touch make a piece.
        fine = _grid(0.5, n1 - 0.5, 0.5, e1 - 0.5, 0.25)
        gap = np.array([np.linalg.norm(q - p, axis=1).min(initial=9.0) for p, q in (
            (p, seen_at[(seen_at[:, 0] > p[0] - 0.9) & (seen_at[:, 0] < p[0] + 0.9)
                        & (seen_at[:, 1] > p[1] - 0.9) & (seen_at[:, 1] < p[1] + 0.9)])
            for p in fine)])
        told_at = np.array([len(cells) and bool((abs(cells - p) <= 0.25 + 1e-6).all(axis=1).any())
                            for p in fine], bool)
        todo = {tuple(np.floor(p / 0.25).astype(int)): k
                for k, p in enumerate(fine) if gap[k] > 0.9}
        while todo:
            first = next(iter(todo))
            stack, piece = [first], [todo.pop(first)]
            while stack:
                a, b = stack.pop()
                for c in ((a + x, b + y) for x in (-1, 0, 1) for y in (-1, 0, 1)):
                    if c in todo:
                        piece.append(todo.pop(c))
                        stack.append(c)
            if len(piece) * 0.0625 < 0.75:
                counts['small'] += 1                   # may be under what is told of
                continue
            counts['blind'] += 1
            assert told_at[piece].all(), (n1, e1, fine[piece][~told_at[piece]][:3])
            by = np.linalg.norm(fine[:, None] - fine[piece][None], axis=2).min(axis=1) <= 0.75
            counts['by'] += int(by.sum()) - len(piece)
            assert told_at[by].all(), (n1, e1, fine[by][~told_at[by]][:3])
        counts['places'] += len(fine)
        counts['told'] += int(told_at.sum())
        counts['seen'] += int((gap <= 0.9).sum())
    assert counts['worlds'] == 25 and counts['pieces'] > 25, counts
    assert counts['told'] > 10000 and counts['seen'] > 15000, counts
    assert counts['blind'] > 15 and counts['small'] > 2 and counts['by'] > 2000, (
        {k: int(v) for k, v in counts.items()})


def test_what_the_survey_goes_to_see_of_the_roof_is_what_the_report_would_tell_of():
    """
    At random, with a search of its own: one measure for going to see and for telling.

    The places gone to are those of the pieces of roof_told or more, each once and no
    other; a look takes what lies within reach of one place, the most there is first;
    and the report names a piece exactly when there is something to go and see.
    """
    from wukong_mission.house_task import roof_not_seen, roof_seen, roof_to_see, SurveyConfig
    s = SurveyConfig()
    rng = np.random.default_rng(23)
    counts = {'worlds': 0, 'nothing': 0, 'small only': 0, 'gone': 0, 'left': 0, 'looks': 0,
              'pieces': 0, 'between': 0, 'several': 0}
    for _ in range(60):
        n1, e1 = rng.uniform(7.0, 12.0), rng.uniform(7.0, 13.0)
        box = [(0.0, 0.0), (n1, 0.0), (n1, e1), (0.0, e1)]
        n, e = (v.ravel() for v in np.meshgrid(np.arange(-3.0, n1 + 3.0, 0.1),
                                               np.arange(-3.0, e1 + 3.0, 0.1), indexing='ij'))
        hide = np.zeros(len(n), bool)
        for _ in range(int(rng.integers(0, 6))):       # most of them near the two measures
            c = rng.uniform((0.0, 0.0), (n1, e1))
            r = rng.uniform(0.7, 1.3, 2) if rng.random() < 0.7 else rng.uniform(0.3, 4.0, 2)
            hide |= (abs(n - c[0]) < r[0]) & (abs(e - c[1]) < r[1])
        on = (n > 0.0) & (n < n1) & (e > 0.0) & (e < e1)
        hm = HeightMap.from_points(np.column_stack([n, e, np.where(on, 5.0, 0.0)])[~hide],
                                   res=0.2, ground_level=0.0)
        at, known = roof_seen(box, hm, s.seen_fill)
        looks = roof_to_see(at[~known], 0.5, s.roof_told, s.top_reach)
        told = roof_not_seen(box, hm, s.seen_fill, s.roof_told, s.roof_rim)
        # Its own search: places not seen that touch, joined two at a time.
        blind = [tuple(int(v) for v in np.floor(p / 0.5)) for p in at[~known]]
        head = {c: c for c in blind}

        def top(c):
            while head[c] != c:
                c = head[c]
            return c
        for a, b in blind:
            for c in ((a + 1, b - 1), (a + 1, b), (a + 1, b + 1), (a, b + 1)):
                if c in head:
                    head[top(c)] = top((a, b))
        size = {}
        for c in blind:
            size[top(c)] = size.get(top(c), 0) + 1
        want = {c for c in blind if size[top(c)] * 0.25 >= 0.5}
        pieces = sum(v * 0.25 >= 0.5 for v in size.values())
        got = [tuple(int(v) for v in np.floor(p / 0.5)) for look in looks for p in look]
        assert len(got) == len(set(got)) and set(got) == want, (n1, e1)
        assert len(told) == pieces and bool(told) == bool(looks)
        rest = np.array(sorted(want), float)
        for look in looks:
            assert len(look)
            most = max(int((np.linalg.norm(rest - q, axis=1) <= s.top_reach / 0.5 + 1e-9).sum())
                       for q in rest)
            assert len(look) == most                       # where most of it lies first
            mine = {tuple(int(v) for v in np.floor(p / 0.5)) for p in look}
            span = np.array(sorted(mine), float)
            assert max(np.linalg.norm(span - q, axis=1).max() for q in span) <= (
                2 * s.top_reach / 0.5 + 1e-9)
            rest = np.array([q for q in rest if tuple(int(v) for v in q) not in mine],
                            float).reshape(-1, 2)
        counts['worlds'] += 1
        counts['nothing'] += not blind
        counts['small only'] += bool(blind) and not want
        counts['gone'] += len(want)
        counts['left'] += len(blind) - len(want)
        counts['looks'] += len(looks)
        counts['pieces'] += pieces
        counts['between'] += sum(0.5 <= v * 0.25 < 2.0 for v in size.values())
        counts['several'] += len(looks) > pieces > 0
    assert counts['worlds'] == 60 and counts['nothing'] >= 3 and counts['small only'] >= 3, counts
    assert counts['gone'] > 1500 and counts['left'] >= 10 and counts['looks'] > 80, counts
    # Pieces between the old measure for going (2 m^2) and the report's: gone to now.
    assert counts['pieces'] > 60 and counts['between'] > 20 and counts['several'] >= 8, counts


def test_a_hole_the_report_would_name_is_gone_to_and_a_smaller_one_is_not():
    """
    Half a square metre after the fill: a station over it. Under that: neither.

    Before, the survey went only to 2 m^2 and more; three reports of five named pieces
    of 3 to 4 m^2 (0.5 to 1.75 m^2 after the fill) that it had not gone to see
    (20261221-214536, -215905, -221139).
    """
    t, hm = _front_seen()
    _marked(t, WHOLE)
    t._update_building(hm, t._target(hm))
    open_air = Planner(t.world.limits, home=t.start)
    roof = _block((17.5, 0.0), (7.0, 14.0), 6.0)

    def seen_but(n0, n1, e0, e1):
        hole = (roof[:, 0] > n0) & (roof[:, 0] < n1) & (roof[:, 1] > e0) & (roof[:, 1] < e1)
        t.depth.clouds = t.depth.clouds[:2] + [roof[~hole]]
        t.depth.labels = ['high ring station 1'] * len(t.depth.clouds)
        return t._top_stations(open_air), t._roof_not_seen(t._heightmap(survey_only=True))
    stations, told = seen_but(17.0, 18.0, 2.0, 3.0)              # a gap between two scans
    assert stations == [] and told == []
    stations, told = seen_but(16.0, 18.2, 1.0, 3.6)              # 5.7 m^2; 1 by 1.5 m filled
    (at, face), = stations
    sk, = told
    assert 0.5 <= len(sk.points) * 0.25 and '5.' in sk.reason or '6.' in sk.reason
    assert math.dist(at, (17.1, 2.3)) < 0.6                      # over its middle
    assert math.dist(at, face) == pytest.approx(10.0, abs=0.1)


def test_places_that_touch_make_one_piece_corners_too():
    from wukong_mission.house_task import pieces_of
    ell = [(0.25, 0.25), (0.75, 0.25), (1.25, 0.25), (1.25, 0.75), (1.75, 1.25)]   # and a corner
    far = [(5.25, 0.25), (5.25, 0.75)]
    one, two = pieces_of(np.array(far + ell), 0.5)
    assert sorted(map(tuple, one)) == sorted(ell) and sorted(map(tuple, two)) == far
    assert pieces_of(np.empty((0, 2)), 0.5) == []


def test_a_hole_in_the_roof_seen_is_told_of_from_half_a_square_metre_with_what_lies_by_it():
    from wukong_mission.house_task import roof_not_seen
    box = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)]
    n, e = (v.ravel() for v in np.meshgrid(np.arange(-2.0, 12.0, 0.1), np.arange(-2.0, 12.0, 0.1),
                                           indexing='ij'))
    on = (n > 0.0) & (n < 10.0) & (e > 0.0) & (e < 10.0)

    def told(n0, n1, e0, e1):
        hole = (n > n0) & (n < n1) & (e > e0) & (e < e1)
        hm = HeightMap.from_points(np.column_stack([n, e, np.where(on, 5.0, 0.0)])[~hole],
                                   res=0.2, ground_level=0.0)
        return roof_not_seen(box, hm, 0.6, 0.5, 1.0)
    assert told(4.0, 5.0, 4.0, 5.0) == []              # a gap between two scans' rays
    sk, = told(4.0, 6.0, 4.0, 6.6)                     # 5.2 m^2: 0.8 m by 1.4 m after the fill
    cells = np.array(sk.points)
    assert sk.label == 'roof not seen 1 of 1' and sk.segments == 1 and sk.cell == 0.5
    assert '5.0 m^2' in sk.reason or '5.2 m^2' in sk.reason or '6.0 m^2' in sk.reason
    # All of the hole, and a metre round it; no further.
    assert cells[:, 0].min() == pytest.approx(3.25, abs=0.26)
    assert cells[:, 0].max() == pytest.approx(6.75, abs=0.26)
    assert cells[:, 1].min() == pytest.approx(3.25, abs=0.26)
    assert cells[:, 1].max() == pytest.approx(7.35, abs=0.26)
    assert sk.start[1] < 4.2 and sk.end[1] > 6.4 and sk.start[0] == sk.end[0]   # the way it runs


# -- where the drone may come straight down (a charge that will not cover the way home) ---

def test_the_drone_may_come_down_only_where_all_below_was_seen_free_and_no_margin_reaches():
    """
    A column 3 m round seen free from 10 m to the ground, about N 5 E 5; a box beside it.

    The truth of whole scenes is asked in sim/mission_check.py: every place given on
    every scene keeps the house's and the trees' margins on the way down.
    """
    from wukong_perception.voxels import Column, VoxelMap
    t = HouseTask(world(), GutterRequest('x', 'nearest', []), (0.0, 0.0), '/tmp', FakeJudge(),
                  'x', facing=0.0)
    open_air = Planner(t.world.limits, home=t.start)
    assert not t.may_land(open_air, (5.0, 5.0, 6.0))             # nothing seen yet
    assert t.land_spots([GoTo(5.0, 5.0, 6.0)], t.world.limits) == []
    t.voxels = VoxelMap(t.start)
    t.voxels.assume_free(Column((5.0, 5.0), 3.0, 0.0, 10.0))
    t._ground = 0.0
    assert t.may_land(open_air, (5.0, 5.0, 6.0))
    assert t.may_land(open_air, (5.0, 6.5, 6.0))                 # a metre round it still seen
    assert not t.may_land(open_air, (5.0, 7.5, 6.0))             # the rim: not all of it
    assert not t.may_land(open_air, (5.0, 5.0, 12.0))            # from above what was seen
    assert not t.may_land(open_air, (15.0, 5.0, 6.0))            # never looked at
    # A wall 3.5 m off: its margin (2 m) does not reach the place; one 1.5 m off does.
    far = Planner(dataclasses.replace(t.world.limits, no_fly=(Box(8.5, 12.0, 0.0, 10.0, 4.0),)),
                  home=t.start)
    near = Planner(dataclasses.replace(t.world.limits, no_fly=(Box(6.5, 12.0, 0.0, 10.0, 4.0),)),
                   home=t.start)
    assert far.free((5.0, 5.0, 6.0)) and near.free((5.0, 5.0, 6.5))   # above the margin: free
    assert t.may_land(far, (5.0, 5.0, 6.0)) and not t.may_land(near, (5.0, 5.0, 6.5))
    # Something that hangs: a zone that begins above the lowest altitude flown at.

    class Hanging(Box):
        def inflated(self, margin):
            return self

        def contains(self, north, east, altitude):
            return 3.0 <= altitude <= 4.5 and Box.contains(self, north, east, altitude)
    bough = Planner(dataclasses.replace(
        t.world.limits, no_fly=(Hanging(4.0, 6.0, 4.0, 6.0, 10.0),)), home=t.start)
    assert bough.free((5.0, 5.0, 6.0)) and bough.free((5.0, 5.0, 1.5))
    assert not t.may_land(bough, (5.0, 5.0, 6.0)) and t.may_land(bough, (5.0, 8.0 - 1.5, 6.0))
    # Of the trail and of what a decision plans, each once; by the limits last given.
    t.trail = [(0.0, 0.0, 6.0), (5.0, 5.0, 6.0), (5.0, 7.5, 6.0), (5.0, 5.0, 6.0)]
    plan = [GoTo(5.0, 6.5, 6.0), Scan('x'), GoTo(15.0, 5.0, 6.0)]
    assert t.land_spots(plan, far.limits) == [(5.0, 5.0, 6.0), (5.0, 6.5, 6.0)]
    assert t.land_spots(None, None) == [(5.0, 5.0, 6.0)]
    assert t.land_spots(None, near.limits) == []
    # Something seen in the column, half a metre off the place, 2 m up: not there.
    t.voxels.add_rays((5.5, 5.0, 9.0), np.array([[5.5, 5.0, 2.0]]), np.array([True]))
    assert not t.may_land(open_air, (5.0, 5.0, 6.0))
    assert t.may_land(open_air, (5.0, 3.5, 6.0))                 # 1.6 m from it: clear

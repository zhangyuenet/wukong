# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""The site prior: reading it, placing it by what is measured, and what it forbids."""

import dataclasses
import math
import types

import numpy as np
import pytest
from wukong_flight.skills import check_plan, Decide, GoTo, Land, Limits, TakePhoto
from wukong_mission.classify import WhatIsIt
from wukong_mission.gutter_task import GutterRequest
from wukong_mission.house_task import (HouseTask, LOOK_AT, measured_pieces, SEEN_BUILDINGS,
                                       SEEN_OTHER, SURVEY_STEP, WHAT_IT_IS)
from wukong_mission.judge import FakeJudge
from wukong_mission.prior import (agreed_pieces, building_cells, building_labels, load_prior,
                                  measured_as_given, over_column, place, place_each,
                                  Placement, PLAIN_SIGHT, PRIOR_BUILDINGS, PRIOR_OTHER,
                                  save_heights, SitePrior, target_mask, unplaced, whole_pieces,
                                  zones)
from wukong_mission.world import load_world, WorldMap
from wukong_perception.heightmap import crowns, HeightMap, Rectangle

RES = 0.5
ORIGIN = (-5.0, -20.0)
SHAPE = (70, 80)                    # north -5 .. 30, east -20 .. 20


def _gable(n, e, center=(15.0, 0.0), size=(14.0, 9.0), eave=5.0, pitch=40.0):
    """Heights of a gable roof, its ridge north-south; nan off it."""
    dn, de = n - center[0], e - center[1]
    on = (np.abs(dn) <= size[0] / 2) & (np.abs(de) <= size[1] / 2)
    h = eave + (size[1] / 2 - np.abs(de)) * math.tan(math.radians(pitch))
    return np.where(on, h, np.nan)


def _scene(n, e, shed=True):
    """Return the buildings' heights: the house, a neighbour 3 m east, a shed behind."""
    out = np.fmax(_gable(n, e), _gable(n, e, center=(14.0, 11.5), size=(12.0, 8.0)))
    if shed:
        out = np.fmax(out, np.where((np.abs(n - 26.0) <= 1.5) & (np.abs(e + 8.0) <= 2.0),
                                    2.6, np.nan))
    return out


def _tree(n, e, at=(28.0, 6.0), radius=3.0, top=15.0):
    return np.where(np.hypot(n - at[0], e - at[1]) <= radius, top, np.nan)


def _prior(offset=(0.0, 0.0), shed=True, tree_top=15.0, error=2.5, snow=None, sub=5):
    """Return the scene as a prior shows it: everything off by offset (north, east)."""
    fine = RES / sub
    n = ORIGIN[0] + (np.arange(SHAPE[0] * sub) + 0.5) * fine
    e = ORIGIN[1] + (np.arange(SHAPE[1] * sub) + 0.5) * fine
    gn, ge = np.meshgrid(n, e, indexing='ij')
    tn, te = gn - offset[0], ge - offset[1]          # where things truly are

    def cells(h):                                    # the highest in each cell, as lidar's
        h = np.nan_to_num(h, nan=-np.inf).reshape(SHAPE[0], sub, SHAPE[1], sub).max((1, 3))
        return np.where(np.isfinite(h), h, np.nan)
    return SitePrior(ORIGIN, RES, cells(_scene(tn, te, shed)),
                     cells(_tree(tn, te, top=tree_top)), position_error=error, snow=snow)


def _points(seen=lambda n, e: np.ones(n.shape, dtype=bool), step=0.05):
    """Return points of the true scene, as scans give them, where seen() says so."""
    n, e = np.meshgrid(np.arange(-5.0, 30.0, step), np.arange(-20.0, 20.0, step),
                       indexing='ij')
    h = np.fmax(_scene(n, e), _tree(n, e))
    h = np.where(np.isfinite(h), h, 0.0)                     # the ground where nothing stands
    keep = seen(n, e)
    return np.column_stack([n[keep], e[keep], h[keep]])


def test_load_world_reads_the_prior_beside_the_map(tmp_path):
    p = _prior()
    save_heights(str(tmp_path / 'prior.npz'), p.origin, p.res, p.buildings, p.other)
    (tmp_path / 'map.yaml').write_text(
        'name: t\nsearch_radius: 30\nprior:\n  heights: prior.npz\n  date: "2023-05-20"\n'
        '  position_error: 2.0\n  weather: {date: "2026-12-06", snow: false}\n')
    w = load_world(str(tmp_path / 'map.yaml'))
    assert w.prior.buildings.shape == SHAPE and w.prior.origin == ORIGIN
    assert w.prior.position_error == 2.0 and w.prior.snow is False
    assert np.nanmax(w.prior.buildings) == pytest.approx(np.nanmax(p.buildings), abs=1e-4)
    assert 'site prior' in w.describe() and 'no snow' in w.describe()
    assert load_prior({'weather': {'snow': True}}, str(tmp_path)).snow is True
    with pytest.raises(ValueError):
        load_prior({'position_error': -1}, str(tmp_path))


def test_the_prior_is_placed_where_the_measured_buildings_are():
    """Off by 1.25 m north, 1.5 m west: placed back within half a metre."""
    p = _prior(offset=(1.25, -1.5))
    got = place(p, _points(), unplaced(p))
    assert got.support > 100.0 and 0.5 <= got.error <= 0.75
    assert math.dist(got.shift, (-1.25, 1.5)) <= got.error
    # Placed again, it stays where it is.
    assert place(p, _points(), got).shift == pytest.approx(got.shift, abs=0.25)


def test_a_prior_off_by_more_than_it_says_stays_where_it_was():
    p = _prior(offset=(3.0, 0.0), error=2.0)
    now = unplaced(p)
    assert place(p, _points(), now) is now


def test_placing_bears_a_structure_missing_and_trees_grown():
    """The shed was built since the data was taken, and the tree grew 3 m."""
    p = _prior(offset=(-1.0, 1.0), shed=False, tree_top=12.0)
    got = place(p, _points(), unplaced(p))
    assert got.shift == pytest.approx((1.0, -1.0), abs=0.25)


def test_a_prior_given_within_less_than_half_a_metre_is_confirmed():
    """Codex, PR 20: it was never placed, and added no zone all the flight."""
    p = _prior(error=0.3)
    got = place(p, _points(), unplaced(p))
    assert got.support > 0 and got.error == pytest.approx(0.5)      # no closer than that
    assert math.dist(got.shift, (0.0, 0.0)) <= 0.25
    far = _prior(offset=(0.0, 1.0), error=0.3)                       # 1 m off, said 0.3 m
    assert place(far, _points(), unplaced(far)).support == 0
    t = _task(p)
    t.depth = _Scans(_points(step=0.1))
    t._place_prior(HeightMap.from_points(t.depth.clouds[0], res=0.2, ground_level=0.0))
    assert PRIOR_OTHER in [getattr(z, 'name', '') for z in t._limits(()).no_fly]


def test_too_little_seen_does_not_place_the_prior():
    p = _prior(offset=(1.0, 0.0))
    corner = _points(lambda n, e: (n < 9.5) & (np.abs(e) < 3.0))     # the gable end's foot
    assert place(p, corner, unplaced(p)).support == 0


def _scores_shift_by_shift(prior, points, now, step=0.25, cap=2.0, raised=1.0,
                           min_error=0.5):
    """Score every shift as place() did before it shared the blocks' maxima: a reference."""
    q = int(round(prior.res / step))
    reach = max(now.error, min_error + step)
    k = int(math.floor(reach / step + 1e-9))
    rows, cols = prior.buildings.shape
    g0 = (prior.origin[0] + now.shift[0] - k * step, prior.origin[1] + now.shift[1] - k * step)
    gi = np.floor((points[:, 0] - g0[0]) / step).astype(int)
    gj = np.floor((points[:, 1] - g0[1]) / step).astype(int)
    shape = (rows * q + 2 * k, cols * q + 2 * k)
    ok = (gi >= 0) & (gi < shape[0]) & (gj >= 0) & (gj < shape[1])
    grid = np.full(shape, -np.inf)
    np.maximum.at(grid, (gi[ok], gj[ok]), points[ok, 2])
    built = np.nan_to_num(prior.buildings, nan=0.0)
    free = ~np.isfinite(prior.other)
    scores = {}
    for a in range(-k, k + 1):
        for b in range(-k, k + 1):
            if math.hypot(a, b) * step > reach + 1e-9:
                continue
            m = grid[a + k:a + k + rows * q, b + k:b + k + cols * q]
            m = m.reshape(rows, q, cols, q).max(axis=(1, 3))
            use = np.isfinite(m) & free & ((m >= raised) | (built >= raised))
            if use.any():
                scores[(a, b)] = (float(np.minimum(np.abs(m[use] - built[use]), cap).mean()),
                                  float((use & (built >= raised)).sum()) * prior.res ** 2)
    return scores


def test_placing_scores_every_shift_as_shift_by_shift():
    """Sharing the blocks' maxima across shifts, and skipping cells no point reaches."""
    rng = np.random.default_rng(5)
    p = _prior(offset=(1.3, -0.7))
    windows = [lambda n, e: np.ones(n.shape, dtype=bool),
               lambda n, e: (n < 12.0) & (e < 5.0),
               lambda n, e: np.hypot(n - 15.0, e - 11.0) < 6.0,
               lambda n, e: (n > 25.0) & (e < -5.0)]
    compared = 0
    for seen in windows:
        pts = _points(seen, step=0.2)
        pts = pts + rng.normal(0.0, 0.05, pts.shape)
        for now in (unplaced(p), Placement((-1.0, 0.5), 0.9, 40.0, 0.2)):
            got = place(p, pts, now, min_support=1.0)
            scores = _scores_shift_by_shift(p, pts, now)
            if not scores:
                assert got is now
                continue
            (a, b), (score, support) = min(scores.items(), key=lambda kv: kv[1][0])
            if got is now:          # too far, or no narrower: nothing to compare
                continue
            assert got.shift == (round(now.shift[0] + a * 0.25, 3),
                                 round(now.shift[1] + b * 0.25, 3))
            assert got.score == round(score, 3) and got.support == round(support, 1)
            compared += 1
    assert compared >= 6


def test_the_house_to_inspect_is_the_building_on_the_lot_or_the_nearest():
    p = _prior()
    lot = ((-4.0, -5.5), (-4.0, 5.5), (30.0, 5.5), (30.0, -5.5))
    on = target_mask(p, lot, (0.0, 0.0))
    n, e = p.cell_centres()
    assert on.any() and np.abs(e[on]).max() <= 5.0                   # the house, not next door
    assert (target_mask(p, (), (0.0, 0.0)) == on).all()              # the nearest, too
    far = target_mask(p, (), (14.0, 25.0))                           # nearest is the neighbour
    assert e[far].min() >= 7.0
    rect = Rectangle((14.0, 11.5), 12.0, 8.0, 0.0)                   # measured: the neighbour
    assert (target_mask(p, lot, (0.0, 0.0), around=rect) == far).all()


def test_zones_leave_the_house_out_and_keep_their_margin_wherever_the_prior_may_lie():
    p = _prior()
    target = target_mask(p, (), (0.0, 0.0))
    near = {z.name: z for z in zones(p, Placement((0.0, 0.0), 0.5), target, 2.0, 3.0)}
    far = {z.name: z for z in zones(p, unplaced(p), target, 2.0, 3.0)}
    built, other = near[PRIOR_BUILDINGS], near[PRIOR_OTHER]
    assert other.margin == 3.5 and built.margin == 2.5
    assert far[PRIOR_OTHER].margin == 5.5 and far[PRIOR_BUILDINGS].margin == 4.5
    assert built.height_at(15.0, 0.0) is None                        # the house: measured
    assert built.height_at(15.0, 4.25) is None                       # its east eave
    ridge = 5.0 + 4 * math.tan(math.radians(40))
    assert built.height_at(14.0, 11.5) == pytest.approx(ridge, abs=0.5)
    # A leg along the house's east eave, 2.5 m from the neighbour: too near it while the
    # prior may lie 2.5 m off.
    leg = [GoTo(15.0, 5.0, 7.0), GoTo(10.0, 5.0, 7.0), Land()]
    lim = Limits(max_altitude=18, max_distance=45)
    assert not check_plan(leg, dataclasses.replace(lim, no_fly=tuple(far.values())),
                          initial=(15.0, 5.0, 7.0)).ok
    # Shifted to where it lies.
    moved = {z.name: z for z in zones(p, Placement((0.0, -3.0), 0.5), target, 2.0, 3.0)}
    assert moved[PRIOR_OTHER].height_at(28.0, 3.0) == pytest.approx(15.0)


def test_a_neighbour_measured_as_the_prior_gives_it_keeps_the_margin_measured():
    """Its cells seen go to the zones of what was seen; those not seen keep the prior's."""
    p = _prior()
    placed = Placement((0.0, 0.0), 0.5, support=100.0)
    west_half = _points(lambda n, e: e < 11.5)                     # its west half seen
    hm = HeightMap.from_points(west_half, res=0.2, ground_level=0.0)
    seen = measured_as_given(p, placed, hm)
    n, e = p.cell_centres()
    neighbour = np.isfinite(p.buildings) & (e > 7.0)
    assert seen[neighbour & (e < 11.0)].all() and not seen[neighbour & (e > 12.0)].any()
    built = {z.name: z for z in zones(p, placed, target_mask(p, (), (0.0, 0.0)), 2.0, 3.0,
                                      seen)}[PRIOR_BUILDINGS]
    assert built.height_at(14.0, 8.0) is None and built.height_at(14.0, 14.0) is not None
    # Measured lower than the prior says (taken down since, or seen in part): kept.
    flat = HeightMap.from_points(np.column_stack([west_half[:, :2], west_half[:, 2] * 0.0]),
                                 res=0.2, ground_level=0.0)
    assert not measured_as_given(p, placed, flat)[neighbour].any()


def test_what_is_measured_within_the_prior_s_building_and_no_higher_is_that_building():
    """Not a branch above a roof, and not where the prior has a tree."""
    p = _prior()
    placed = Placement((0.0, 0.0), 0.5, support=100.0)
    pts = _points()
    branch = np.array([[15.0, -2.0, 9.5], [15.05, -2.0, 9.5]])       # 2 m over the roof
    hm = HeightMap.from_points(np.vstack([pts, branch]), res=0.2, ground_level=0.0)
    got = building_cells(p, placed, hm)
    assert got[hm.cell(15.0, 2.0)] and got[hm.cell(14.0, 11.5)]       # the house, the neighbour
    assert not got[hm.cell(15.0, -2.0)]                               # the branch over the roof
    assert not got[hm.cell(28.0, 6.0)] and not got[hm.cell(2.0, 0.0)]  # the tree; the ground
    wall = np.column_stack([np.arange(12.0, 18.0, 0.05), np.full(120, 4.4), np.full(120, 3.0)])
    wall = HeightMap.from_points(wall, res=0.2, ground_level=0.0)
    assert building_cells(p, placed, wall)[wall.cell(15.0, 4.4)]      # a wall, seen from the side


def test_a_tree_missing_from_the_prior_in_the_gap_stays_a_crown():
    """Codex, PR 20: cell by cell, its branches by the walls took the buildings' margin."""
    p = _prior()                                     # the gap from east 4.5 to 7.5, no tree
    placed = Placement((0.0, 0.0), 1.0, support=100.0)
    n, e = np.meshgrid(np.arange(13.0, 17.0, 0.1), np.arange(4.6, 7.4, 0.1), indexing='ij')
    crown = np.hypot(n - 15.0, e - 6.0) <= 1.4
    tree = np.column_stack([n[crown], e[crown], np.full(crown.sum(), 4.0)])
    roof = _points(lambda n, e: (np.abs(n - 15.0) < 1.0) & (np.abs(e + 2.0) < 1.0))
    hm = HeightMap.from_points(np.vstack([tree, roof]), res=0.2, ground_level=0.0)
    raised = np.nan_to_num(hm.top, nan=-1.0) >= 0.8
    cells = building_cells(p, placed, hm)
    assert cells[hm.cell(15.0, 4.8)]                 # by the wall, cell by cell: agreed
    assert not cells[hm.cell(15.0, 6.0)]             # the gap's middle: no building near
    whole = whole_pieces(raised, cells)
    assert not whole[hm.cell(15.0, 4.8)] and not whole[hm.cell(15.0, 6.0)]   # the tree
    assert whole[hm.cell(15.0, -2.0)]                # the piece of roof


def _agreed(p, placed, pts):
    """Return agreed_pieces over every raised cell of a height map of pts, as a grid."""
    hm = HeightMap.from_points(pts, res=0.2, ground_level=0.0)
    ij = np.argwhere(np.nan_to_num(hm.top, nan=-1.0) >= 0.8)
    out = np.zeros(hm.top.shape, dtype=bool)
    ok = agreed_pieces(p, placed, ij, hm.origin, hm.res, hm.top[ij[:, 0], ij[:, 1]])
    out[ij[ok, 0], ij[ok, 1]] = True
    return hm, out


def _wall(n0, n1, e0, e1, h):
    """Points of a wall seen from the side, under a roof edge not seen: h high."""
    n, e = np.meshgrid(np.arange(n0, n1, 0.05), np.arange(e0, e1, 0.05), indexing='ij')
    return np.column_stack([n.ravel(), e.ravel(), np.full(n.size, h)])


def test_a_roof_seen_in_part_is_the_prior_s_building_wherever_within_its_claim_it_lies():
    """
    The owner's case: the outline short of the roof's edge, the prior placed 0.5 m off.

    The neighbour's west wall, seen from the side under an edge not seen, lies a metre
    off the outline as placed; its roof, seen beside it, is as the prior gives it.
    """
    p = _prior(offset=(0.0, 0.5))                    # shown 0.5 m east of where it is
    n, e = p.cell_centres()
    short = np.where((e > 6.5) & (e < 8.5), np.nan, p.buildings)   # the lidar's edge
    p = dataclasses.replace(p, buildings=short)
    placed = Placement((0.0, 0.0), 1.25, support=100.0)
    roof = _points(lambda n, e: (n > 10.0) & (n < 18.0) & (e >= 7.9) & (e < 11.0))
    wall = _wall(10.0, 18.0, 7.5, 7.9, 4.0)
    pts = np.vstack([roof, wall])
    hm = HeightMap.from_points(pts, res=0.2, ground_level=0.0)
    raised = np.nan_to_num(hm.top, nan=-1.0) >= 0.8
    assert not whole_pieces(raised, building_cells(p, placed, hm))[hm.cell(14.0, 9.0)]
    hm, got = _agreed(p, placed, pts)
    assert got[hm.cell(14.0, 7.6)] and got[hm.cell(14.0, 10.0)]
    # The wall alone, none of the roof seen: nothing measured as the prior gives it.
    hm, got = _agreed(p, placed, wall)
    assert not got.any()


def test_a_tree_missing_from_the_prior_by_a_wall_stays_a_crown_at_every_shift():
    """
    Codex, PR 20: no positive support, though a shift within the claim covers it.

    A small crown by the neighbour's east wall, lower than its eaves; moved 1.25 m east,
    the prior's building would lie under all of it.
    """
    p = _prior()
    placed = Placement((0.0, 0.0), 1.25, support=100.0)
    n, e = np.meshgrid(np.arange(13.0, 15.0, 0.05), np.arange(15.6, 17.2, 0.05), indexing='ij')
    crown = np.hypot(n - 14.0, e - 16.4) <= 0.7
    tree = np.column_stack([n[crown], e[crown], np.full(crown.sum(), 4.0)])
    moved = Placement((0.0, 1.25), 1.25, support=100.0)
    hm = HeightMap.from_points(tree, res=0.2, ground_level=0.0)
    raised = np.nan_to_num(hm.top, nan=-1.0) >= 0.8
    assert whole_pieces(raised, building_cells(p, moved, hm))[hm.cell(14.0, 16.4)]
    hm, got = _agreed(p, placed, tree)
    assert not got.any()


def _owners_case():
    """Return the prior and placement of test_a_roof_seen_in_part_..., and the wall alone."""
    p = _prior(offset=(0.0, 0.5))                    # shown 0.5 m east of where it is
    n, e = p.cell_centres()
    p = dataclasses.replace(p, buildings=np.where((e > 6.5) & (e < 8.5), np.nan, p.buildings))
    return p, Placement((0.0, 0.0), 1.25, support=100.0), _wall(10.0, 18.0, 7.5, 7.9, 4.0)


def test_a_wall_a_model_said_is_a_building_is_the_prior_s_where_it_lies_as_a_whole():
    """
    The owner's wall alone, none of its roof seen: a model's word is the support it lacks.

    Said of a crown standing off the building, it makes no building: most of the crown
    lies off it at every shift within the claim.
    """
    p, placed, wall = _owners_case()
    hm = HeightMap.from_points(wall, res=0.2, ground_level=0.0)
    ij = np.argwhere(np.nan_to_num(hm.top, nan=-1.0) >= 0.8)
    args = (p, placed, ij, hm.origin, hm.res, hm.top[ij[:, 0], ij[:, 1]])
    assert not agreed_pieces(*args).any()
    assert agreed_pieces(*args, confirmed=np.ones(len(ij), dtype=bool)).all()
    few = np.zeros(len(ij), dtype=bool)
    few[:10] = True                                  # 0.4 m^2: less than the evidence
    assert not agreed_pieces(*args, confirmed=few).any()
    # A piece of it too small to hold the evidence, all of it said a building, is one.
    bit = HeightMap.from_points(_wall(13.0, 13.6, 7.5, 7.9, 4.0), res=0.2, ground_level=0.0)
    ij = np.argwhere(np.nan_to_num(bit.top, nan=-1.0) >= 0.8)
    args = (p, placed, ij, bit.origin, bit.res, bit.top[ij[:, 0], ij[:, 1]])
    assert len(ij) * 0.04 < 0.5 and not agreed_pieces(*args).any()
    assert agreed_pieces(*args, confirmed=np.ones(len(ij), dtype=bool)).all()
    n, e = np.meshgrid(np.arange(11.0, 17.0, 0.05), np.arange(3.5, 9.0, 0.05), indexing='ij')
    crown = np.hypot(n - 14.0, e - 5.8) <= 2.5      # in the gap, its east side by the wall
    hm = HeightMap.from_points(np.column_stack([n[crown], e[crown], np.full(crown.sum(), 4.5)]),
                               res=0.2, ground_level=0.0)
    ij = np.argwhere(np.nan_to_num(hm.top, nan=-1.0) >= 0.8)
    assert not agreed_pieces(p, placed, ij, hm.origin, hm.res, hm.top[ij[:, 0], ij[:, 1]],
                             confirmed=np.ones(len(ij), dtype=bool)).any()


def test_a_chimney_or_a_hedge_in_the_prior_does_not_make_the_building_by_it_a_crown():
    """The rest on a roof, or lower than PLAIN_SIGHT, is not what was measured there."""
    p = _prior()
    n, e = p.cell_centres()
    other = np.array(p.other)
    chimney = (np.abs(n - 14.25) < 0.5) & (np.abs(e - 10.25) < 0.3)
    other[chimney] = p.buildings[chimney] + 1.1      # over the neighbour's roof
    hedge = (n > 9.0) & (n < 19.0) & (np.abs(e - 7.25) < 0.3)
    other[hedge] = 1.8                               # in the gap, by its west wall
    crown = (n > 9.0) & (n < 19.0) & (np.abs(e - 4.75) < 0.3)
    other[crown] = 4.0                               # in the gap, by the house's east wall
    p = dataclasses.replace(p, other=other)
    placed = Placement((0.0, 0.0), 0.5, support=100.0)
    hm = HeightMap.from_points(_points(), res=0.2, ground_level=0.0)
    got = building_cells(p, placed, hm)
    assert got[hm.cell(14.25, 10.25)] and got[hm.cell(14.0, 9.6)]    # by the chimney
    wall = HeightMap.from_points(np.vstack([_wall(10.0, 18.0, 7.5, 7.7, 3.0),
                                            _wall(10.0, 18.0, 4.3, 4.5, 3.0)]),
                                 res=0.2, ground_level=0.0)
    got = building_cells(p, placed, wall)
    assert got[wall.cell(14.0, 7.6)]                 # by the hedge
    assert not got[wall.cell(14.0, 4.4)]             # by a crown


def test_a_building_measured_in_part_is_placed_by_itself_more_closely():
    """The whole prior within 1 m; the neighbour, its west half seen, within 0.5 m."""
    p = _prior(offset=(0.0, 0.5))
    whole = Placement((0.0, -0.5), 1.0, support=100.0)
    labels, count = building_labels(p)
    n, e = p.cell_centres()
    house = labels[int((15.0 - ORIGIN[0]) / RES), int((0.0 - ORIGIN[1]) / RES)]
    neighbour = labels[int((14.0 - ORIGIN[0]) / RES), int((11.5 - ORIGIN[1]) / RES)]
    west_half = _points(lambda n, e: (e > 6.0) & (e < 11.5), step=0.1)
    each = place_each(p, west_half, whole, labels, count, skip={house})
    assert house not in each and neighbour in each
    assert each[neighbour].error < 1.0 and math.dist(each[neighbour].shift, (0.0, -0.5)) <= \
        each[neighbour].error
    built = [z for z in zones(p, whole, labels == house, 2.0, 3.0, None, labels, each)
             if z.name == PRIOR_BUILDINGS]
    assert sorted(z.margin for z in built)[0] == pytest.approx(2.0 + each[neighbour].error)
    assert max(z.margin for z in built) == pytest.approx(3.0)        # the shed: as a whole


def test_something_over_the_open_column_asks_for_another_spot():
    p = _prior()
    assert over_column(p, (0.0, 0.0), 3.5, 1.5) is None
    assert 'a tree or a pole' in over_column(p, (30.0, 6.0), 3.5, 1.5)
    assert 'a building' in over_column(p, (10.0, -3.0), 3.5, 1.5)
    assert over_column(p, (28.0, 13.5), 3.5, 1.5) is None              # its crown 4.5 m off


def test_what_stands_lower_than_a_person_is_in_plain_sight():
    """A car parked on the takeoff spot when the data was taken: no refusal, no zone."""
    p = _prior()
    n, e = p.cell_centres()
    car = (np.abs(n - 0.5) <= 2.35) & (np.abs(e) <= 0.95)
    other = np.where(car, 1.6, p.other)
    parked = dataclasses.replace(p, other=other)
    assert over_column(parked, (0.0, 0.0), 3.5, 1.5) is not None
    assert over_column(parked, (0.0, 0.0), 3.5, PLAIN_SIGHT) is None
    assert _task(parked).before_takeoff() is None
    rest = [z for z in zones(parked, unplaced(parked), None, 2.0, 3.0) if z.name == PRIOR_OTHER]
    assert rest and not rest[0].contains(0.5, 0.0, 1.0)
    assert min(rest[0].cells.values()) >= PLAIN_SIGHT
    # A shed as low is a building: it keeps its zone. 同样矮的棚屋是建筑，照样是禁飞区。
    built = [z for z in zones(p, unplaced(p), None, 2.0, 3.0) if z.name == PRIOR_BUILDINGS]
    assert built[0].contains(26.0, -8.0, 2.0)


def test_the_prior_leaves_the_open_column_to_the_operators_look():
    """Its cells in the column, where it now lies, are no zone; those outside keep theirs."""
    p = _prior()
    placed = Placement((-25.0, -6.0), 0.5, support=100.0)    # the tree over the takeoff point
    rest = [z for z in zones(p, placed, None, 2.0, 3.0, column=((0.0, 0.0), 2.5))
            if z.name == PRIOR_OTHER][0]
    whole = [z for z in zones(p, placed, None, 2.0, 3.0) if z.name == PRIOR_OTHER][0]
    assert whole.contains(0.0, 0.0, 10.0) and not rest.contains(0.0, 0.0, 10.0)
    assert rest.contains(3.2, 0.0, 10.0) and rest.part_near((0.0, 0.0), 2.5) is None
    assert len(whole.cells) - len(rest.cells) == len(whole.part_near((0.0, 0.0), 2.5).cells)


def test_the_site_gives_the_open_columns_radius(tmp_path):
    (tmp_path / 'map.yaml').write_text('name: t\nsearch_radius: 30\n'
                                       'takeoff:\n  open_column_radius: 2.5\n')
    w = load_world(str(tmp_path / 'map.yaml'))
    assert w.open_column_radius == 2.5
    t = HouseTask(w, GutterRequest('x', 'nearest', []), (1.0, 2.0), '/tmp', FakeJudge(), 'x')
    assert t.column_radius == 2.5 and t.world.limits.column_radius == 2.5
    assert t.world.limits.column_body == pytest.approx(t.explore.radius + 0.25)
    assert t._in_column((1.0, 2.75, 5.0)) and not t._in_column((1.0, 2.8, 5.0))
    assert _task(None).column_radius == 3.5                           # SurveyConfig's
    (tmp_path / 'map.yaml').write_text('name: t\ntakeoff:\n  open_column_radius: 0\n')
    with pytest.raises(ValueError):
        load_world(str(tmp_path / 'map.yaml'))


def _task(prior, lot=()):
    lim = Limits(max_altitude=18, max_distance=45, lot=tuple(lot))
    w = WorldMap('test', (), lim, 69, 42, search_radius=30.0, prior=prior)
    return HouseTask(w, GutterRequest('x', 'nearest', []), (0.0, 0.0), '/tmp', FakeJudge(), 'x')


def test_no_takeoff_with_snow_on_the_site():
    assert 'snow lies on the site' in _task(_prior(snow=True)).before_takeoff()
    assert _task(_prior(snow=False)).before_takeoff() is None
    assert _task(dataclasses.replace(_prior(), snow=None)).before_takeoff() is None


def test_survey_plans_keep_clear_of_what_the_prior_shows_once_it_is_placed():
    """A leg into the tree behind the house is refused before the tree is seen."""
    t = _task(_prior())
    assert t._limits(()).no_fly == ()                                  # not placed yet
    t.placement = Placement((0.0, 0.0), 0.5, support=100.0)
    lim = t._limits(())
    names = [getattr(z, 'name', '') for z in lim.no_fly]
    assert PRIOR_BUILDINGS in names and PRIOR_OTHER in names
    leg = [GoTo(0.0, 0.0, 6.0), GoTo(24.0, 3.0, 6.0), Land()]         # within the tree's margin
    assert not check_plan(leg, lim, initial=(0.0, 0.0, 6.0)).ok
    assert check_plan(leg, t.world.limits, initial=(0.0, 0.0, 6.0)).ok


def test_the_prior_gives_its_house_and_the_rest_where_it_lies_on_a_measured_grid():
    """Where an eave's roof was not seen, its gutter may go on along these (runs_on)."""
    t = _task(_prior())
    hm = HeightMap((-5.0, -20.0), 0.2, np.full((175, 200), np.nan), ground_level=0.5)
    assert t._prior_on(hm) == (None, None, 0.0)                       # not placed yet
    t.placement = Placement((0.0, -3.0), 0.5, support=100.0)
    house, rest, error = t._prior_on(hm)
    assert house.shape == rest.shape == hm.top.shape and error == 0.5

    def at(grid, n, e):
        return grid[hm.cell(n, e)]
    ridge = 5.0 + 4.5 * math.tan(math.radians(40))
    assert at(house, 15.0, -3.0) == pytest.approx(ridge - 0.5, abs=0.3)  # above hm's ground
    assert np.isnan(at(house, 15.0, 3.0))                             # where it no longer lies
    assert np.isnan(at(house, 14.0, 8.5))                             # the neighbour's
    assert at(rest, 28.0, 3.0) == pytest.approx(15.0 - 0.5)            # the tree behind
    assert np.isnan(at(rest, 15.0, -3.0))


class _Scans:
    def __init__(self, *clouds):
        self.clouds = list(clouds)


def test_the_prior_is_placed_as_the_survey_measures():
    t = _task(_prior(offset=(1.0, 1.0)))
    t.depth = _Scans(_points(step=0.1))
    t._place_prior(HeightMap.from_points(t.depth.clouds[0], res=0.2, ground_level=0.0))
    assert t.placement.shift == pytest.approx((-1.0, -1.0), abs=0.25)
    assert t.placement.error == pytest.approx(0.5)


class _Says:
    """Stands in for the model: says kind, with confidence, of whatever it is shown."""

    def __init__(self, kind='building', confidence='high'):
        self.kind, self.confidence, self.shown = kind, confidence, []

    def what_is_it(self, photo, points, out):
        self.shown.append(np.asarray(points))
        return WhatIsIt(kind=self.kind, confidence=self.confidence, notes='test')


def _facing(turn, eye):
    """Return the heading of a turn towards its look_at, from eye (north, east, ...)."""
    return math.atan2(turn.look_at[1] - eye[1], turn.look_at[0] - eye[0])


def _surveying(said, between=False, wall=None, least=None):
    """
    Set up the owner's case in flight: the house's roof and, across the gap, the wall alone.

    The prior placed already, the gimbal camera on; between: a tall crown stands in
    the gap, between the drone and the wall; wall: the wall's points, if not all of it.
    least: the least a look needs (SurveyConfig.look_least), if not as configured.
    """
    p, placed, whole = _owners_case()
    wall = whole if wall is None else wall
    house = _points(lambda n, e: (n > 7.0) & (n < 23.0) & (e < 7.4), step=0.1)
    pts = [house, wall]
    if between:
        n, e = np.meshgrid(np.arange(13.0, 15.0, 0.1), np.arange(5.3, 7.0, 0.1), indexing='ij')
        pts.append(np.column_stack([n.ravel(), e.ravel(), np.full(n.size, 9.0)]))
    t = _task(p)
    t.depth = _Scans(np.vstack(pts))
    t.placement, t._placed_for = placed, 1
    t.gimbal, t.classifier = True, said
    if least is not None:
        t.survey = dataclasses.replace(t.survey, look_least=least)
    return t


def test_what_the_prior_would_take_for_a_building_is_photographed_and_the_model_asked():
    """
    The wall is photographed from where the drone is, and the answer kept.

    Said a building, it is one where the prior lies (2 m margin, not a crown's); it is
    not looked at again either way.
    """
    said = _Says()
    t = _surveying(said)
    eye = (14.0, 3.0, 10.0, 0.0)
    hm = t._heightmap()
    wall = t._look_candidates(hm)
    assert len(wall) == 1 and wall[0][:, 1].min() > 7.3
    skills, limits, note = t._look(SURVEY_STEP, eye)
    turn, photo, decide = skills
    assert isinstance(turn, GoTo) and (turn.north, turn.east, turn.altitude) == eye[:3]
    assert turn.look_at[1] == pytest.approx(7.7, abs=0.2)
    assert isinstance(photo, TakePhoto) and photo.label == f'{LOOK_AT} 1'
    assert -60.0 < photo.gimbal_pitch < -45.0                  # 6 m down, 4.7 m across
    assert isinstance(decide, Decide) and decide.label == WHAT_IT_IS
    assert limits is None                       # the plan's rest is kept meanwhile
    t.on_photo(photo.label, 'look.jpg', (*eye[:3], _facing(turn, eye), 0.0, 0.0,
                                         math.radians(photo.gimbal_pitch), 0.0))
    t._what_it_is()
    assert len(said.shown) == 1 and t.looks[0]['building']
    seen, built, _ = t._roofs_seen(hm)
    agreed = t._agreed_buildings(hm, seen & ~built)
    assert agreed[hm.cell(14.0, 7.7)]
    assert t._look_candidates(hm) == [] and t._look(SURVEY_STEP, eye) is None


def test_a_wall_seen_in_pieces_is_one_look():
    """
    Pieces of the wall 1.4 m apart, each too small to look at, are one photo and one answer.

    Said a building, every piece is the prior's building (20261213-100843).
    """
    said = _Says()
    t = _surveying(said, wall=np.vstack([_wall(n, n + 0.6, 7.5, 7.9, 4.0)
                                         for n in (10.0, 12.0, 14.0, 16.0)]))
    eye = (14.0, 3.0, 10.0, 0.0)
    hm = t._heightmap()
    found = t._look_candidates(hm)
    assert len(found) == 1 and len(found[0]) * 0.04 >= t.survey.look_area
    assert found[0][:, 0].min() < 10.6 and found[0][:, 0].max() > 16.0
    skills, _, _ = t._look(SURVEY_STEP, eye)
    t.on_photo(skills[1].label, 'look.jpg', (*eye[:3], _facing(skills[0], eye), 0.0, 0.0,
                                             -0.9, 0.0))
    t._what_it_is()
    assert len(said.shown) == 1 and len(said.shown[0]) == len(found[0])
    seen, built, _ = t._roofs_seen(hm)
    agreed = t._agreed_buildings(hm, seen & ~built)
    assert all(agreed[hm.cell(n + 0.3, 7.7)] for n in (10.0, 12.0, 14.0, 16.0))
    # Apart, each is less than a look needs, near or far (look_least as look_area).
    t = _surveying(_Says(), wall=np.vstack([_wall(n, n + 0.6, 7.5, 7.9, 4.0)
                                            for n in (10.0, 14.0)]), least=0.5)
    t.survey = dataclasses.replace(t.survey, look_join=1.0)
    assert t._look_candidates(t._heightmap()) == []           # apart: each too small


def test_the_answer_holds_only_for_what_the_photo_shows():
    """
    Pieces joined into one look but outside the picture are not confirmed by the answer.

    The photo turned away from the two southern pieces of the wall: the model is shown,
    and answers for, the two northern ones; the others are looked at, not confirmed,
    and need support of their own (here, a wall's, they have none).
    """
    said = _Says()
    t = _surveying(said, wall=np.vstack([_wall(n, n + 0.6, 7.5, 7.9, 4.0)
                                         for n in (10.0, 12.0, 14.0, 16.0)]))
    eye = (14.0, 3.0, 10.0, 0.0)
    hm = t._heightmap()
    skills, _, _ = t._look(SURVEY_STEP, eye)
    t.on_photo(skills[1].label, 'look.jpg', (*eye[:3], math.radians(40.0), 0.0, 0.0,
                                             -0.9, 0.0))
    t._what_it_is()
    assert len(said.shown) == 1 and said.shown[0][:, 0].min() > 13.9
    assert t.looks[0]['building'] and t.looks[0]['shown'] == pytest.approx(0.5, abs=0.05)
    seen, built, _ = t._roofs_seen(hm)
    agreed = t._agreed_buildings(hm, seen & ~built)
    assert agreed[hm.cell(14.3, 7.7)] and agreed[hm.cell(16.3, 7.7)]
    assert not agreed[hm.cell(10.3, 7.7)] and not agreed[hm.cell(12.3, 7.7)]
    assert t._look_candidates(hm) == []                       # not looked at again
    # Turned further, less than a look needs is in the picture (look_least as look_area
    # here): nothing asked or confirmed.
    said = _Says()
    t = _surveying(said, wall=np.vstack([_wall(n, n + 0.6, 7.5, 7.9, 4.0)
                                         for n in (10.0, 12.0, 14.0, 16.0)]), least=0.5)
    skills, _, _ = t._look(SURVEY_STEP, eye)
    t.on_photo(skills[1].label, 'look.jpg', (*eye[:3], math.radians(15.0), 0.0, 0.0,
                                             -0.9, 0.0))
    t._what_it_is()
    assert said.shown == [] and t.looks[0]['kind'] == 'not asked'
    assert not t._agreed_buildings(hm, seen & ~built)[hm.cell(16.3, 7.7)]


def test_no_look_at_what_the_photo_would_show_too_little_of(monkeypatch):
    """
    Half of a small piece hidden: what the photo would show is under what a look needs.

    In sight whole, the same piece is photographed (20261213-225523 photographed 0.56 m^2
    half hidden, and could not ask). Here a look needs look_area, near or far.
    """
    eye = (14.0, 3.0, 10.0, 0.0)
    t = _surveying(_Says(), wall=_wall(13.0, 14.0, 7.5, 7.9, 4.0), least=0.5)
    found = t._look_candidates(t._heightmap())
    assert len(found) == 1 and 0.5 <= len(found[0]) * 0.04 < 1.0
    assert t._look(SURVEY_STEP, eye) is not None
    t = _surveying(_Says(), wall=_wall(13.0, 14.0, 7.5, 7.9, 4.0), least=0.5)

    def half(hm, eye, piece, **kw):
        return np.arange(len(piece)) < (len(piece) + 1) // 2
    monkeypatch.setattr(HouseTask, '_sight', staticmethod(half))
    assert t._look(SURVEY_STEP, eye) is None


def test_what_is_measured_over_a_cell_since_its_look_was_not_shown():
    """
    Branches over two pieces of the wall, measured after the look: not what the model saw.

    Those pieces lose the answer and are looked at again; the rest keeps it.
    """
    said = _Says()
    pieces = [_wall(n, n + 0.6, 7.5, 7.9, 4.0) for n in (10.0, 12.0, 14.0, 16.0)]
    t = _surveying(said, wall=np.vstack(pieces))
    eye = (14.0, 3.0, 10.0, 0.0)
    skills, _, _ = t._look(SURVEY_STEP, eye)
    t.on_photo(skills[1].label, 'look.jpg', (*eye[:3], _facing(skills[0], eye), 0.0, 0.0,
                                             -0.9, 0.0))
    t._what_it_is()
    hm = t._heightmap()
    seen, built, _ = t._roofs_seen(hm)
    assert t._agreed_buildings(hm, seen & ~built)[hm.cell(10.3, 7.7)]
    base = t.depth.clouds[0]
    over = [_wall(n, n + 0.6, 7.5, 7.9, 5.0) for n in (10.0, 12.0)]
    t.depth = _Scans(np.vstack([base] + over))
    hm = t._heightmap()
    seen, built, _ = t._roofs_seen(hm)
    agreed = t._agreed_buildings(hm, seen & ~built)
    assert [bool(agreed[hm.cell(n + 0.3, 7.7)]) for n in (10.0, 12.0, 14.0, 16.0)] == \
        [False, False, True, True]
    again = t._look_candidates(hm)
    assert len(again) == 1 and again[0][:, 0].max() < 13.0 and again[0][:, 2].min() == 5.0
    # Within look_same of the top photographed, it is the same.
    t.depth = _Scans(np.vstack([base, _wall(10.0, 10.6, 7.5, 7.9, 4.2)]))
    hm = t._heightmap()
    seen, built, _ = t._roofs_seen(hm)
    assert t._agreed_buildings(hm, seen & ~built)[hm.cell(10.3, 7.7)]


@pytest.mark.parametrize('kind, confidence', [('tree', 'high'), ('building', 'low')])
def test_what_the_model_does_not_call_a_building_stays_as_it_was(kind, confidence):
    t = _surveying(_Says(kind, confidence))
    eye = (14.0, 3.0, 10.0, 0.0)
    skills, _, _ = t._look(SURVEY_STEP, eye)
    t.on_photo(skills[1].label, 'look.jpg', (*eye[:3], _facing(skills[0], eye), 0.0, 0.0,
                                             -0.9, 0.0))
    t._what_it_is()
    hm = t._heightmap()
    seen, built, _ = t._roofs_seen(hm)
    assert not t.looks[0]['building']
    assert not t._agreed_buildings(hm, seen & ~built)[hm.cell(14.0, 7.7)]
    assert t._look(SURVEY_STEP, eye) is None                    # looked at once


def test_no_look_at_what_is_far_hidden_or_without_a_gimbal_camera():
    eye = (14.0, 3.0, 10.0, 0.0)
    assert _surveying(_Says(), between=True)._look(SURVEY_STEP, eye) is None
    assert _surveying(_Says())._look(SURVEY_STEP, (14.0, -9.0, 10.0, 0.0)) is None   # 16 m
    t = _surveying(_Says())
    t.gimbal = False
    assert t._look(SURVEY_STEP, eye) is None


def test_a_small_piece_is_looked_at_from_near_and_not_from_far():
    """
    A piece under look_area is looked at from where it is as large in the picture.

    As large as look_area at look_range (_look_need), and no less than look_least. On
    tree_corner (20261214-201128) a strip of a neighbour's eave, 0.36 m^2 1.6 m from
    the drone, was taken for a crown, and later closed the way home.
    """
    piece = _wall(14.0, 14.4, 7.5, 7.9, 4.0)
    t = _surveying(_Says(), wall=piece)
    found = t._look_candidates(t._heightmap())
    assert len(found) == 1
    assert t.survey.look_least <= len(found[0]) * 0.04 < t.survey.look_area
    assert t._look(SURVEY_STEP, (14.2, 5.5, 7.0, 0.0)) is not None          # 3.7 m off
    t = _surveying(_Says(), wall=piece)
    assert t._look(SURVEY_STEP, (14.2, 1.0, 12.0, 0.0)) is None             # 10.4 m off
    assert t._look_need((14.2, 1.0, 12.0), found[0]) == pytest.approx(t.survey.look_area)


def test_with_no_prior_a_piece_lies_on_a_neighbour_measured_only_as_a_whole():
    """
    measured_pieces: what the model confirmed, on a neighbour's outline, no higher than it.

    A neighbour's roof 6 m high, seen but for a strip by its west edge; a strip there,
    as tall as its eave, a piece 2 m off it, and one standing over its edge 3 m higher.
    """
    top = np.full((60, 60), np.nan)
    neighbour = np.zeros(top.shape, dtype=bool)
    neighbour[10:51, 30:51] = True
    neighbour[20:41, 30:32] = False                   # its west edge, not seen as roof
    top[neighbour] = 6.0
    hm = HeightMap((0.0, 0.0), 0.2, top, 0.0)
    strip = [(i, j) for i in range(20, 41) for j in (30, 31)]
    off = [(i, j) for i in range(20, 31) for j in range(15, 20)]
    over = [(i, j) for i in range(45, 48) for j in range(27, 30)]
    ij = np.array(strip + off + over)
    h = np.array([5.2] * len(strip) + [4.0] * len(off) + [9.6] * len(over))
    every = np.ones(len(ij), dtype=bool)
    ok = measured_pieces(hm, [neighbour], ij, h, every)
    assert ok[:len(strip)].all() and not ok[len(strip):].any()
    assert not measured_pieces(hm, [neighbour], ij, h, None).any()
    assert not measured_pieces(hm, [], ij, h, every).any()
    few = np.zeros(len(ij), dtype=bool)
    few[:len(strip) // 3] = True                      # a third of the strip said a building
    # Those cells are, as a piece of their own; the rest of the strip stays as it was.
    # In Gazebo (tree_corner, 20261217-095813) the foot of the neighbour's wall, 17
    # cells in a line the model had called a building, touched the spruce's low
    # branches: one piece with them, mostly crown, it stayed a crown, filled out to
    # the spruce's top 4 m along the gap, and its margin closed 3 m of the west
    # gutter to photos from above.
    assert (measured_pieces(hm, [neighbour], ij, h, few) == few).all()
    # Not where they do not lie on the neighbour as a whole.
    away = np.zeros(len(ij), dtype=bool)
    away[len(strip):len(strip) + 10] = True            # part of the piece 2 m off it
    assert not measured_pieces(hm, [neighbour], ij, h, away).any()


def _neighbour_seen_in_part(said, house=Rectangle((15.0, 0.0), 14.0, 9.0, 0.0)):
    """
    Set up a scene with no site prior: the house, and a neighbour 3 m east.

    The neighbour's roof is seen but for a strip by its west edge, and its wall under
    that edge, from the side. The frozen rules take that wall for a crown, as they took
    a strip of tree_corner's neighbour's eave (20261214-201128): here it is taken out of
    the buildings found, as they did there. house: the house's outline as measured.
    """
    t = _task(None)
    near = _points(lambda n, e: (n < 22.0) & ((e < 5.0) | (e > 9.0) | (n < 10.0) | (n > 18.0)),
                   step=0.1)
    t.depth = _Scans(np.vstack([near, _wall(10.6, 17.4, 7.5, 7.9, 4.0)]))
    t.gimbal, t.classifier = True, said
    t.full_rect = house
    found = HouseTask._buildings_seen

    def seen_as_in_flight(self, hm):
        seen, pieces, _ = found(self, hm)
        wall = np.zeros(hm.top.shape, dtype=bool)
        (i0, j0), (i1, j1) = hm.cell(10.6, 7.5), hm.cell(17.35, 7.85)
        wall[i0:i1 + 1, j0:j1 + 1] = True
        pieces = [c & ~wall for c in pieces]
        built = np.any(pieces, axis=0)
        return seen, pieces, crowns(hm, seen & ~built, min_top=self.survey.min_building_height)
    t._buildings_seen = types.MethodType(seen_as_in_flight, t)
    return t


def test_with_no_prior_what_a_model_says_is_a_neighbour_s_and_lies_on_it_is_a_building():
    """
    The neighbour's wall taken for a crown is photographed and the model asked.

    Said a building, it is the neighbour's (2 m, not a crown's 3 m): it lies on the
    neighbour as measured, as a whole (measured_pieces). Said a tree, it stays a crown.
    """
    said = _Says()
    t = _neighbour_seen_in_part(said)
    hm = t._heightmap()
    zones = t._seen_zones(hm)
    assert zones[1].name == SEEN_OTHER and zones[1].height_at(14.0, 7.7) is not None
    found = t._look_candidates(hm)
    assert len(found) == 1
    assert found[0][:, 1].min() > 7.3 and found[0][:, 1].max() < 8.1
    eye = (14.0, 3.0, 10.0, 0.0)
    skills, _, _ = t._look(SURVEY_STEP, eye)
    t.on_photo(skills[1].label, 'look.jpg', (*eye[:3], _facing(skills[0], eye), 0.0, 0.0,
                                             -0.9, 0.0))
    t._what_it_is()
    assert len(said.shown) == 1 and t.looks[0]['building']
    zones = t._seen_zones(hm)
    assert zones[0].name == SEEN_BUILDINGS and zones[0].height_at(14.0, 7.7) is not None
    assert zones[1].height_at(14.0, 7.7) is None
    assert t._look_candidates(hm) == [] and t._look(SURVEY_STEP, eye) is None
    t = _neighbour_seen_in_part(_Says('tree'))
    skills, _, _ = t._look(SURVEY_STEP, eye)
    t.on_photo(skills[1].label, 'look.jpg', (*eye[:3], _facing(skills[0], eye), 0.0, 0.0,
                                             -0.9, 0.0))
    t._what_it_is()
    assert t._seen_zones(hm)[1].height_at(14.0, 7.7) is not None


def test_with_no_prior_nothing_of_the_house_to_inspect_is_shown_to_the_model():
    """
    The house's own crowns are told by the frozen rules alone (HouseTask._neighbours).

    Before the house is found nothing is a neighbour; a building within a metre of the
    house's outline as measured is the house's.
    """
    assert _neighbour_seen_in_part(_Says(), house=None)._look_candidates(
        _neighbour_seen_in_part(_Says())._heightmap()) == []
    t = _neighbour_seen_in_part(_Says(), house=Rectangle((15.0, 3.0), 14.0, 14.0, 0.0))
    assert t._look_candidates(t._heightmap()) == []

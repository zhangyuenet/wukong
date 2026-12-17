# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""Height-map perception: nearest building, eaves on several levels, any heading."""

import dataclasses
import math

import numpy as np
import pytest

from test_geometry import synthetic_house  # noqa: I100 - sibling test module
from wukong_perception.geometry import _best_angle, Eave
from wukong_perception.heightmap import (_drop_side, _extend, _join_hidden, _merge_collinear,
                                         _square_up, Building, building_rectangle, buildings,
                                         eave_lines, eave_pieces, edge_cells, EdgeCell,
                                         EdgePiece, ground_height, HeightMap, roof_cells,
                                         runs_on, short_eaves, unseen_edges, unseen_stretches)


def _eaves(points, takeoff=(0.0, 0.0)):
    hm = HeightMap.from_points(points, res=0.2)
    blds = buildings(hm, takeoff)
    return blds, eave_lines(hm, edge_cells(hm, blds[0].cells))


def _drop_ground(p):
    return p[p[:, 2] > 0.05]


def test_single_gable_house_two_eaves():
    blds, eaves = _eaves(synthetic_house(step=0.1))
    assert len(blds) == 1
    names = sorted(e.name for e in eaves)
    assert names == ['north gutter', 'south gutter']
    south = next(e for e in eaves if e.name == 'south gutter')
    assert south.length == pytest.approx(11.0, abs=0.8)   # ends at the rakes
    assert south.height == pytest.approx(2.7, abs=0.25)


def test_altitude_drift_is_measured_from_the_ground():
    """The altitude estimate is 0.3 m high: everything appears 0.3 m up, eaves too."""
    pts = synthetic_house(step=0.1) + np.array([0.0, 0.0, 0.3])
    hm = HeightMap.from_points(pts, res=0.2)
    assert hm.ground_level == pytest.approx(0.3, abs=0.05)
    eaves = eave_lines(hm, edge_cells(hm, buildings(hm, (0.0, 0.0))[0].cells))
    south = next(e for e in eaves if e.name == 'south gutter')
    assert south.height - hm.ground_level == pytest.approx(2.71, abs=0.25)


def test_an_eave_walks_out_to_its_corner_past_a_step_from_scans_not_lining_up():
    """
    Gazebo (clean): a gable end's last 0.9 m was 0.2 m further in; the eave stopped 1 m short.

    The west edge of a roof sloping up eastwards from 2.6 m: at east -8.0
    north of 8.8, one cell further in (-7.8) from 7.8 to 8.8, the corner.
    """
    res = 0.2
    north, east = np.arange(5.0, 22.0, res) + res / 2, np.arange(-10.0, -5.0, res) + res / 2
    nn, ee = np.meshgrid(north, east, indexing='ij')
    edge = np.where(nn >= 8.8, -8.1, -7.9)
    top = np.where((ee > edge) & (nn >= 7.8), 2.6 + 0.3 * (ee - edge), 0.0)
    hm = HeightMap((5.0, -10.0), res, top)
    eave = Eave('west gutter', (9.5, -8.05), (20.0, -8.05), 2.65, 270.0)
    out = _extend(hm, eave)
    assert min(out.start[0], out.end[0]) == pytest.approx(7.9, abs=0.25)
    assert max(out.start[0], out.end[0]) == pytest.approx(21.9, abs=0.25)   # the map's end


@pytest.mark.parametrize('bearing', [30.0, 125.0])
def test_rotated_house(bearing):
    pts = synthetic_house(center=(16, 6), bearing=bearing, length=13, depth=7, step=0.1)
    _, eaves = _eaves(pts)
    assert len(eaves) == 2
    for e in eaves:
        d = (e.side_bearing_deg - bearing) % 180
        assert min(d, 180 - d) == pytest.approx(90, abs=3)
        assert e.length == pytest.approx(14.0, abs=0.8)


def test_two_levels_and_the_nearest_building():
    main = synthetic_house(center=(15, 0), wall=5.8, step=0.1, seed=1)
    # A lower annex on the east side (its own gable roof, 3 m lower).
    annex = _drop_ground(synthetic_house(center=(15, 8.5), length=6, depth=6, wall=2.8,
                                         step=0.1, seed=2))
    far = _drop_ground(synthetic_house(center=(40, 30), step=0.2, seed=3))
    blds, eaves = _eaves(np.vstack([main, annex, far]))
    assert len(blds) == 2 and blds[0].distance < blds[1].distance
    upper = [e for e in eaves if e.name.startswith('upper')]
    lower = [e for e in eaves if e.name.startswith('lower')]
    assert len(upper) == 2 and len(lower) == 2
    assert all(e.height > 5 for e in upper) and all(e.height < 3 for e in lower)
    # Nothing from the far house. 不包括远处的房屋。
    assert all(math.dist(e.point(0.5), (40, 30)) > 15 for e in eaves)


def test_a_roof_whose_middle_was_never_in_view_is_one_building():
    """A deep row seen from front and back: two pieces with only unseen cells between."""
    row = synthetic_house(center=(15, 0), length=20, depth=10, wall=5.6, step=0.1)
    ridge = (np.abs(row[:, 0] - 15) < 1.5) & (np.abs(row[:, 1]) < 10.6)
    hm = HeightMap.from_points(row[~ridge], res=0.2)
    assert len(buildings(hm, (0, 0), min_height=2.5)) == 2
    merged = buildings(hm, (0, 0), min_height=2.5, unseen_gap=4.0)
    assert len(merged) == 1
    idx = np.argwhere(merged[0].cells)
    assert np.ptp(idx[:, 0]) * hm.res > 10.0             # front eave to back eave
    # Not seen free at the roof's height (rays through windows stay under the
    # roof), or only a little below it: still one. Seen free from there down
    # well below the roof: the roof ends there, two pieces. 屋面高度处没有确认为空
    # （透过窗户的射线在屋顶下方），或者只往下一点：仍是一栋。从那里往下一直到比屋面低很多
    # 都确认为空：屋面在那里结束，是两块。
    for open_from, pieces in ((lambda n, e, h: math.inf, 1), (lambda n, e, h: h - 0.5, 1),
                              (lambda n, e, h: 3.0, 2)):
        assert len(buildings(hm, (0, 0), min_height=2.5, unseen_gap=4.0,
                             open_from=open_from)) == pieces
    # Too wide a gap stays a gap. 太宽的空隙仍是空隙。
    assert len(buildings(hm, (0, 0), min_height=2.5, unseen_gap=2.0)) == 2


def test_houses_with_ground_seen_between_them_stay_apart():
    a = synthetic_house(center=(15, -6.5), length=10, step=0.1, seed=1)
    b = synthetic_house(center=(15, 6.5), length=10, step=0.1, seed=2)   # 2 m apart
    n, e = np.meshgrid(np.arange(9.0, 21.0, 0.1), np.arange(-1.5, 1.5, 0.1))
    between = np.column_stack([n.ravel(), e.ravel(), np.zeros(n.size)])
    hm = HeightMap.from_points(np.vstack([a, b, between]), res=0.2)
    assert len(buildings(hm, (0, 0), unseen_gap=4.0)) == 2


def test_ground_out_of_view_is_the_takeoff_ground():
    """Walls alone spread evenly over the heights: no spike, so the takeoff ground (0)."""
    walls = _drop_ground(synthetic_house(step=0.1))
    assert ground_height(walls[:, 2]) == 0.0
    assert ground_height(walls[:, 2], default=-0.2) == -0.2
    raised = synthetic_house(step=0.1) + np.array([0.0, 0.0, 0.4])   # ground in view, at 0.4
    assert ground_height(raised[:, 2]) == pytest.approx(0.4, abs=0.06)


def test_a_small_flat_patch_is_not_the_ground():
    """Walls, and a strip of 100 points at 1.45 m: a spike, but far too small for the ground."""
    rng = np.random.default_rng(0)
    walls = rng.uniform(-1.5, 1.5, 1200)                      # 20 points per 5 cm
    strip = rng.uniform(1.45, 1.49, 100)
    assert ground_height(np.concatenate([walls, strip])) == 0.0
    ground = rng.uniform(0.0, 0.04, 400)
    assert ground_height(np.concatenate([walls, strip, ground])) == pytest.approx(0.02, abs=0.03)


def test_rays_below_the_roof_edge_stand_in_for_unseen_ground():
    """With no ground in view, eaves are found only where rays passed well below the roof."""
    # A few points far off: the grid reaches past the roof, as in flight, so the
    # cells outside the eaves are unseen rather than off the map.
    # 远处几个点，让栅格超出屋面（与飞行中一样），屋檐外的格子是“没看到”而不是“出界”。
    corners = [(0.0, -12.0, 0.0), (0.0, 12.0, 0.0), (30.0, -12.0, 0.0), (30.0, 12.0, 0.0)]
    pts = np.vstack([_drop_ground(synthetic_house(step=0.1)), corners])
    hm = HeightMap.from_points(pts, res=0.2)
    target = buildings(hm, (0.0, 0.0))[0]
    assert eave_lines(hm, edge_cells(hm, target.cells)) == []
    low = eave_lines(hm, edge_cells(hm, target.cells, clear_below=lambda n, e, h: 1.0))
    assert sorted(e.name for e in low) == ['north gutter', 'south gutter']
    # Rays only above the roof say nothing about where it ends. 只从屋面上方经过的射线不算。
    high = eave_lines(hm, edge_cells(hm, target.cells, clear_below=lambda n, e, h: 9.0))
    assert high == []


def test_a_ray_through_a_window_under_a_roof_not_seen_is_no_end_of_it():
    """
    Half the roof never seen, a ray through the windows under it: the roof does not end there.

    Seen free from the highest free voxel down, that column looked open below
    the roof, and the seen half got a false eave facing the unseen one.
    只看到半个屋顶，另一半下面只有一条透过窗户的射线：屋面并不在那里结束。从最高的空体素
    往下算时，这一列看起来在屋面以下是空的，看到的一半朝没看到的一半多出一条假屋檐。
    """
    from wukong_perception.voxels import FREE, VoxelMap
    corners = [(0.0, -12.0, 0.0), (0.0, 12.0, 0.0), (30.0, -12.0, 0.0), (30.0, 12.0, 0.0)]
    house = _drop_ground(synthetic_house(step=0.1))
    hm = HeightMap.from_points(np.vstack([house[house[:, 0] < 16.0], corners]), res=0.2)
    target = buildings(hm, (0.0, 0.0))[0]
    m = VoxelMap((0.0, 0.0))
    m.add_rays((16.6, -8.0, 1.0), np.array([[16.6, 8.0, 1.0]]), np.array([False]))
    assert m.states(np.array([[16.6, 0.0, 1.0]]))[0] == FREE   # 1 m up, under the roof
    found = eave_lines(hm, edge_cells(hm, target.cells, clear_below=m.open_down_from))
    assert not [e for e in found if 'north' in e.name]


def _block(n0, n1, e0, e1, z0, z1, step=0.1):
    n, e, z = np.meshgrid(np.arange(n0, n1, step), np.arange(e0, e1, step),
                          np.arange(z0, z1 + 1e-9, step))
    return np.column_stack([n.ravel(), e.ravel(), z.ravel()])


def test_an_eave_seen_with_nothing_behind_it_has_no_back():
    """
    A roof never in view: only the eaves and the walls under them. No eave faces inwards.

    The back of each eave strip drops to the lower wall points behind it, and
    used to come out as a second eave facing into the house, a few tenths of
    a metre behind the real one (two_storey at a 10 m depth range in Gazebo).
    """
    p = np.vstack([_block(10.0, 10.4, -5.0, 5.0, 2.8, 2.8),     # south eave, 0.4 m deep
                   _block(17.6, 18.0, -5.0, 5.0, 2.8, 2.8),     # north eave
                   _block(10.45, 10.6, -5.0, 5.0, 0.0, 1.5),    # the lower part of the walls
                   _block(17.4, 17.55, -5.0, 5.0, 0.0, 1.5),
                   _block(10.4, 17.6, -5.1, -4.9, 0.0, 2.8),    # gable walls
                   _block(10.4, 17.6, 4.9, 5.1, 0.0, 2.8),
                   _block(0.0, 28.0, -12.0, 12.0, 0.0, 0.0, step=0.3)])
    house = (p[:, 0] > 10.0) & (p[:, 0] < 18.0) & (np.abs(p[:, 1]) < 5.0) & (p[:, 2] == 0.0)
    hm = HeightMap.from_points(p[~house], res=0.2)
    eaves = eave_lines(hm, edge_cells(hm, hm.raised(1.5)))
    assert buildings(hm, (0.0, 0.0)) == []       # on its own: no roof seen, no building yet
    south = [e for e in eaves if e.side_bearing_deg == pytest.approx(180.0, abs=20)
             and abs(e.point(0.5)[1]) < 1.0]
    north = [e for e in eaves if e.side_bearing_deg % 360 == pytest.approx(0.0, abs=20)
             and abs(e.point(0.5)[1]) < 1.0]
    assert [round(e.start[0]) for e in south] == [10]
    assert [round(e.start[0]) for e in north] == [18]


def _hip_roof(n0, n1, e0, e1, eave=5.5, pitch=28.0, step=0.1):
    """Return points on a hipped roof over the outline, and on the ground round it."""
    n, e = np.meshgrid(np.arange(n0, n1 + 1e-9, step), np.arange(e0, e1 + 1e-9, step))
    rise = np.minimum(np.minimum(n - n0, n1 - n), np.minimum(e - e0, e1 - e))
    z = eave + rise * math.tan(math.radians(pitch))
    return np.column_stack([n.ravel(), e.ravel(), z.ravel()])


def _conifer(n0, e0, height=16.0, radius=3.5, keep=None, seed=0):
    """Return points on a conifer's drooping whorls of branches: rough, steep, full of gaps."""
    rng = np.random.default_rng(seed)
    out = []
    for z in np.arange(0.5, height - 0.5, 0.45):
        r = radius * (height - z) / height
        for az in np.arange(0.0, 2 * math.pi, 1.1 / max(r, 0.4)) + rng.uniform(0, 1):
            t = np.arange(0.0, r * rng.uniform(0.85, 1.1), 0.1)
            for w in (-0.15, 0.0, 0.15):
                out.append(np.column_stack([n0 + t * math.cos(az) - w * math.sin(az),
                                            e0 + t * math.sin(az) + w * math.cos(az),
                                            z - 0.27 * t]))
    p = np.vstack(out)
    return p if keep is None else p[keep(p)]


def _gutter(n0, n1, e0, e1, eave=5.5):
    """Return points on the lip of a gutter round a roof: 0.16 m out, 0.09 m over the eave."""
    a0, a1, b0, b1 = n0 - 0.16, n1 + 0.16, e0 - 0.16, e1 + 0.16
    n, e = np.arange(a0, a1 + 1e-9, 0.05), np.arange(b0, b1 + 1e-9, 0.05)
    lip = np.vstack([np.column_stack([n, np.full(len(n), b0)]),
                     np.column_stack([n, np.full(len(n), b1)]),
                     np.column_stack([np.full(len(e), a0), e]),
                     np.column_stack([np.full(len(e), a1), e])])
    return np.column_stack([lip, np.full(len(lip), eave + 0.09)])


def _ground(n0=0.0, n1=30.0, e0=-28.0, e1=14.0, away_from=()):
    p = _block(n0, n1, e0, e1, 0.0, 0.0, step=0.2)
    for a, b, c, d in away_from:
        p = p[~((p[:, 0] > a) & (p[:, 0] < b) & (p[:, 1] > c) & (p[:, 1] < d))]
    return p


# The house of tree_corner, its neighbour 2.5 m away between the overhangs, the gap
# between them hidden, and a spruce in front of it touching the corners of both.
# tree_corner 的房子，和屋檐相隔 2.5 米的邻居，缝隙没看到，缝前的云杉碰到两栋的檐角。
HOUSE, NEIGHBOUR = (12.0, 22.0, -6.5, 6.5), (12.0, 22.0, -20.0, -9.0)


def _outside(p):
    """Trim to what is outside both houses' outlines (a spruce pruned back to them)."""
    keep = np.ones(len(p), bool)
    for a, b, c, d in (HOUSE, NEIGHBOUR):
        keep &= ~((p[:, 0] > a) & (p[:, 0] < b) & (p[:, 1] > c) & (p[:, 1] < d))
    return keep


def _corner_scene(tree=True):
    parts = [_hip_roof(*HOUSE), _hip_roof(*NEIGHBOUR),
             _ground(away_from=[HOUSE, NEIGHBOUR, (6.0, 22.0, -11.0, -4.5)])]
    if tree:
        parts.append(_conifer(10.0, -7.75, keep=_outside))
    return HeightMap.from_points(np.vstack(parts), res=0.2)


def test_a_conifer_against_the_wall_is_not_the_house_nor_a_bridge_to_the_neighbour():
    # Gazebo, tree_corner: house, spruce and neighbour were one building, 29 m by
    # 15 m and 16 m high; rings, stations and eaves went by it.
    # Gazebo 的 tree_corner：房子、云杉、邻居曾被当成一栋 29×15 米、16 米高的建筑。
    hm = _corner_scene()
    for unseen_gap in (0.0, 4.0):
        found = buildings(hm, (0.0, 0.0), min_height=2.5, min_area=20.0, unseen_gap=unseen_gap)
        assert len(found) == 2                               # no spruce among them either
        house = found[0]
        assert house.top == pytest.approx(5.5 + 5.0 * math.tan(math.radians(28)), abs=0.3)
        r = building_rectangle(hm, house)
        assert sorted((r.length, r.width)) == pytest.approx([10.0, 13.0], abs=0.6)
        eaves = eave_lines(hm, edge_cells(hm, house.cells))
        assert all(e.height == pytest.approx(5.5, abs=0.4) for e in eaves)   # none in the crown


def test_a_roof_is_flat_and_a_crown_is_not():
    hm = _corner_scene()
    roof, rough, _ = roof_cells(hm)
    for cells, outline in ((roof, HOUSE), (roof, NEIGHBOUR)):
        a, b = hm.cell(outline[0] + 0.1, outline[2] + 0.1)
        c, d = hm.cell(outline[1] - 0.1, outline[3] - 0.1)
        assert cells[a:c, b:d].mean() > 0.97
    i, j = np.meshgrid(*[np.arange(k) for k in hm.top.shape], indexing='ij')
    n, e = hm.center((i, j))
    crown = (np.hypot(n - 10.0, e + 7.75) < 2.0) & hm.raised(2.5)
    assert crown.sum() > 150
    assert roof[crown].mean() < 0.03 and rough[crown].mean() > 0.8


def test_bare_branches_near_a_house_are_no_part_of_it():
    # Gazebo, tree_front: a bare tree 3.4 m from the garage joined it through cells
    # never seen, and the outline went from 19 x 13 m to 21 x 25 m.
    # Gazebo 的 tree_front：离车库 3.4 米的光枝落叶树隔着没看到的格子连上了房子。
    rng = np.random.default_rng(1)
    twigs = []
    for _ in range(45):
        a, r0, z0 = rng.uniform(0, 2 * math.pi), rng.uniform(0.3, 3.0), rng.uniform(3.0, 10.0)
        t = np.arange(0.0, rng.uniform(1.0, 2.0), 0.05)
        twigs.append(np.column_stack([5.5 + (r0 + 0.6 * t) * math.cos(a),
                                      (r0 + 0.6 * t) * math.sin(a), z0 + 0.8 * t]))
    p = np.vstack([_hip_roof(*HOUSE), *twigs,
                   _ground(away_from=[(1.0, 23.0, -6.0, 6.0), HOUSE])])
    hm = HeightMap.from_points(p, res=0.2)
    found = buildings(hm, (0.0, 0.0), min_height=2.5, min_area=8.0, unseen_gap=4.0)
    assert len(found) == 1
    r = building_rectangle(hm, found[0])
    assert sorted((r.length, r.width)) == pytest.approx([10.0, 13.0], abs=0.5)
    assert found[0].top < 8.6


def _seen_round_a_corner(cut: float):
    """
    Return a house's roof seen round its corner only, and the house.

    Its walls run north and east from (6, 6), the ground is seen south and west of
    them, and nothing past the view's edge 10 m on.
    """
    res, n = 0.2, 120
    i, j = np.meshgrid(np.arange(n), np.arange(n), indexing='ij')
    x, y = (i + 0.5) * res - 6.0, (j + 0.5) * res - 6.0
    roof = (x >= 0) & (y >= 0) & (x + y <= 10.0) & (x + y >= cut)
    top = np.where((x < 0) | (y < 0), 0.0, np.nan)
    top[roof] = 6.0
    return HeightMap((0.0, 0.0), res, top), Building(roof, 6.0 * math.sqrt(2), 6.0)


def test_a_house_seen_round_one_corner_lies_along_its_walls():
    # Gazebo, the owner's scene from the driveway (2026-12-10): seen round its nearest
    # corner, the house was fitted 40 deg off its walls, along the view's edge, at
    # nearly the same area; the takeoff point fell inside it and the overview photo
    # faced away from the house. Here the corner cut 0.2 m, as noise would, makes the
    # view's edge the smaller by 2 per cent.
    hm, house = _seen_round_a_corner(cut=0.2)
    idx = np.argwhere(house.cells)
    xy = (idx + 0.5) * hm.res
    assert abs(math.degrees(_best_angle(xy - xy.mean(0))) - 45.0) < 2.0   # the trap
    r = building_rectangle(hm, house)
    assert min(r.bearing_deg % 90.0, 90.0 - r.bearing_deg % 90.0) < 2.0
    assert sorted((r.length, r.width)) == pytest.approx([10.0, 10.0], abs=0.5)


def test_walls_do_not_turn_a_rectangle_the_area_tells():
    # Cut 2 m, the view's edge is plainly the smaller (by 18 per cent): the area
    # decides, whatever the walls say.
    hm, house = _seen_round_a_corner(cut=2.0)
    r = building_rectangle(hm, house)
    assert abs(r.bearing_deg % 90.0 - 45.0) < 2.0


def test_two_houses_with_the_gap_between_them_hidden_stay_apart():
    # Down from each roof towards the gap is its eave: only up a roof is there more
    # of it out of view. 屋面朝缝隙是下坡，尽头是屋檐；只有上坡方向才可能还有没看到的屋面。
    hm = _corner_scene(tree=False)
    assert len(buildings(hm, (0.0, 0.0), min_height=2.5, min_area=20.0, unseen_gap=4.0)) == 2


def test_a_roof_with_a_gutter_slopes_up_from_its_eave():
    # Gazebo, tree_corner: seen from a window mostly off the roof, the gutter and
    # the last of the roof looked level, so the way up from the eave was any way,
    # and the neighbour's roof grew across the hidden gap to the house.
    # Gazebo 的 tree_corner：从大半在屋面外的窗口看，檐槽和屋面最后一排是平的，从屋檐
    # 往哪边都算上坡，邻居的屋面穿过没看到的缝隙长到了房子上。
    hm = HeightMap.from_points(np.vstack([_hip_roof(*HOUSE), _hip_roof(*NEIGHBOUR),
                                          _gutter(*HOUSE), _gutter(*NEIGHBOUR),
                                          _ground(away_from=[HOUSE, NEIGHBOUR,
                                                             (6.0, 22.0, -11.0, -4.5)])]),
                               res=0.2)
    roof, _, (up_n, up_e) = roof_cells(hm)
    for n in np.arange(13.0, 21.0, 0.4):
        house, neighbour = hm.cell(n, HOUSE[2] - 0.1), hm.cell(n, NEIGHBOUR[3] + 0.1)
        assert roof[house] and roof[neighbour]
        assert up_e[house] > 0.3 and up_e[neighbour] < -0.3      # up is away from the gap
    assert len(buildings(hm, (0.0, 0.0), min_height=2.5, min_area=20.0, unseen_gap=4.0)) == 2


def test_branch_tops_by_an_eave_are_not_its_roof():
    # Gazebo, tree_corner: the spruce in front of the gap was trimmed back to both
    # houses; the flat tops of its branches by the gutters fitted a plane with the
    # gutter as well as a roof does, joined each roof, and bridged the gap.
    # Gazebo 的 tree_corner：缝前修剪过的云杉，檐槽旁平整的枝顶和檐槽一起拟合出与屋面一样
    # 好的平面，并进了两边的屋面，把缝隙连上了。The heights are those seen there.
    tops = [_block(12.0, 12.6, -8.84, -8.24, 4.7, 4.7, step=0.05),     # under one eave
            _block(12.0, 12.6, -7.26, -6.66, 6.0, 6.0, step=0.05)]     # over the other
    hm = HeightMap.from_points(np.vstack([_hip_roof(*HOUSE), _hip_roof(*NEIGHBOUR),
                                          _gutter(*HOUSE), _gutter(*NEIGHBOUR), *tops,
                                          _conifer(9.5, -7.75, keep=_outside),
                                          _ground(away_from=[HOUSE, NEIGHBOUR,
                                                             (6.0, 22.0, -11.0, -4.5)])]),
                               res=0.2)
    roof, _, _ = roof_cells(hm)
    assert not any(roof[hm.cell(12.3, e)] for e in (-8.7, -8.5, -7.1, -6.9))
    for unseen_gap in (0.0, 4.0):
        assert len(buildings(hm, (0.0, 0.0), min_height=2.5, min_area=20.0,
                             unseen_gap=unseen_gap)) == 2


def test_a_crowns_flat_top_is_no_bridge_across_a_hidden_gap():
    # Offline, tree_corner: a flat whorl top of the spruce, at the house's corner
    # and the gap between the houses never seen, grew any way through the gap
    # to the neighbour's eave, and both houses were inspected as one.
    hm = HeightMap.from_points(np.vstack([_hip_roof(*HOUSE), _hip_roof(*NEIGHBOUR),
                                          _gutter(*HOUSE), _gutter(*NEIGHBOUR),
                                          _ground(away_from=[HOUSE, NEIGHBOUR,
                                                             (6.0, 22.0, -11.0, -4.5)])]),
                               res=0.2)
    rows, cols = np.indices(hm.top.shape)
    n, e = hm.origin[0] + (rows + 0.5) * hm.res, hm.origin[1] + (cols + 0.5) * hm.res

    def inside(n0, n1, e0, e1):
        return (n > n0) & (n < n1) & (e > e0) & (e < e1)

    rough = inside(8.0, 12.0, -11.0, -4.5) | inside(8.0, 12.4, -11.0, -7.2)
    hm.top[rough] = np.random.default_rng(0).uniform(6.0, 10.0, rough.sum())
    whorl = inside(10.8, 12.4, -7.2, -5.8)
    hm.top[whorl] = 5.6
    roof, _, _ = roof_cells(hm)
    assert roof[hm.cell(12.3, -6.9)]                         # flat: a roof, in a crown
    assert len(buildings(hm, (0.0, 0.0), min_height=2.5, min_area=20.0, unseen_gap=4.0)) == 2


def test_rough_cells_a_line_wide_at_a_houses_edge_stay_with_it():
    # Scans that do not line up leave a step a cell or two wide where blocks meet.
    # 扫描没对齐时，高低屋面交界处会留下一两格宽的台阶，它们仍属于房子。
    p = np.vstack([_hip_roof(*HOUSE), _block(13.0, 21.0, 6.5, 6.9, 3.0, 5.0, step=0.1),
                   _ground(away_from=[HOUSE, (13.0, 21.0, 6.4, 7.0)])])
    hm = HeightMap.from_points(p, res=0.2)
    house = buildings(hm, (0.0, 0.0), min_height=2.5, min_area=20.0)[0]
    assert all(house.cells[hm.cell(n, 6.7)] for n in np.arange(13.5, 20.5, 0.4))


def test_a_crown_is_filled_out_but_a_fence_round_a_garden_is_not():
    """A bare crown seen on two sides is crown in between; a low fence encloses nothing."""
    from wukong_perception.heightmap import crowns, HeightMap
    top = np.full((120, 120), np.nan)
    hm = HeightMap((0.0, 0.0), 0.2, top)
    # Branch tips 5 m round a trunk at (12, 12), 8 to 11 m up, seen only on two
    # sides 120 degrees apart, and the trunk.
    for deg in list(range(0, 40, 2)) + list(range(120, 160, 2)):
        for r in np.arange(0.4, 5.0, 0.2):
            a = math.radians(deg)
            top[hm.cell(12.0 + r * math.cos(a), 12.0 + r * math.sin(a))] = 11.0 - 0.6 * r
    # A 1.8 m fence round a 6 m square garden.
    for k in np.arange(0.0, 6.0, 0.2):
        for p in ((1.0 + k, 1.0), (1.0 + k, 7.0), (1.0, 1.0 + k), (7.0, 1.0 + k)):
            top[hm.cell(*p)] = 1.8
    seen = top.copy()
    out = crowns(hm, np.isfinite(top))
    assert np.isnan(seen[hm.cell(14.0, 15.0)])
    assert out[hm.cell(14.0, 15.0)] == np.nanmax(seen)               # between the sides seen
    assert np.isnan(out[hm.cell(12.0 - 3.0, 12.0 - 3.0)])            # outside its outline
    assert np.isnan(out[hm.cell(4.0, 4.0)])                          # the garden
    assert out[hm.cell(1.0, 4.0)] == pytest.approx(1.8)              # the fence as seen


def test_filling_a_crown_never_lowers_what_was_seen():
    """A 3 m bush under a tall crown, apart from the branches seen: crown up to the top."""
    from wukong_perception.heightmap import crowns, HeightMap
    top = np.full((120, 120), np.nan)
    hm = HeightMap((0.0, 0.0), 0.2, top)
    # Branches 4 to 7 m out from (12, 12), 9 to 10 m up, seen round 220 degrees.
    for deg in range(0, 222, 2):
        for r in np.arange(4.0, 7.0, 0.2):
            a = math.radians(deg)
            top[hm.cell(12.0 + r * math.cos(a), 12.0 + r * math.sin(a))] = 12.0 - 0.4 * r
    crown = np.nanmax(top)
    for dn in (-0.2, 0.0, 0.2):
        for de in (-0.2, 0.0, 0.2):
            top[hm.cell(12.0 + dn, 12.0 + de)] = 3.0       # 4 m from the branches seen
    out = crowns(hm, np.isfinite(top))
    assert out[hm.cell(12.0, 12.0)] == crown


def test_a_crown_seen_as_branches_with_gaps_is_bare_and_a_dense_one_is_not():
    """Eight branches across a crown's outline: bare. A cone of whorls, seen whole: not."""
    from wukong_perception.heightmap import bare_crowns, HeightMap
    top = np.full((150, 150), np.nan)
    hm = HeightMap((0.0, 0.0), 0.2, top)
    for deg in range(0, 360, 45):                       # a bare tree at (8, 8), 5 m round
        for r in np.arange(0.0, 4.2, 0.1):
            a = math.radians(deg)
            top[hm.cell(8.0 + r * math.cos(a), 8.0 + r * math.sin(a))] = 7.0 + 0.8 * r
    for i in range(150):                                # a spruce at (22, 22), 4 m round
        for j in range(150):
            r = math.hypot((i + 0.5) * 0.2 - 22.0, (j + 0.5) * 0.2 - 22.0)
            if r <= 4.0:
                top[i, j] = 16.0 - 3.0 * r
    out = bare_crowns(hm, np.isfinite(top))
    assert out[hm.cell(8.0 + 2.0, 8.0 + 1.0)]           # between two branches
    assert not out[hm.cell(22.0, 22.0)] and not out[hm.cell(22.0 + 3.5, 22.0)]
    assert not out[hm.cell(15.0, 15.0)]                 # between them


def _house_behind_crowns(wing=False, hole=0.0):
    """
    tree_corner's house in a height map, its south eave behind two crowns near the corner.

    A hipped roof (north 12..22, east -6.5..6.5, eave 5.5 m). In front of the
    south eave from east -5.5 to -3.7 a narrow conifer against the wall, 6.6 m
    high; west of it to the corner a spruce's branches, 9 m. Seen as in
    Gazebo: the crowns, not the roof's edge behind them. wing: instead of the
    crowns, a wing of the house standing out there with its roof at the
    eave's height and above. hole: this long a stretch of the roof just east
    of the conifer seen only as ground, 1.2 m in from the eave.
    """
    res = 0.2
    north, east = np.arange(5.0, 25.0, res) + res / 2, np.arange(-10.0, 10.0, res) + res / 2
    nn, ee = np.meshgrid(north, east, indexing='ij')
    inside = (nn > 12.0) & (nn < 22.0) & (ee > -6.5) & (ee < 6.5)
    rise = np.minimum(np.minimum(nn - 12.0, 22.0 - nn), np.minimum(ee + 6.5, 6.5 - ee))
    top = np.where(inside, 5.5 + rise * math.tan(math.radians(28)), 0.0)
    front = (nn > 10.8) & (nn < 12.0)
    top[front & (ee > -5.5) & (ee < -3.7)] = 6.6
    top[(nn > 9.0) & (nn < 12.0) & (ee > -8.0) & (ee <= -5.5)] = 9.0
    top[(nn > 12.0) & (nn < 13.2) & (ee > -3.7) & (ee < -3.7 + hole)] = 0.0
    hm = HeightMap((5.0, -10.0), res, top)
    building = inside.copy()
    if wing:
        building |= (nn > 9.0) & (nn < 12.0) & (ee > -8.0) & (ee < -3.7)
    return hm, building


def test_an_eave_behind_a_crown_against_the_wall_runs_on_to_its_corner():
    # Gazebo, tree_corner: the south eave stopped at the narrow conifer, 1.8 to
    # 3 m short of the corner, and its west end was never photographed.
    hm, house = _house_behind_crowns()
    cells = edge_cells(hm, house)

    def south(eaves):
        return [e for e in eaves if e.side_bearing_deg == pytest.approx(180.0, abs=5)]

    before = south(eave_lines(hm, cells))
    assert len(before) == 1 and min(before[0].start[1], before[0].end[1]) > -4.0
    after = south(eave_lines(hm, cells, building=house))
    assert len(after) == 1
    assert min(after[0].start[1], after[0].end[1]) == pytest.approx(-6.5, abs=0.3)
    assert max(after[0].start[1], after[0].end[1]) == pytest.approx(6.5, abs=0.3)
    # A wing of the house standing out there is no crown: the eave turns there.
    hm, house = _house_behind_crowns(wing=True)
    found = south(eave_lines(hm, edge_cells(hm, house), building=house))
    assert all(min(e.start[1], e.end[1]) > -4.0 for e in found)
    # Roof seen as ground for 0.6 m on the way is a gap in the data (in Gazebo,
    # from scans not quite lined up); for 1.4 m it may be where the roof ends.
    hm, house = _house_behind_crowns(hole=0.6)
    found = south(eave_lines(hm, edge_cells(hm, house), building=house))
    assert len(found) == 1
    assert min(found[0].start[1], found[0].end[1]) == pytest.approx(-6.5, abs=0.3)
    hm, house = _house_behind_crowns(hole=1.4)
    found = south(eave_lines(hm, edge_cells(hm, house), building=house))
    assert len(found) == 1 and min(found[0].start[1], found[0].end[1]) > -2.4


def test_a_piece_of_an_eave_turned_at_its_corner_joins_it_measured_along_the_eave():
    # Offline, tree_front: a 2.2 m piece of the east eave at its corner, turned 12
    # degrees, lay 0.2 m from the eave measured along the eave, 1.0 m along itself, and
    # was kept as a second eave. Either way round, it joins the eave, which keeps its
    # line within 0.1 m: a direction counts by length squared. 无论顺序，都并入屋檐，
    # 屋檐的位置变化不超过 0.1 米：方向按长度平方加权。
    piece = Eave('east gutter', (14.205, 7.088), (12.065, 6.641), 5.57, 101.9)
    eave = Eave('east gutter', (12.652, 6.701), (22.052, 6.701), 5.59, 90.0)
    for lines in ([piece, eave], [eave, piece]):
        (e,) = _merge_collinear(lines)
        assert min(e.start[0], e.end[0]) == pytest.approx(12.065, abs=0.05)
        assert max(e.start[0], e.end[0]) == pytest.approx(22.052, abs=0.05)
        assert e.start[1] == pytest.approx(6.701, abs=0.1)
        assert e.end[1] == pytest.approx(6.701, abs=0.1)
        # It faces square to the way it runs. 朝向与走向垂直。
        run = math.degrees(math.atan2(e.end[1] - e.start[1], e.end[0] - e.start[0]))
        assert (run - e.side_bearing_deg) % 180 == pytest.approx(90.0, abs=0.2)


def _garage_behind_a_tree(hole=1.4, smear=0.0):
    """
    tree_front's house and garage in a height map, as the survey saw them behind the tree.

    The house (north 12..21, east -6..6) 6 m high; the garage against its east
    wall (east 6..11.5), its roof rising from 2.8 m at the south eave (north
    12). West of east 8.4 the roof is not seen for `hole`, nor is the ground in
    front of it west of east 9: the tree stood there. smear: the roof's edge
    seen this far out west of the hole, as scans not quite lined up spread it.
    """
    res = 0.2
    north, east = np.arange(5.0, 25.0, res) + res / 2, np.arange(-10.0, 15.0, res) + res / 2
    nn, ee = np.meshgrid(north, east, indexing='ij')
    top = np.zeros_like(nn)
    top[(nn > 12.0) & (nn < 21.0) & (ee > -6.0) & (ee < 6.0)] = 6.0
    garage = (nn > 12.0) & (nn < 19.0) & (ee >= 6.0) & (ee < 11.5)
    top[garage] = 2.8 + 0.4 * np.minimum(nn - 12.0, 19.0 - nn)[garage]
    top[(nn > 9.0) & (nn < 12.0) & (ee > 6.0) & (ee < 9.0)] = np.nan
    top[(nn > 11.0) & (nn < 14.0) & (ee > 8.4 - hole) & (ee < 8.4)] = np.nan
    top[(nn > 12.0 - smear) & (nn <= 12.0) & (ee >= 6.0) & (ee < 8.4 - hole)] = 2.8
    return HeightMap((5.0, -10.0), res, top, ground_level=0.0)


def test_an_eave_past_whose_end_the_roof_runs_on_unseen_is_followed_to_the_taller_wall():
    # Gazebo, tree_front_prior (2026-12-07): the garage's south eave measured from
    # 9.1 m east, its west 1.4 m not seen, then its roof at the eave's height up to
    # the house's wall: the gutter runs on 2.4 m, and the report said nothing of it.
    hm = _garage_behind_a_tree()
    e = Eave('lower south gutter', (12.0, 8.6), (12.0, 11.5), 2.8, 180.0)
    assert runs_on(hm, e, at_end=False) == pytest.approx(8.6 - 6.0, abs=0.3)
    assert runs_on(hm, e, at_end=True) < 0.5            # the garage's corner: ground past it
    # The roof's edge spread half a metre out by scans not lined up: still followed.
    assert runs_on(_garage_behind_a_tree(smear=0.6), e, at_end=False) == pytest.approx(
        8.6 - 6.0, abs=0.3)
    # Not seen for longer than the gap: nothing tells that the roof goes on.
    assert runs_on(_garage_behind_a_tree(hole=2.4), e, at_end=False) < 0.5
    # Another building's roof past the gap is not this eave's.
    apart = np.zeros(hm.top.shape, dtype=bool)
    apart[:, :hm.cell(0.0, 7.0)[1]] = True
    assert runs_on(hm, e, at_end=False, apart=apart) < 0.5
    # Measured up to the house's wall: nothing past it.
    whole = Eave('lower south gutter', (12.0, 6.0), (12.0, 11.5), 2.8, 180.0)
    assert runs_on(_garage_behind_a_tree(hole=0.0), whole, at_end=False) < 0.5


def _east_eave_over_a_garage(hole=(9.7, 14.3), between=np.nan, wing=None):
    """
    Return the driveway scene's main east eave as one flight saw it: the roof unseen by it.

    The main roof (east -16..-2.2) 5.6 m high at its east eave, sloping up westwards;
    a garage roof east of it, 2.6 to 4.4 m. Between north `hole`, the main roof's
    last 1.4 m and the garage roof under it are not seen (between: what was seen
    there instead). wing: (north, north) of a part as high as the eave 1 m out.
    """
    res = 0.2
    north, east = np.arange(4.0, 18.0, res) + res / 2, np.arange(-8.0, 4.0, res) + res / 2
    nn, ee = np.meshgrid(north, east, indexing='ij')
    top = np.zeros_like(nn)
    main = (nn > 6.0) & (nn < 16.0) & (ee < -2.2)
    top[main] = (5.6 + 0.45 * (-2.2 - ee))[main]
    garage = (nn > 6.0) & (nn < 14.0) & (ee >= -2.2)
    top[garage] = (2.6 + 0.45 * np.minimum(nn - 6.0, 14.0 - nn))[garage]
    top[(nn > hole[0]) & (nn < hole[1]) & (ee > -3.6) & (ee < 0.0)] = between
    if wing is not None:
        top[(nn > wing[0]) & (nn < wing[1]) & (ee > -2.2) & (ee < 0.0)] = 5.6
    return HeightMap((4.0, -8.0), res, top, ground_level=0.0)


def test_two_pieces_of_an_eave_with_its_roof_unseen_between_them_are_one():
    # Offline, driveway (2026-12-09): the east eave over the garage came out as 3.6 m
    # and 2.0 m, 4.6 m of the roof by it never seen; the gutter between was missed.
    south = Eave('upper east gutter', (6.0, -2.2), (9.6, -2.2), 5.6, 90.0)
    north = Eave('upper east gutter', (14.2, -2.2), (16.0, -2.2), 5.6, 90.0)
    for pieces in ([south, north], [north, south],
                   [Eave(north.name, north.end, north.start, 5.6, 90.0), south]):
        one = _join_hidden(_east_eave_over_a_garage(), pieces)
        assert len(one) == 1
        assert sorted((one[0].start[0], one[0].end[0])) == pytest.approx([6.0, 16.0], abs=0.1)
    # Seen between them, and not the roof (the ground, a gap between two roofs): two.
    assert len(_join_hidden(_east_eave_over_a_garage(between=0.0), [south, north])) == 2
    # A part as high as the eave in front of it between them: two.
    assert len(_join_hidden(_east_eave_over_a_garage(wing=(11.0, 12.0)), [south, north])) == 2
    # Further apart than reach: two.
    assert len(_join_hidden(_east_eave_over_a_garage(), [south, north], reach=4.0)) == 2
    # Pieces at different heights, or a step apart across the line, are not one eave.
    assert len(_join_hidden(_east_eave_over_a_garage(), [
        south, Eave(north.name, north.start, north.end, 6.2, 90.0)])) == 2
    assert len(_join_hidden(_east_eave_over_a_garage(), [
        south, Eave(north.name, (14.2, -1.2), (16.0, -1.2), 5.6, 90.0)])) == 2
    # Gazebo, the same scene: on the line between them, only the garage's ridge under
    # the overhang was seen, on one row. For 0.4 m, one; for a metre, two.
    for rows, pieces in ((2, 1), (5, 2)):
        hm = _east_eave_over_a_garage()
        i, j = (int((at - lo) / hm.res + 0.5) for at, lo in ((9.8, 4.0), (-2.6, -8.0)))
        hm.top[i:i + rows, j:j + 4] = 4.4
        assert len(_join_hidden(hm, [south, north])) == pieces


def test_an_eave_whose_edge_is_seen_past_its_end_but_not_the_roof_behind_runs_on():
    # Gazebo, tree_front (2026-12-08): the house's south eave measured to 3.7 m east,
    # its corner at 6.5. Past 4.1 m, just inside the edge only the ground under the
    # overhang was seen, not the roof above it; the edge itself was, on the line.
    hm = _garage_behind_a_tree(hole=0.0)
    north, east = np.meshgrid(*(np.arange(lo, lo + hm.res * n, hm.res) + hm.res / 2
                                for lo, n in ((5.0, hm.top.shape[0]), (-10.0, hm.top.shape[1]))),
                              indexing='ij')
    hm.top[(north > 12.0) & (north < 12.4) & (east > 4.1) & (east < 5.5)] = 0.0
    hm.top[(north > 11.8) & (north < 12.0) & (east > -6.5) & (east < 6.5)] = 6.0
    e = Eave('upper south gutter', (11.9, -6.0), (11.9, 3.7), 6.0, 180.0)
    assert runs_on(hm, e, at_end=True) == pytest.approx(6.5 - 3.7, abs=0.3)
    # Ground on the line too: the roof ends there.
    hm.top[(north > 11.6) & (north < 12.0) & (east > 4.1) & (east < 5.5)] = 0.0
    assert runs_on(hm, e, at_end=True) < 0.5


def _wing_by_a_spruce(end=17.5, ground=None, top=12.0, seen_to=14.0, filled=False):
    """
    Return a wing's roof as seen with a spruce at its front corner, and the crown's heights.

    The wing (north 0..`end`, east 0..5), its west eave 6 m high at east 0; a
    spruce 0.9 m west of that eave at north 17.5, its crown 2.5 m round and
    `top` high, seen from above over everything it covers. The roof is seen up
    to north `seen_to`; past that, under no crown, nothing is (ground: (north,
    north) where the ground past the wing's end was seen instead). The crown's
    heights fall to 4 m at its edge, or, filled, are its top's to its outline, as
    HouseTask._over gives them.
    """
    res = 0.2
    north, east = np.arange(-2.0, 24.0, res) + res / 2, np.arange(-6.0, 8.0, res) + res / 2
    nn, ee = np.meshgrid(north, east, indexing='ij')
    hm_top = np.zeros_like(nn)
    wing = (nn > 0.0) & (nn < end) & (ee > 0.0) & (ee < 5.0)
    hm_top[wing] = (6.0 + 0.5 * ee)[wing]
    hm_top[(nn > seen_to) & (ee > -3.0) & (ee < 5.0)] = np.nan
    if ground is not None:
        hm_top[(nn > ground[0]) & (nn < ground[1]) & (ee > -3.0) & (ee < 5.0)] = 0.0
    d = np.hypot(nn - 17.5, ee + 0.9)
    over = np.where(d < 2.5, top - (top - 4.0) * d / 2.5, np.nan)
    hm_top = np.where(np.isfinite(over), over, hm_top)
    if filled:
        over = np.where(d < 2.5, top, np.nan)
    return HeightMap((-2.0, -6.0), res, hm_top, ground_level=0.0), over


def test_an_eave_that_runs_under_a_crown_may_run_on_to_the_end_of_the_house():
    # Gazebo, the owner's scene (2026-12-10): a spruce at a wing's front corner, 0.9 m
    # off its side. The side's eave was measured to 3.5 m short of the corner, 1.8 m not
    # seen past it, then the crown over the line; the report said nothing of the rest.
    hm, over = _wing_by_a_spruce()
    e = Eave('upper west gutter', (0.0, 0.0), (14.0, 0.0), 6.0, 270.0)

    def house(p):
        return 0.0 <= p[0] <= 17.5 and 0.0 <= p[1] <= 5.0

    # A crown is taller than the eave: without knowing it is not the house, it stops.
    assert runs_on(hm, e, at_end=True) < 0.5
    # Under it the gutter may run on, up to the house's end as measured.
    assert runs_on(hm, e, at_end=True, over=over, within=house) == pytest.approx(3.5, abs=0.3)
    # Past that the crown stands over the ground, not the house.
    assert runs_on(hm, e, at_end=True, over=over) > 17.5 - 14.0 + 1.0
    # The ground seen past the wing's end before the crown: it ends there.
    hm, over = _wing_by_a_spruce(end=14.0, ground=(14.0, 15.0))
    assert runs_on(hm, e, at_end=True, over=over, within=house) < 0.5
    # Measured to its end: nothing past it, whatever stands there.
    hm, over = _wing_by_a_spruce()
    whole = Eave(e.name, (0.0, 0.0), (17.5, 0.0), 6.0, 270.0)
    assert runs_on(hm, whole, at_end=True, over=over, within=house) < 0.5
    # A shrub lower than the eave hides nothing of it.
    hm, over = _wing_by_a_spruce(top=5.5)
    assert runs_on(hm, e, at_end=True, over=over, within=house) < 0.5
    # The other end, past which the ground is seen: as before.
    assert runs_on(hm, e, at_end=False, over=over, within=house) < 0.5


def test_an_eave_does_not_run_on_where_the_air_on_its_line_was_seen_free():
    # Gazebo, tree_corner (2026-12-16), four flights of four: the porch's south eave
    # was carried on 4.6 to 5.2 m along the house's front, under the outline of the
    # spruce at the corner. No point lay in those cells: the camera had looked through
    # them, under the crown's edge, to the wall. Two segments of no gutter were reported.
    hm, over = _wing_by_a_spruce(filled=True)
    hm.top[(hm.top > 6.5) & np.isfinite(over)] = np.nan      # no point under the outline
    e = Eave('upper west gutter', (0.0, 0.0), (14.0, 0.0), 6.0, 270.0)

    def house(p):
        return 0.0 <= p[0] <= 17.5 and 0.0 <= p[1] <= 5.0

    def free_past(north):
        return lambda points: points[:, 0] > north

    assert runs_on(hm, e, at_end=True, over=over, within=house) == pytest.approx(3.5, abs=0.3)
    # Seen through from 1 m past its end on: nothing is there, under the outline or not.
    assert runs_on(hm, e, at_end=True, over=over, within=house, free=free_past(15.0)) < 0.5
    # Seen through past where the roof was seen at its height: it runs on up to there.
    short = Eave(e.name, (0.0, 0.0), (10.0, 0.0), 6.0, 270.0)
    assert runs_on(hm, short, at_end=True, over=over, within=house,
                   free=free_past(16.0)) == pytest.approx(6.0, abs=0.3)
    # Where the roof is seen at its height, a thin edge's air seen free stops nothing.
    assert runs_on(hm, short, at_end=True, free=free_past(11.0)) == pytest.approx(4.0, abs=0.3)
    # Not all of it seen free (a ray past the gutter's lip): as before.
    assert runs_on(hm, e, at_end=True, over=over, within=house,
                   free=lambda points: points[:, 2] > 6.1) == pytest.approx(3.5, abs=0.3)


def _wing_as_the_prior_has_it(hm, inward=0.0, past=None, end=17.5):
    """
    Return the wing's roof heights as a site prior has them, on hm's grid.

    Lying `inward` metres east of where it is; past: (north, height) from where the
    prior has another roof there instead (a porch, a taller block).
    """
    n = hm.origin[0] + (np.arange(hm.top.shape[0]) + 0.5) * hm.res
    e = hm.origin[1] + (np.arange(hm.top.shape[1]) + 0.5) * hm.res
    nn, ee = np.meshgrid(n, e, indexing='ij')
    ee = ee - inward
    h = np.where((nn > 0.0) & (nn < end) & (ee > 0.0) & (ee < 5.0), 6.0 + 0.5 * ee, np.nan)
    if past is not None:
        h[np.isfinite(h) & (nn > past[0])] = past[1]
    return h


def test_an_eave_whose_roof_was_not_seen_runs_on_where_the_prior_has_the_house():
    # Gazebo, the owner's scene (2026-12-13): the north-west wing's side was seen from
    # above in some flights only; its eave was measured 5 m to 14 m long, and past it the
    # roof was not seen for more than 2 m: the rest of the gutter was in no report.
    hm, over = _wing_by_a_spruce(seen_to=9.0, filled=True)
    e = Eave('upper west gutter', (0.0, 0.0), (9.0, 0.0), 6.0, 270.0)

    def house(p):
        return 0.0 <= p[0] <= 17.5 and 0.0 <= p[1] <= 5.0

    kw = {'over': over, 'within': house}
    # 6 m not seen before the crown: it stops.
    assert runs_on(hm, e, at_end=True, **kw) < 0.5
    # Where the prior has the wing, at the eave's height, the roof goes on: then under
    # the crown, to the house's end as measured.
    prior = _wing_as_the_prior_has_it(hm)
    assert runs_on(hm, e, at_end=True, house=prior, **kw) == pytest.approx(8.5, abs=0.3)
    # The prior lying 1 m in: its edge within its error of the line, or not.
    prior = _wing_as_the_prior_has_it(hm, inward=1.0)
    assert runs_on(hm, e, at_end=True, house=prior, house_in=0.5, **kw) < 0.5
    assert runs_on(hm, e, at_end=True, house=prior, house_in=1.2,
                   **kw) == pytest.approx(8.5, abs=0.3)
    # Where the prior has a lower roof there, or a taller block, it is not this eave's.
    for past in ((10.0, 3.0), (10.0, 9.0)):
        prior = _wing_as_the_prior_has_it(hm, past=past)
        assert runs_on(hm, e, at_end=True, house=prior, **kw) < 0.5 + 10.0 - 9.0
    # As far as the prior has the house: with no crown, the wing ending at north 12.
    prior = _wing_as_the_prior_has_it(hm, end=12.0)
    assert runs_on(hm, e, at_end=True, house=prior) == pytest.approx(3.0, abs=0.3)
    # Measured to 5 m, the rest more than 10 m on: as far as it is asked to look.
    short = Eave(e.name, (0.0, 0.0), (5.0, 0.0), 6.0, 270.0)
    hm, over = _wing_by_a_spruce(seen_to=5.0, filled=True)
    prior = _wing_as_the_prior_has_it(hm)
    assert runs_on(hm, short, at_end=True, house=prior, over=over,
                   within=house) == pytest.approx(10.0, abs=0.3)
    assert runs_on(hm, short, at_end=True, house=prior, over=over, within=house,
                   reach=25.0) == pytest.approx(12.5, abs=0.3)


def test_an_eave_measured_askew_runs_on_over_the_steep_roof_it_drifts_onto():
    # Gazebo, the owner's scene (2026-12-14): the north-west wing's eave, measured to
    # 5.6 m and 1.3 deg askew, was carried on where the prior has the house. 7.6 m on,
    # its line 0.24 m inside the edge, it met the roof seen there, 0.6 to 0.7 m above
    # the eave on the steep roof, took it for a higher roof ahead and stopped.
    res = 0.2
    north, east = np.arange(-2.0, 24.0, res) + res / 2, np.arange(-6.0, 8.0, res) + res / 2
    nn, ee = np.meshgrid(north, east, indexing='ij')
    wing = (nn > 0.0) & (nn < 17.5) & (ee > 0.0) & (ee < 5.0)
    hm_top = np.where(wing, 6.0 + 1.5 * ee, 0.0)
    # Seen to north 5.6, and again from 13.4 to 14.4; between them and past, not.
    hm_top[(((nn > 5.6) & (nn < 13.4)) | (nn > 14.4)) & (ee > -3.0) & (ee < 5.0)] = np.nan
    hm = HeightMap((-2.0, -6.0), res, hm_top, ground_level=0.0)
    e = Eave('upper west gutter', (0.0, 0.0), (5.6, 0.17), 6.0, 270.0)

    def house(p):
        return 0.0 <= p[0] <= 17.5 and 0.0 <= p[1] <= 5.0

    kw = {'within': house, 'reach': 25.0, 'house_in': 0.6}
    # Without the prior: not seen for more than 2 m, it stops.
    assert runs_on(hm, e, at_end=True, within=house, reach=25.0) < 0.5
    # With it: over the roof seen higher than the eave, on to the house's end.
    prior = _wing_as_the_prior_has_it(hm)
    assert runs_on(hm, e, at_end=True, house=prior, **kw) == pytest.approx(11.9, abs=0.3)
    # Where the prior has a taller block there instead, it stops at the block.
    prior = _wing_as_the_prior_has_it(hm, past=(13.0, 9.0))
    assert runs_on(hm, e, at_end=True, house=prior, **kw) < 13.4 - 5.6 + 0.3


def test_the_outline_past_which_nothing_was_seen_is_found_and_cut_into_stretches():
    # Gazebo, driveway (2026-12-09): the porch's east half was never seen, nor anything
    # past the half that was; its gutter was missed.
    res = 0.2
    north, east = np.arange(0.0, 20.0, res) + res / 2, np.arange(-10.0, 10.0, res) + res / 2
    nn, ee = np.meshgrid(north, east, indexing='ij')
    top = np.zeros_like(nn)                                            # the ground, seen
    roof = (nn > 6.0) & (nn < 14.0) & (np.abs(ee) < 6.0)
    top[roof] = 5.0
    top[(nn > 4.0) & (nn < 6.0) & (ee > -3.0) & (ee < 0.0)] = np.nan   # 3 m past it not seen
    top[(nn > 9.0) & (nn < 11.0) & (np.abs(ee) < 2.0)] = np.nan       # a hole in the roof
    hm = HeightMap((0.0, -10.0), res, top, ground_level=0.0)
    mask = roof & np.isfinite(top)
    cells = unseen_edges(hm, mask)
    # The roof's south row over the 3 m, facing south; not round the hole.
    assert {c for c, _ in cells} == {(30, j) for j in range(35, 50)}
    assert all(o == pytest.approx((-1.0, 0.0)) for _, o in cells)
    [(mid, out)] = unseen_stretches(hm, cells)
    assert mid == pytest.approx((6.1, -1.5), abs=0.01) and out == pytest.approx((-1.0, 0.0))
    # Seen free from the roof's height down there (rays under the eave): known.
    assert not unseen_edges(hm, mask, clear_below=lambda n, e, h: 0.0)
    # Something not seen may stand higher than the roof 1 m east of its east edge,
    # along 4 m of it (tree_corner's west gutter, 2026-12-17): those cells too,
    # though the ground was seen past them and the air seen free under the eave.
    tall = unseen_edges(hm, mask, clear_below=lambda n, e, h: 0.0,
                        closed=lambda n, e, alt: 8.0 < n < 12.0 and 6.8 < e < 7.2 and alt < 7.0)
    assert {c for c, _ in tall} == {(i, 79) for i in range(40, 60)}
    assert all(o == pytest.approx((0.0, 1.0)) for _, o in tall)
    assert not unseen_edges(hm, mask, clear_below=lambda n, e, h: 0.0,
                            closed=lambda n, e, alt: 7.4 < e < 7.8)      # past the reach
    # Shorter than min_length: left; longer than spacing: cut.
    assert not unseen_stretches(hm, cells, min_length=3.2)
    assert len(unseen_stretches(hm, cells, spacing=1.0)) == 3


def test_a_stretch_faces_one_way_round_corners_and_along_a_diagonal():
    # Codex's review (2026-12-09): nothing seen past any side of a 20 x 10 m roof was one
    # stretch, its opposite sides cancelling; now a stretch per side, every piece on its
    # edge and facing straight out.
    res = 0.2
    north, east = np.arange(0.0, 20.0, res) + res / 2, np.arange(-15.0, 15.0, res) + res / 2
    nn, ee = np.meshgrid(north, east, indexing='ij')
    top = np.full_like(nn, np.nan)
    top[(nn > 5.0) & (nn < 15.0) & (np.abs(ee) < 10.0)] = 5.0
    hm = HeightMap((0.0, -15.0), res, top, ground_level=0.0)
    found = unseen_stretches(hm, unseen_edges(hm, np.isfinite(top)))
    assert sorted((round(dn), round(de)) for _, (dn, de) in found) == sorted(
        [(-1, 0)] * 4 + [(1, 0)] * 4 + [(0, -1)] * 2 + [(0, 1)] * 2)
    for (n, e), (dn, de) in found:
        assert abs(dn) + abs(de) == pytest.approx(1.0)
        edge = {(-1, 0): (n, 5.1), (1, 0): (n, 14.9), (0, -1): (e, -9.9), (0, 1): (e, 9.9)}
        at, where = edge[(round(dn), round(de))]
        assert at == pytest.approx(where, abs=0.01)
    # A diagonal edge, a staircase of cells facing two ways: one stretch facing out.
    top = np.zeros_like(nn)
    roof = (nn > 5.0) & (nn < 15.0) & (ee > -10.0) & (ee < 5.0) & (nn + ee < 15.0)
    top[roof] = 5.0
    top[~roof & (nn + ee < 17.0) & (nn + ee >= 15.0)] = np.nan          # not seen past it
    hm = HeightMap((0.0, -15.0), res, top, ground_level=0.0)
    found = unseen_stretches(hm, unseen_edges(hm, roof))
    diagonal = [((n, e), o) for (n, e), o in found
                if o[0] * math.sqrt(0.5) + o[1] * math.sqrt(0.5) > math.cos(math.radians(20))]
    assert len(diagonal) == 2                                   # 7 m: two pieces
    assert all(abs(n + e - 15.0) < 0.4 for (n, e), _ in diagonal)


def test_a_piece_shorter_than_the_house_s_eaves_is_turned_square_to_them():
    # Gazebo, driveway (2026-12-09): 0.8 m of the east eave by its corner ran 18 deg off,
    # and joined to the rest turned the whole eave 7 deg.
    north = Eave('north gutter', (16.1, -15.4), (16.1, -2.0), 5.6, 0.0)
    west = Eave('west gutter', (5.7, -15.4), (16.1, -15.4), 5.6, 270.0)
    bent = Eave('east gutter', (15.5, -2.1), (14.7, -2.4), 5.6, 108.0)
    off = Eave('east gutter', (12.0, 0.0), (11.0, 0.5), 2.6, 120.0)            # 30 deg off
    out = _square_up([north, west, bent, off])
    assert out[0] == north and out[1] == west and out[3] == off
    turned = out[2]
    assert turned.side_bearing_deg == pytest.approx(90.0)
    assert turned.length == pytest.approx(bent.length, abs=0.01)
    mid = np.add(turned.start, turned.end) / 2
    assert mid == pytest.approx(np.add(bent.start, bent.end) / 2, abs=0.01)    # about its middle
    assert turned.start[0] > turned.end[0]                                     # the same way
    # A house turned 30 deg: its square too. 转了 30 度的房屋：按它自己的方正。
    turn = [Eave(e.name, e.start, e.end, e.height, (e.side_bearing_deg + 30) % 360)
            for e in (north, west, bent)]
    assert _square_up(turn)[2].side_bearing_deg == pytest.approx(120.0)
    # No eave long enough, or long ones not square to each other: as they are.
    assert _square_up([bent, off]) == [bent, off]
    skew = Eave('west gutter', west.start, west.end, 5.6, 250.0)
    assert _square_up([north, skew, bent]) == [north, skew, bent]


def _roof(inside, res=0.2):
    """Return a roof over the cells `inside`, rising 0.5 m a metre from its outline, 6 to 8 m."""
    n = np.arange(0, 20, res) + res / 2
    nn, ee = np.meshgrid(n, n, indexing='ij')
    inside = inside(nn, ee)
    out = np.column_stack([nn[~inside], ee[~inside]])
    top = np.zeros_like(nn)
    for i, j in np.argwhere(inside):
        d = np.min(np.hypot(out[:, 0] - nn[i, j], out[:, 1] - ee[i, j]))
        top[i, j] = min(6.0 + 0.5 * (d - res / 2), 8.0)
    return HeightMap((0.0, 0.0), res, top), nn, ee


def test_a_corner_too_short_for_an_eave_is_a_piece_of_eave():
    # The owner's scene in Gazebo (2026-12-11): where two wings meet, a corner 1.8 m
    # wide; its gutters are too short for eave_lines, and the report left them out.
    hm, _, _ = _roof(lambda n, e: (n > 2) & (n < 14) & (e > 2) & (e < 14)
                     & ~((n > 12.2) & (e > 7.2) & (e < 8.8)))
    b = buildings(hm, (0.0, 0.0))[0]
    cells = edge_cells(hm, b.cells)
    eaves = eave_lines(hm, cells, building=b.cells)
    assert all(e.length > 11.0 for e in eaves)                 # the corner's are not eaves
    pieces = eave_pieces(hm, cells, eaves, b.cells)
    assert len(pieces) == 1
    p = pieces[0]
    assert p.height == pytest.approx(6.05, abs=0.1)
    assert p.length == pytest.approx(1.8, abs=0.3)
    assert all(11.9 < n < 14.0 and 6.9 < e < 9.1 for n, e in p.points)
    # Its three sides, each facing one way into it, are short eaves, named apart from
    # the house's; with them nothing is left.
    short = short_eaves(hm, cells, pieces, eaves, b.cells)
    assert sorted((e.name, e.side_bearing_deg) for e in short) == [
        ('short east gutter', 90.0), ('short north gutter', 0.0), ('short west gutter', 270.0)]
    assert all(e.length == pytest.approx(1.6, abs=0.3) and e.height == pytest.approx(6.05, abs=0.1)
               for e in short)
    assert eave_pieces(hm, cells, eaves + short, b.cells) == []
    # A name the house's eaves have taken gets a number.
    taken = [Eave('short north gutter', (0.0, 0.0), (0.0, 5.0), 6.0, 0.0)]
    renamed = short_eaves(hm, cells, pieces, eaves + taken, b.cells)
    assert 'short north gutter 2' in {e.name for e in renamed}


def _wings_round_a_lower_eave(res=0.2):
    """Return a cross roof, eaves 6.0 m up, and two wings past its north eave, theirs 6.25 m."""
    n = np.arange(0, 20, res) + res / 2
    nn, ee = np.meshgrid(n, n, indexing='ij')
    cross = (nn > 2) & (nn < 12.2) & (ee > 2) & (ee < 14)
    wing_w = (nn > 7) & (nn < 14) & (ee > 2) & (ee < 7.2)
    wing_e = (nn > 7) & (nn < 14) & (ee > 8.8) & (ee < 14)
    top = np.where(cross, np.minimum(6.0 + 0.4 * np.minimum(nn - 2, 12.2 - nn), 8.0), 0.0)
    for wing, a, b in ((wing_w, 2.0, 7.2), (wing_e, 8.8, 14.0)):
        top = np.where(wing, np.maximum(top, np.minimum(
            6.25 + 0.5 * np.minimum(ee - a, b - ee), 8.0)), top)
    return HeightMap((0.0, 0.0), res, top)


def test_a_lower_eave_between_two_wings_is_one_short_eave():
    # The owner's scene in Gazebo (2026-12-12): the cross gable's eave between the
    # wings, 2 m, 0.2 m below theirs. The roof's slope by its ends took in the wings'
    # roofs, and 0.7 m was left of it, reported not inspected. Its cells face where
    # their roof drops, and it is one eave from wing to wing.
    hm = _wings_round_a_lower_eave()
    b = buildings(hm, (0.0, 0.0))[0]
    cells = edge_cells(hm, b.cells)
    eaves = eave_lines(hm, cells, building=b.cells)
    pieces = eave_pieces(hm, cells, eaves, b.cells)
    short = short_eaves(hm, cells, pieces, eaves, b.cells)
    back = [e for e in short if e.side_bearing_deg == 0.0]
    assert len(back) == 1
    e = back[0]
    assert e.height == pytest.approx(6.04, abs=0.05)
    assert (e.start[0], e.end[0]) == pytest.approx((12.1, 12.1), abs=0.15)
    assert sorted((e.start[1], e.end[1])) == pytest.approx([7.2, 8.8], abs=0.15)
    assert sorted(e.side_bearing_deg for e in short) == [0.0, 90.0, 270.0]
    assert eave_pieces(hm, cells, eaves + short, b.cells) == []


def test_cells_stepping_across_the_house_make_no_short_eave():
    # The owner's scene in Gazebo (2026-12-12, 155229): the roof by the gap's corner
    # was not seen from above, and its edge stepped back along the grid's cells, 45
    # degrees to the house, each step facing the gap. Faced alike, they made a line
    # 41 degrees off, photographed where no gutter hangs. Not square to the house,
    # such a line is left a piece.
    hm = _wings_round_a_lower_eave()
    b = buildings(hm, (0.0, 0.0))[0]
    eaves = eave_lines(hm, edge_cells(hm, b.cells), building=b.cells)
    steps = [EdgeCell(hm.cell(8.1 + 0.2 * k, 5.1 + 0.2 * k), 6.0, (1.0, 0.0), 'eave', (1.0, 0.0))
             for k in range(10)]
    pts = [tuple(round(float(v), 3) for v in hm.center(c.cell)) for c in steps]
    piece = EdgePiece(pts, 6.0 + hm.ground_level, pts[0], pts[-1])
    assert short_eaves(hm, steps, [piece], eaves, b.cells) == []
    assert len(short_eaves(hm, steps, [piece], eaves, b.cells, turn_deg=50.0)) == 1


def test_the_end_of_a_roof_level_along_it_keeps_its_cells_facing():
    # Offline (2026-12-12): faced where they drop, four cells across the end of the
    # owner's porch canopy, its roof level along it, made a gutter where none hangs.
    # Water runs to the side a roof drops on only where it rises behind.
    n = np.arange(0, 10, 0.2) + 0.1
    nn, ee = np.meshgrid(n, n, indexing='ij')
    porch = (nn > 2) & (nn < 3.4) & (ee > 2) & (ee < 8)
    hm = HeightMap((0.0, 0.0), 0.2, np.where(porch, 2.8 + 0.05 * (3.4 - nn), 0.0))
    b = buildings(hm, (0.0, 0.0), min_height=1.0)[0]
    end = min(edge_cells(hm, b.cells), key=lambda c: math.dist(hm.center(c.cell), (2.7, 2.1)))
    assert _drop_side(hm, end, 0.0, None, 1.0) is end
    # Between the wings the roof rises behind the eave, and its cell faces its drop.
    hm = _wings_round_a_lower_eave()
    b = buildings(hm, (0.0, 0.0))[0]
    near = min(edge_cells(hm, b.cells), key=lambda c: math.dist(hm.center(c.cell), (12.1, 7.7)))
    assert near.direction[1] > 0.5                       # the wing's way, by its roof
    assert _drop_side(hm, near, 0.0, None, 1.0).direction == pytest.approx((1.0, 0.0), abs=1e-6)


def test_an_edge_with_no_open_air_seen_over_it_is_no_piece_of_eave():
    # Another flight of the owner's scene (2026-12-11): under the eave between the
    # wings the down camera saw the wall up to 4.3 m, the roof over it never; the
    # wall's top made an edge. Over a roof's edge the air is seen free.
    hm, _, _ = _roof(lambda n, e: (n > 2) & (n < 14) & (e > 2) & (e < 14)
                     & ~((n > 12.2) & (e > 7.2) & (e < 8.8)))
    b = buildings(hm, (0.0, 0.0))[0]
    cells = edge_cells(hm, b.cells)
    eaves = eave_lines(hm, cells, building=b.cells)
    g = hm.ground_level

    def seen_free(n: float, e: float, height: float) -> float:
        return float(hm.top[hm.cell(n, e)]) + g + 0.2      # free down to its top

    def under_a_roof(n: float, e: float, height: float) -> float:
        return math.inf                                     # over it nothing seen free

    assert len(eave_pieces(hm, cells, eaves, b.cells, clear_below=seen_free)) == 1
    assert eave_pieces(hm, cells, eaves, b.cells, clear_below=under_a_roof) == []


def test_an_apex_standing_over_a_lower_roof_is_no_piece_of_eave():
    # The owner's scene in Gazebo (2026-12-11): a cross gable's apex stood 1.7 m wide
    # over the lower roof, its cells taken for an eave's (flat at the edge). Behind
    # it the roof falls away both sides: water does not run to it.
    hm, nn, ee = _roof(lambda n, e: (n > 2) & (n < 14) & (e > 2) & (e < 14))
    cross = (nn > 2) & (nn < 10) & (ee > 6.5) & (ee < 9.5)
    hm.top[:] = np.where(cross, np.maximum(hm.top, 8.1 + (1.5 - np.abs(ee - 8.0))), hm.top)
    b = buildings(hm, (0.0, 0.0))[0]
    cells = [dataclasses.replace(c, kind='eave') if c.height > 8.5 else c
             for c in edge_cells(hm, b.cells)]
    eaves = eave_lines(hm, cells, building=b.cells)
    assert eave_pieces(hm, cells, eaves, b.cells) == []
    apexes = eave_pieces(hm, cells, eaves, b.cells, fall=99.0)   # without the test
    assert sorted(round(p.start[0]) for p in apexes) == [2, 10]   # both gable ends

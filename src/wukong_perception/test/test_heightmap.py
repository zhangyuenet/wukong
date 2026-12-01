# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""Height-map perception: nearest building, eaves on several levels, any heading."""

import math

import numpy as np
import pytest

from test_geometry import synthetic_house  # noqa: I100 - sibling test module
from wukong_perception.geometry import Eave
from wukong_perception.heightmap import (_extend, buildings, eave_lines, edge_cells,
                                         ground_height, HeightMap)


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
    blds, eaves = _eaves(p[~house])
    south = [e for e in eaves if e.side_bearing_deg == pytest.approx(180.0, abs=20)
             and abs(e.point(0.5)[1]) < 1.0]
    north = [e for e in eaves if e.side_bearing_deg % 360 == pytest.approx(0.0, abs=20)
             and abs(e.point(0.5)[1]) < 1.0]
    assert [round(e.start[0]) for e in south] == [10]
    assert [round(e.start[0]) for e in north] == [18]

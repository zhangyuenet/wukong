# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
Tests for the trees of the simulation scenes (sim/trees.py) and how they are hit (sim/raycast.py).

    python3 -m pytest sim/test_trees.py
"""

import math
import os
import random
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import raycast  # noqa: E402
import trees  # noqa: E402

HOUSE = [[(12.0, -6.5), (12.0, 6.5), (22.0, 6.5), (22.0, -6.5)]]     # an outline, north/east


def _tree(kind='spruce', **kw):
    cfg = {'kind': kind, 'at': [10.0, -7.75], 'height': 16.0, 'crown_base': 0.4,
           'crown_radius': 3.5}
    cfg.update(kw)
    return trees.build([cfg], {'house': HOUSE}, random.Random(3))


def test_the_same_scenario_makes_the_same_trees():
    assert _tree() == _tree()


@pytest.mark.parametrize('kind, extra, boxes, thinnest', [
    ('spruce', {}, (150, 400), 0.12),
    ('columnar', {'height': 6.6, 'crown_radius': 0.75}, (60, 200), 0.2),
    ('deciduous', {'height': 11.0, 'crown_base': 3.0, 'crown_radius': 5.0}, (60, 400), 0.02),
    ('pole', {'height': 8.5}, (3, 3), 0.1),
])
def test_each_kind_is_a_trunk_and_many_parts_down_to_thin_ones(kind, extra, boxes, thinnest):
    _, truth = _tree(kind, **extra)
    b = np.array(truth[0]['boxes'])
    assert boxes[0] <= len(b) <= boxes[1]
    assert b[:, 7:9].min() == pytest.approx(thinnest, abs=0.012)
    n, e, radius, top = trees.envelope(truth[0])
    assert (n, e) == (10.0, -7.75) and top <= truth[0]['height'] + 1.5


def test_branches_trimmed_by_a_house_stop_at_its_outline():
    _, wild = _tree()
    _, trimmed = _tree(trimmed_by=['house'])

    def ends(rows):
        out = []
        for x, y, z, _, pitch, yaw, length, _, _ in rows[1:]:     # not the trunk
            k = length / 2 * math.cos(pitch)
            out.append((y + k * math.sin(yaw), x + k * math.cos(yaw)))   # far end, north/east
        return out
    inside = [p for p in ends(trimmed[0]['boxes']) if trees._inside(p, HOUSE[0])]
    assert inside == []
    assert any(trees._inside(p, HOUSE[0]) for p in ends(wild[0]['boxes']))


def test_boxes_are_hit_where_their_triangles_are():
    _, truth = _tree('deciduous', height=11.0, crown_base=3.0, crown_radius=5.0)
    boxes = raycast.boxes_from(truth[0]['boxes'])
    pose = (2.0, -3.0, 6.0, math.radians(20.0))
    fast = raycast.render_depth(np.zeros((0, 3, 3)), pose, stride=8, boxes=boxes)
    slow = raycast.render_depth(raycast.box_triangles(boxes), pose, stride=8)
    assert np.isfinite(fast).sum() > 100
    assert np.array_equal(np.isinf(fast), np.isinf(slow))
    assert np.allclose(fast[np.isfinite(fast)], slow[np.isfinite(slow)], atol=1e-4)


def test_the_distance_to_boxes_is_the_distance_to_their_surface():
    _, truth = _tree('columnar', height=6.6, crown_radius=0.75)
    boxes = raycast.boxes_from(truth[0]['boxes'])
    rng = np.random.default_rng(0)
    pts = np.column_stack([rng.uniform(-12, -3, 200), rng.uniform(7, 16, 200),
                           rng.uniform(0, 9, 200)])                 # ENU
    d = raycast.box_distance(pts, boxes)
    ref = raycast.mesh_distance(pts, raycast.box_triangles(boxes))
    outside = d > 0
    assert outside.sum() > 150
    assert np.allclose(d[outside], ref[outside], atol=1e-6)


def test_the_envelope_holds_every_part():
    _, truth = _tree(trimmed_by=['house'])
    n, e, radius, top = trees.envelope(truth[0])
    c, h, r = raycast.boxes_from(truth[0]['boxes'])
    assert np.hypot(c[:, 1] - n, c[:, 0] - e).max() <= radius
    assert c[:, 2].max() <= top


def _wall_scene(with_tree):
    """Return a wall 10 m long at north 12 (facing south); with_tree, a spruce before it."""
    wall = raycast.boxes_from([[0.0, 12.25, 2.75, 0, 0, 0, 10.0, 0.5, 5.5]])
    tris = raycast.box_triangles(wall)
    if not with_tree:
        return tris, raycast.boxes_from([]), []
    _, truth = trees.build([{'kind': 'spruce', 'at': [9.0, 0.0], 'height': 12.0,
                             'crown_base': 0.4, 'crown_radius': 3.0}], {}, random.Random(1))
    return tris, raycast.boxes_from(truth[0]['boxes']), [trees.envelope(truth[0])]


LIMITS = {'min_altitude': 1.5, 'max_altitude': 18.0, 'max_distance': 45.0}


def test_a_segment_is_expected_photographed_unless_a_tree_stands_before_it():
    seg = ((11.9, -1.5), (11.9, 1.5))
    tris, boxes, env = _wall_scene(False)
    assert trees.expectation(*seg, 5.5, 180.0, tris, boxes, LIMITS) == (True, 'side')
    tris, boxes, env = _wall_scene(True)
    ok, why = trees.expectation(*seg, 5.5, 180.0, tris, boxes, LIMITS, envelopes=env)
    assert not ok and 'from the trees' in why
    # Further along the wall, past the tree's margin, it can be seen again.
    # 沿墙再远一些，过了树的余量，又能拍到。
    far = ((11.9, 3.5), (11.9, 5.0))
    assert trees.expectation(*far, 5.5, 180.0, tris, boxes, LIMITS, envelopes=env)[0]


def test_the_perception_check_surveys_the_trees_too():
    # Codex's review of PR #4: it rendered the triangles only, so a tree scene
    # was surveyed bare. Codex 审查发现它只渲染三角形，树木场景被当成没有树来测。
    world = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'generated', 'tree_front',
                         'wukong_tree_front.sdf')
    if not os.path.isfile(world):
        pytest.skip('sim/generated/tree_front is missing: python3 sim/scenario.py '
                    'sim/scenarios/tree_front.yaml')
    import perception_check
    pole = (0.5, -6.5)
    cloud = perception_check.survey_clouds(world, [(0.5, -1.0, 4.0, -math.pi / 2)])[0]
    near = np.hypot(cloud[:, 0] - pole[0], cloud[:, 1] - pole[1]) < 0.3     # north, east
    assert near.sum() > 20                       # the street light, 5.5 m to the west


def test_a_conifer_crown_is_solid_but_where_it_was_trimmed():
    _, truth = _tree(trimmed_by=['house'])
    crown = trees.Crown(truth[0], HOUSE)
    n, e = truth[0]['at']
    pts = np.array([(e + 1.0, n - 1.0, 5.0),    # among the branches, between whorls or not
                    (e + 1.5, n + 2.2, 2.0),    # inside the house's outline: branches cut there
                    (e - 6.0, n, 5.0),          # beyond the branches' reach
                    (e, n, 20.0)])              # above the top
    assert crown.holds(pts).tolist() == [True, False, False, False]
    assert trees.Crown(truth[0]).holds(pts).tolist() == [True, True, False, False]
    # A bare deciduous crown stays as its branches are.
    _, bare = _tree('deciduous', height=11.0, crown_base=3.0, crown_radius=5.0)
    assert trees.dense_crowns(bare, []) == []


def test_a_gutter_behind_a_spruce_is_not_expected_seen_through_its_whorls():
    """tree_corner's west gutter, south end: seen only through the spruce, 8 m beyond it."""
    here = os.path.dirname(os.path.abspath(__file__))
    world = os.path.join(here, 'generated', 'tree_corner', 'wukong_tree_corner.sdf')
    if not os.path.isfile(world):
        pytest.skip('sim/generated/tree_corner is missing: python3 sim/scenario.py '
                    'sim/scenarios/tree_corner.yaml')
    import json
    with open(os.path.join(here, 'generated', 'tree_corner', 'truth.json')) as f:
        truth = json.load(f)
    tris, boxes = raycast.load_triangles(world), raycast.load_boxes(world)
    env = [trees.envelope(o) for o in truth['obstacles']]
    west = next(g for g in truth['gutters'] if g['name'] == 'main west gutter')
    seg = west['segments'][0]
    args = (tuple(seg['from']), tuple(seg['to']), west['height'], west['side_bearing_deg'],
            tris, boxes, LIMITS)
    assert trees.expectation(*args, envelopes=env, above=True) == (True, 'side')
    crowns = trees.dense_crowns(truth['obstacles'], truth['buildings'])
    ok, why = trees.expectation(*args, envelopes=env, crowns=crowns)
    assert not ok and 'branches or the house hide it' in why
    # From beside it, 5 m along and high, over the spruce's lower branches.
    assert trees.expectation(*args, envelopes=env, above=True, crowns=crowns) == (True, 'above')


def _gap_scene():
    """Return a house 5.5 m tall and a neighbour 9 m tall 3 m east of it: a gap no drone fits."""
    walls = raycast.boxes_from([[0.0, 15.0, 2.75, 0, 0, 0, 8.0, 12.0, 5.5],
                                [11.0, 15.0, 4.5, 0, 0, 0, 8.0, 12.0, 9.0]])
    return raycast.box_triangles(walls), raycast.boxes_from([])


def test_a_gutter_over_a_narrow_gap_is_expected_photographed_only_from_above():
    tris, boxes = _gap_scene()
    seg = ((13.5, 4.1), (16.5, 4.1))                 # along the west wall's top, facing east
    ok, why = trees.expectation(*seg, 5.4, 90.0, tris, boxes, LIMITS)
    assert not ok and 'nor from above' not in why
    assert trees.expectation(*seg, 5.4, 90.0, tris, boxes, LIMITS, above=True) == (True, 'above')
    # Over the owner's lot only: its edge 0.1 m out from the gutter leaves no viewpoint.
    # 只在业主地块上方：地块边缘离水槽 0.1 米时没有视点。
    lot = ((0.0, -10.0), (0.0, 4.2), (30.0, 4.2), (30.0, -10.0))
    ok, why = trees.expectation(*seg, 5.4, 90.0, tris, boxes, LIMITS, lot=lot, above=True)
    assert not ok and 'over the lot' in why and 'nor from above' in why

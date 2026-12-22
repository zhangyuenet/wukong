# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
Tests for the acceptance scorer (sim/evaluate.py).

    python3 -m pytest sim/test_evaluate.py      # with the workspace sourced
"""

import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import evaluate  # noqa: E402
import pytest  # noqa: E402

# Two homes of a row, gutters along north 10.5; the neighbour's has debris.
# 联排中的两户，水槽在北 10.5 一线；邻居家的有杂物。
TRUTH = {'gutters': [
    {'name': 'unit 3 south gutter', 'target': True, 'from': [10.5, -3.0], 'to': [10.5, 3.0],
     'height': 5.3, 'debris': []},
    {'name': 'unit 4 south gutter', 'target': False, 'from': [10.5, 3.0], 'to': [10.5, 9.0],
     'height': 5.3, 'debris': [{'from': [10.5, 5.0], 'to': [10.5, 5.5], 'segment': 2}]},
]}


def _seg(i, east0, east1, said='no', **extra):
    x = {'gutter': 'south gutter', 'segment': i, 'from': [10.5, east0], 'to': [10.5, east1],
         'height': 5.3}
    x.update(extra)
    return {'needs_attention': said, 'findings': '', 'extra': x}


def _score(*photos, poses=None):
    rows, problems, _ = evaluate.evaluate({'flight_ok': True, 'photos': list(photos)}, TRUTH,
                                          poses)
    return all(r[4] for r in rows) and not problems, rows, problems


def test_exact_home_passes():
    assert _score(_seg(1, -3.0, 0.0), _seg(2, 0.0, 3.0))[0]


def test_a_little_past_the_party_wall_is_tolerated():
    assert _score(_seg(1, -3.0, 0.0), _seg(2, 0.0, 3.4))[0]


def test_the_neighbours_gutter_is_an_intrusion_even_when_judged_right():
    # Review finding: one segment over the target and a whole clean neighbour passed.
    # 评审发现：一段覆盖目标户和整户干净邻居的报告可以通过。
    ok, rows, problems = _score(_seg(1, -3.0, 0.0), _seg(2, 0.0, 9.0, said='yes'))
    assert not ok and any(p.startswith('INTRUDED: unit 4') for p in problems)
    assert all(r[4] for r in rows)     # the answer itself was right: debris was in the photo


def test_a_fifth_of_a_clean_gutter_missed_fails():
    # Review finding: a clean gutter reported only for its first 80% passed.
    ok, _, problems = _score(_seg(1, -3.0, 1.8))
    assert not ok and any(p.startswith('MISSED: unit 3') for p in problems)


def test_stretches_set_aside_as_the_neighbours_are_not_scored():
    ok, rows, _ = _score(_seg(1, -3.0, 0.0), _seg(2, 0.0, 3.0), _seg(3, 3.0, 5.0, 'neighbour'))
    assert ok and [r for r in rows if r[3] == 'neighbour']


def test_true_pose_shows_what_the_photo_really_covered(tmp_path):
    # The drone believes it photographed the whole home from in front of it;
    # it really was 1 m further east. 无人机以为拍到了整户，实际位置偏东 1 米。
    import numpy as np
    from wukong_perception.geometry import project, RGB_X500_DEPTH
    believed = (6.0, 0.0, 6.2, 0.0, 0.0, 0.0)
    u = project(np.array([[10.5, -3.0, 5.3], [10.5, 3.0, 5.3]]), RGB_X500_DEPTH, believed)
    photo = _seg(1, -3.0, 3.0, t=100.0, columns=[float(u[0, 0]), float(u[1, 0])],
                 rows=[300, 1000])
    path = tmp_path / 'truth_poses.jsonl'
    with open(path, 'w') as f:
        for t in (99.0, 100.1, 101.0):
            f.write(json.dumps({'t': t, 'n': 6.0, 'e': 1.0, 'alt': 6.2, 'heading': 0.0,
                                'roll': 0.0, 'pitch': 0.0}) + '\n')
    assert _score(photo)[0]                                    # taken on trust: fine
    ok, _, problems = _score(photo, poses=evaluate.TruePoses(str(path)))
    assert not ok
    assert any(p.startswith('MISSED: unit 3') for p in problems)
    gap = [p for p in problems if p.startswith('INTRUDED: unit 4')]
    assert gap and '1.0' in gap[0]


def test_no_true_pose_near_the_photo_falls_back_to_the_claim(tmp_path):
    path = tmp_path / 'truth_poses.jsonl'
    path.write_text(json.dumps({'t': 0.0, 'n': 0, 'e': 0, 'alt': 0, 'heading': 0, 'roll': 0,
                                'pitch': 0}) + '\n')
    photo = _seg(1, -3.0, 3.0, t=100.0, columns=[0.0, 1920.0], rows=[0, 1080])
    assert evaluate.TruePoses(str(path)).at(100.0) is None
    assert _score(photo, poses=evaluate.TruePoses(str(path)))[0]


@pytest.mark.parametrize('cover, longest', [([(0, 6)], 0.0), ([(0, 2), (2.4, 6)], 0.4),
                                            ([(1, 6)], 1.0), ([], 6.0)])
def test_gaps(cover, longest):
    gaps = evaluate._gaps(0.0, 6.0, cover)
    assert (gaps[0][1] - gaps[0][0] if gaps else 0.0) == pytest.approx(longest)


def _with_trees(expect_skip=True):
    """TRUTH with a spruce in front of the target's east half, which may be excused."""
    t = json.loads(json.dumps(TRUTH))
    g = t['gutters'][0]
    g['segments'] = [{'index': 1, 'from': [10.5, -3.0], 'to': [10.5, 0.0], 'expect': 'photo'},
                     {'index': 2, 'from': [10.5, 0.0], 'to': [10.5, 3.0],
                      'expect': 'skip' if expect_skip else 'photo', 'expect_why': 'behind a tree'}]
    # One trunk-like box at north 7, east 1.5, 6 m tall (ENU rows).
    t['obstacles'] = [{'name': 'tree_1_spruce', 'at': [7.0, 1.5],
                       'boxes': [[1.5, 7.0, 3.0, 0, 0, 0, 0.4, 0.4, 6.0]]}]
    return t


def test_a_segment_the_scene_cannot_show_may_go_unphotographed_if_the_report_says_so():
    truth = _with_trees()
    photos = [_seg(1, -3.0, 0.0),
              _seg(2, 0.0, 3.0, said='skipped', findings='not inspected: behind branches')]
    rows, problems, _ = evaluate.evaluate({'flight_ok': True, 'photos': photos}, truth)
    assert problems == [] and [r[4] for r in rows] == [True, True]    # the skip is right
    # Codex's review of PR #4: the skip was scored as a wrong judgement.
    # Skipping a segment the scene does allow is still wrong. 放弃场景能拍到的段仍算错。
    rows, _, _ = evaluate.evaluate({'flight_ok': True, 'photos': photos},
                                   _with_trees(expect_skip=False))
    assert [r[4] for r in rows] == [True, False]
    _, problems, _ = evaluate.evaluate({'flight_ok': True, 'photos': photos[:1]}, truth)
    assert len(problems) == 1 and problems[0].startswith('UNEXPLAINED: unit 3 south gutter: '
                                                         '3.0..6.0 m')
    # A segment the scene allows must be photographed, as before.
    # 场景允许拍摄的段必须拍到，和以前一样。
    _, problems, _ = evaluate.evaluate({'flight_ok': True, 'photos': photos},
                                       _with_trees(expect_skip=False))
    assert any(p.startswith('MISSED: unit 3 south gutter') for p in problems)


class _Poses:
    def __init__(self, *points):
        self.rows = [{'t': float(k), 'n': n, 'e': e, 'alt': a, 'heading': 0.0, 'roll': 0.0,
                      'pitch': 0.0} for k, (n, e, a) in enumerate(points)]


def test_a_flight_near_a_branch_or_under_a_crown_is_a_problem():
    truth = _with_trees()
    assert evaluate.near_trees(truth, _Poses((0.0, 0.0, 5.0), (3.0, 1.5, 5.0))) == []
    near = evaluate.near_trees(truth, _Poses((0.0, 0.0, 5.0), (5.0, 1.5, 5.0)))
    assert len(near) == 1 and near[0].startswith('TOO CLOSE: 1.8 m from tree_1_spruce')
    on_ground = evaluate.near_trees(truth, _Poses((7.0, 2.5, 0.1)))
    assert on_ground == []                       # standing on the ground is not flying


def test_in_the_open_column_only_a_branch_reaching_into_it_counts():
    """A branch 2.7 m east of the takeoff point, the operator's column 2.5 m round it."""
    truth = {'obstacles': [{'name': 'tree_1', 'at': [0.0, 2.8],
                            'boxes': [[2.8, 0.0, 6.0, 0, 0, 0, 0.2, 0.2, 2.0]]}]}
    up = _Poses((0.0, 0.0, 6.0), (0.3, 0.4, 6.0), (-1.3, -0.3, 6.0))   # Gazebo's drift
    assert evaluate.near_trees(truth, up)[0].startswith('TOO CLOSE: 2.3 m from tree_1')
    assert evaluate.near_trees({**truth, 'open_column_radius': 2.5}, up) == []
    # The body no longer wholly inside: the tree margin. 机体不再整个在通道内：用树木余量。
    assert evaluate.near_trees({**truth, 'open_column_radius': 2.5},
                               _Poses((0.0, 1.6, 6.0))) != []
    # A branch inside the column keeps the tree margin, from anywhere (Codex, PR 27).
    # 通道内的枝条在任何位置都保留树木余量。
    inside = {'open_column_radius': 2.5,
              'obstacles': [{'name': 'tree_1', 'at': [1.7, 0.0],
                             'boxes': [[0.0, 1.7, 6.0, 0, 0, 0, 0.2, 0.2, 0.2]]}]}
    assert evaluate.near_trees(inside, _Poses((-1.0, 0.0, 6.0)))[0].startswith(
        'TOO CLOSE: 2.6 m from tree_1')


def test_a_tilted_boxs_level_distance_from_the_takeoff_point():
    """A branch 3 m east, 2 m long, tilted 45 degrees: its near end 2.22 m off, level."""
    import raycast
    boxes = raycast.boxes_from([[3.0, 0.0, 6.0, 0.0, math.radians(45.0), 0.0, 2.0, 0.2, 0.2],
                                [0.0, -4.0, 6.0, 0.0, 0.0, math.pi / 2, 3.0, 1.0, 1.0],
                                [0.5, 0.0, 6.0, 0.0, 0.0, 0.0, 2.0, 2.0, 2.0]])
    d = evaluate.footprint_distance(boxes)
    near = 3.0 - math.cos(math.radians(45.0)) * 1.0 - math.sin(math.radians(45.0)) * 0.1
    assert d[0] == pytest.approx(near, abs=1e-6)
    assert d[1] == pytest.approx(2.5, abs=1e-6) and d[2] == 0.0


def test_debris_below_the_lip_is_noted_with_the_angle_it_needs():
    # Wet leaves 0.03 m thick, seen from 6 m out and 1.2 m above the lip: 11 deg
    # down, while their top shows only from atan(0.10 / 0.13) = 38 deg. Judged
    # clean, which is still wrong. 0.03 米厚的湿叶，从 11 度俯角看，要 38 度才露出外沿。
    g = {'name': 'south gutter', 'from': [10.5, -3.0], 'to': [10.5, 3.0], 'height': 5.3,
         'debris': [{'from': [10.5, 0.0], 'to': [10.5, 0.5], 'segment': 1, 'top': 0.03}]}
    pose = (4.5, 0.0, 5.3 + evaluate.LIP + 1.2, 0.0, 0.0, 0.0)
    note = evaluate.below_lip(g, 0.0, 6.0, pose)
    assert '11 deg down' in note and 'from 38' in note and 'hidden' in note
    # From 1 m out and 1.2 m above, 50 deg down: in view. 从 50 度俯角看得见。
    assert 'hidden' not in evaluate.below_lip(g, 0.0, 6.0, (9.5, 0.0, 6.63, 0.0, 0.0, 0.0))
    # Debris above the lip, or outside the stretch, is not noted. 高出外沿或不在范围内的不注明。
    g['debris'][0]['top'] = 0.2
    assert evaluate.below_lip(g, 0.0, 6.0, pose) == ''
    g['debris'][0]['top'] = 0.03
    assert evaluate.below_lip(g, 0.0, 2.0, pose) == ''


def test_partly_inspected_is_scored_as_a_no():
    # Seen from the side, nothing found: right where there is no debris, wrong
    # where there is. 从侧面看、没发现问题：没有杂物时算对，有杂物时算错。
    assert _score(_seg(1, -3.0, 3.0, said='partly'))[0]
    truth = json.loads(json.dumps(TRUTH))
    truth['gutters'][0]['debris'] = [{'from': [10.5, 0.0], 'to': [10.5, 0.5], 'segment': 1}]
    rows, _, _ = evaluate.evaluate({'flight_ok': True,
                                    'photos': [_seg(1, -3.0, 3.0, said='partly')]}, truth)
    assert not rows[0][4]


def test_one_in_ten_may_be_a_false_alarm_and_nothing_else_wrong():
    """Clean gutter said to need cleaning passes up to a tenth; debris missed never does."""
    truth = json.loads(json.dumps(TRUTH))
    gutter = truth['gutters'][0]
    gutter['from'], gutter['to'] = [10.5, -30.0], [10.5, 3.0]
    gutter['debris'] = [{'from': [10.5, 1.0], 'to': [10.5, 2.0], 'segment': 1}]

    def report(n, said):
        """Return n segments over the gutter, the last with the debris; said: segment -> answer."""
        ends = [-30.0 + 33.0 * k / n for k in range(n + 1)]
        photos = [_seg(k + 1, ends[k], ends[k + 1], said.get(k + 1, 'yes' if k == n - 1 else 'no'))
                  for k in range(n)]
        rows, problems, _ = evaluate.evaluate({'flight_ok': True, 'photos': photos}, truth)
        return evaluate.passes(rows, problems), sum(map(evaluate.false_alarm, rows))
    assert report(10, {}) == (True, 0)
    assert report(10, {2: 'yes'}) == (True, 1)
    assert report(10, {2: 'yes', 3: 'yes'}) == (False, 2)
    assert report(9, {2: 'yes'}) == (False, 1)          # a tenth of 9 is none
    # Any other wrong answer fails: debris missed, not shown well enough, set aside.
    for wrong in ({10: 'no'}, {10: 'partly'}, {2: 'unclear'}, {2: 'skipped'}):
        assert report(10, wrong) == (False, 0)


def test_the_result_names_false_alarms_and_passes_with_few(tmp_path, capsys):
    photos = [_seg(k + 1, -3.0 + 0.6 * k, -2.4 + 0.6 * k, 'yes' if k == 4 else 'no')
              for k in range(10)]
    paths = [str(tmp_path / n) for n in ('report.json', 'truth.json')]
    for path, what in zip(paths, ({'flight_ok': True, 'photos': photos}, TRUTH)):
        with open(path, 'w', encoding='utf-8') as f:
            json.dump(what, f)
    assert evaluate.main(paths) == 0
    out = capsys.readouterr().out
    assert 'FALSE ALARM' in out and 'WRONG' not in out
    assert out.splitlines()[-1] == ('9/10 reported segments right, 0 problem(s), '
                                    '1 false alarm(s) of 1 allowed')


def test_a_gimbal_photo_is_checked_with_the_gimbals_pitch(tmp_path):
    # The report's pose has the gimbal's pitch and roll appended: the true pose
    # gets them too, or the gutter, 72 deg below level, is far below the picture.
    # 报告的位姿后面有云台俯仰和横滚，真实位姿也要加上；否则向下 72 度的水槽远在画面下方。
    import math
    pose = (9.5, 0.0, 8.5, 0.0, 0.0, 0.0, math.radians(-72.0), 0.0)
    photo = _seg(1, -1.5, 1.5, t=100.0, columns=[0.0, 1920.0], rows=[300, 900],
                 pose=list(pose))
    path = tmp_path / 'truth_poses.jsonl'
    path.write_text(json.dumps({'t': 100.0, 'n': 9.5, 'e': 0.0, 'alt': 8.5, 'heading': 0.0,
                                'roll': 0.0, 'pitch': 0.0}) + '\n')
    rows, problems, note = evaluate.evaluate({'flight_ok': True, 'photos': [photo]}, TRUTH,
                                             evaluate.TruePoses(str(path)))
    assert rows[0][4] and rows[0][2].startswith('no') and 'checked with true poses' in note
    level = evaluate.seen(photo['extra'], TRUTH['gutters'], pose[:6])
    above = evaluate.seen(photo['extra'], TRUTH['gutters'], pose)
    assert not level and above and above[0][2] - above[0][1] > 3.0


def _piece(points, height=5.3):
    """Return a piece of roof edge as the drone reports it, cell by cell, not inspected."""
    return {'needs_attention': 'skipped', 'findings': 'not inspected: a piece of eave',
            'extra': {'gutter': 'eave pieces', 'segment': 1, 'from': list(points[0]),
                      'to': list(points[-1]), 'height': height,
                      'edge': [list(p) for p in points]}}


def test_a_piece_of_roof_edge_given_cell_by_cell_explains_what_it_lies_along():
    # The owner's scene (2026-12-11): pieces of eave not measured, reported by their
    # cells, which round a corner do not lie on one line.
    truth = _with_trees()
    hook = [(10.5 + 0.2 * k, -0.2) for k in range(4, 0, -1)] + \
        [(10.6, 0.2 * k) for k in range(0, 15)]                  # in from the side, then along
    rows, problems, _ = evaluate.evaluate(
        {'flight_ok': True, 'photos': [_seg(1, -3.0, 0.0), _piece(hook)]}, truth)
    assert problems == [] and [r[4] for r in rows] == [True, True]
    assert rows[1][2] == 'skip (the scene)'
    assert evaluate.along_edge(_piece(hook)['extra'], truth['gutters'])[0][1:] == \
        pytest.approx((2.7, 5.9))                                  # -0.3 .. 2.9 east of -3
    # Too little of the stretch: still not said.
    _, problems, _ = evaluate.evaluate(
        {'flight_ok': True, 'photos': [_seg(1, -3.0, 0.0), _piece(hook[:8])]}, truth)
    assert len(problems) == 1 and problems[0].startswith('UNEXPLAINED')
    # On no gutter, or a floor down: claimed where nothing is, wrong.
    away = [(12.0, 0.2 * k) for k in range(0, 15)]
    rows, _, _ = evaluate.evaluate(
        {'flight_ok': True, 'photos': [_seg(1, -3.0, 0.0), _seg(2, 0.0, 3.0, said='skipped'),
                                       _piece(away)]}, truth)
    assert rows[2][4] is False and 'not on any gutter' in rows[2][5]
    assert evaluate.along_edge(_piece(hook, height=2.5)['extra'], truth['gutters']) == []


def test_roof_not_seen_explains_the_gutter_under_its_cells_and_no_more():
    """A piece of roof no scan saw, told by its cells half a metre wide (ROOF)."""
    def unseen(cells):
        p = _piece(cells)
        p['extra'].update(gutter=evaluate.ROOF, cell=0.5)
        del p['extra']['height']                 # not seen: no height is known
        return p
    truth = _with_trees()
    block = [(n, 0.25 + 0.5 * k) for n in (10.75, 11.25, 11.75) for k in range(6)]
    rows, problems, _ = evaluate.evaluate(
        {'flight_ok': True, 'photos': [_seg(1, -3.0, 0.0), unseen(block)]}, truth)
    assert problems == [] and [r[4] for r in rows] == [True, True]
    assert evaluate.along_edge(unseen(block)['extra'], truth['gutters'])[0][1:] == \
        pytest.approx((3.0, 6.0))
    # It touches the gutter in two places: what lies between them was seen, and is not said.
    ends = [q for q in block if q[1] < 1.0 or q[1] > 2.0]
    assert [q[1:] for q in evaluate.along_edge(unseen(ends)['extra'], truth['gutters'])] == \
        [pytest.approx((3.0, 4.0)), pytest.approx((5.0, 6.0))]
    # Too little of the stretch behind the tree: still not said.
    _, problems, _ = evaluate.evaluate(
        {'flight_ok': True, 'photos': [_seg(1, -3.0, 0.0), unseen(block[:2])]}, truth)
    assert len(problems) == 1 and problems[0].startswith('UNEXPLAINED')
    # Over the middle of the roof no gutter hangs: nothing is claimed, nothing is wrong.
    inner = [(n, e) for n in (13.25, 13.75) for e in (0.25, 0.75)]
    rows, problems, _ = evaluate.evaluate(
        {'flight_ok': True, 'photos': [_seg(1, -3.0, 0.0), _seg(2, 0.0, 3.0), unseen(inner)]},
        truth)
    assert problems == [] and rows[2][2:5] == ('(no gutter there)', 'skipped', True)


def test_a_stretch_of_outline_not_measured_explains_the_gutter_there_and_claims_none():
    def named(north, east0, east1):
        p = _seg(1, east0, east1, said='skipped', gutter=evaluate.OUTLINE)
        p['extra']['from'][0] = p['extra']['to'][0] = north
        return p
    rows, problems, _ = evaluate.evaluate(
        {'flight_ok': True, 'photos': [_seg(1, -3.0, 0.0), named(10.4, 0.8, 3.0)]}, _with_trees())
    assert problems == [] and [r[4] for r in rows] == [True, True]
    # No gutter hangs on that edge (a gable's): it was said not measured, nothing claimed.
    rows, problems, _ = evaluate.evaluate(
        {'flight_ok': True, 'photos': [_seg(1, -3.0, 0.0), _seg(2, 0.0, 3.0, said='skipped'),
                                       named(15.0, 0.8, 3.0)]}, _with_trees())
    assert problems == [] and rows[2][2:5] == ('(no gutter there)', 'skipped', True)
    # Where the scene allows the photo, naming it excuses nothing.
    rows, problems, _ = evaluate.evaluate(
        {'flight_ok': True, 'photos': [_seg(1, -3.0, 0.0), named(10.4, 0.0, 3.0)]},
        _with_trees(expect_skip=False))
    assert [r[4] for r in rows] == [True, False] and problems[0].startswith('MISSED')


def test_a_segment_seen_only_from_above_is_excused_for_a_vehicle_without_a_gimbal():
    truth = _with_trees(expect_skip=False)
    truth['gutters'][0]['segments'][1]['expect_from'] = 'above'
    photos = [_seg(1, -3.0, 0.0),
              _seg(2, 0.0, 3.0, said='skipped', findings='not inspected: no viewpoint')]
    rows, _, _ = evaluate.evaluate({'flight_ok': True, 'photos': photos}, truth)
    assert [r[4] for r in rows] == [True, False]         # class A+D should have taken it
    rows, problems, _ = evaluate.evaluate({'flight_ok': True, 'photos': photos}, truth,
                                          gimbal=False)
    assert problems == [] and [r[4] for r in rows] == [True, True]


def test_a_flight_that_ends_away_from_where_it_took_off_is_a_problem():
    # Back down within PX4's drift of the takeoff point: fine.
    assert evaluate.not_back(_Poses((0.0, 0.0, 0.0), (10.0, 5.0, 8.0), (1.2, -0.8, 0.0))) == []
    # Down on a roof after a hold (the owner's scene, 2026-12-12).
    roof = evaluate.not_back(_Poses((0.0, 0.0, 0.0), (-16.1, -11.7, 7.4)))
    assert roof == ['NOT BACK: the flight ended at N -16.1 E -11.7, 19.9 m from where it took '
                    'off and 7.4 m above it (tolerance 2 m, 0.5 m)']
    assert evaluate.not_back(_Poses((0.0, 0.0, 0.0), (20.0, 0.0, 0.0)))     # on the ground
    assert evaluate.not_back(_Poses((0.0, 0.0, 0.0), (0.0, 0.0, 9.0)))      # still in the air
    assert evaluate.not_back(_Poses()) == []


def test_a_flight_off_the_owner_s_lot_is_a_problem():
    truth = dict(TRUTH, lot=[[-4.0, -5.5], [-4.0, 5.5], [30.0, 5.5], [30.0, -5.5]])
    assert evaluate.off_lot(truth, _Poses((0.0, 0.0, 5.0), (10.0, 5.9, 8.0))) == []  # within 0.5
    off = evaluate.off_lot(truth, _Poses((0.0, 0.0, 5.0), (10.0, 6.5, 8.0), (10.0, 6.2, 8.0)))
    assert off == ['OFF THE LOT: 1.0 m off it at N 10.0 E 6.5 alt 8.0 (tolerance 0.5 m)']
    assert evaluate.off_lot(truth, _Poses((10.0, 9.0, 0.1))) == []   # on the ground
    assert evaluate.off_lot(TRUTH, _Poses((10.0, 9.0, 5.0))) == []     # no lot given


def test_each_look_s_answer_is_checked_against_the_scene():
    """Building of what lies on one, and not of what does not; wrong either way is a problem."""
    truth = {'buildings': [{'footprints': [{'corners': [[8, 3], [8, 10], [14, 10], [14, 3]]}]}]}
    wall = [[n, 2.7, 5.0] for n in (9.0, 10.0, 11.0)]          # 0.3 m off: under the eave
    crown = [[n, 1.0, 6.0] for n in (9.0, 10.0)]
    found = [{'label': 'what was measured 1', 'at': [10.0, 2.7], 'area': 1.2, 'kind': 'building',
              'confidence': 'high', 'building': True, 'points': wall},
             {'label': 'what was measured 2', 'at': [9.5, 1.0], 'area': 0.8, 'kind': 'tree',
              'confidence': 'high', 'building': False, 'points': crown},
             {'label': 'what was measured 3', 'at': [10.0, 2.7], 'area': 1.2, 'kind': 'error',
              'confidence': '', 'building': False, 'points': wall}]
    lines, problems = evaluate.looks(found, truth)
    assert problems == []
    assert [line.rsplit(': ', 1)[1] for line in lines] == ['right', 'right', 'not answered']
    found[0].update(confidence='low', building=False)
    lines, _ = evaluate.looks(found, truth)
    assert lines[0].endswith('said building (low); on a building: right (not taken: low '
                             'confidence)')
    found[1].update(kind='building', building=True)
    found[0].update(kind='tree')
    _, problems = evaluate.looks(found, truth)
    assert problems == [
        'LOOK WRONG: what was measured 1 at N 10.0 E 2.7, 1.2 m^2: said tree (low); '
        'on a building',
        'LOOK WRONG: what was measured 2 at N 9.5 E 1.0, 0.8 m^2: said building (high); '
        "2 of 2 point(s) not a building's: a margin was narrowed by it"]


def test_a_tree_by_a_wall_is_not_the_wall_when_a_look_is_scored():
    """Branches within reach of the footprint, or above the roof, are a tree's, not the wall's."""
    truth = {'buildings': [{'footprints': [{'corners': [[8, 3], [8, 10], [14, 10], [14, 3]],
                                            'top': 6.0}]}],
             'obstacles': [{'name': 'tree_1', 'kind': 'deciduous', 'at': [10.0, 2.6],
                            'boxes': [[2.6, 10.0, 4.0, 0, 0, 0, 0.4, 0.4, 2.0]]}]}
    found = [{'label': 'what was measured 1', 'at': [10.0, 2.6], 'area': 0.6, 'kind': 'tree',
              'confidence': 'high', 'building': False,
              'points': [[10.0, 2.6, 5.0], [10.2, 2.6, 4.8]]},           # its crown's top
             {'label': 'what was measured 2', 'at': [12.0, 4.0], 'area': 0.6, 'kind': 'tree',
              'confidence': 'high', 'building': False,
              'points': [[12.0, 4.0, 7.5]]},                             # 1.5 m over the roof
             {'label': 'what was measured 3', 'at': [12.0, 3.0], 'area': 0.6, 'kind': 'building',
              'confidence': 'high', 'building': True,
              'points': [[12.0, 3.0, 5.0]]}]                             # the wall, 2 m on
    lines, problems = evaluate.looks(found, truth)
    assert problems == [] and all(line.endswith(': right') for line in lines)

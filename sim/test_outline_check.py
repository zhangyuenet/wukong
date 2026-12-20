# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
outline_check reads the truth, draws what a picture shows of it, and scores an outline.

Offline: no Gazebo and no model. Roofs are flat slabs of two triangles, so what a
picture shows of one is its eave rectangle, and an engine that answers with a given
outline stands in for a model.

    python3 -m pytest sim/test_outline_check.py      # with the workspace sourced
"""

import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import numpy as np  # noqa: E402
import outline_check as oc  # noqa: E402
from PIL import Image  # noqa: E402

CAMERA = (15.0, 0.0, 30.0)
HOUSE = [(20.0, 5.0), (20.0, -5.0), (10.0, -5.0), (10.0, 5.0)]         # (north, east)
NEIGHBOUR = [(20.0, -8.5), (20.0, -18.5), (10.0, -18.5), (10.0, -8.5)]


def slab(corners, height):
    """Two triangles (ENU) covering a rectangle of (north, east) corners at a height."""
    p = [(e, n, height) for n, e in corners]
    return np.array([[p[0], p[1], p[2]], [p[0], p[2], p[3]]], float)


def truth(target=HOUSE, others=(NEIGHBOUR,), eave=5.0):
    return oc.Truth([(list(target), eave)], [(list(o), eave) for o in others], eave + 2.5, [])


def seen(camera=CAMERA):
    t = truth()
    return oc.see(t, np.concatenate([slab(HOUSE, 5.0), slab(NEIGHBOUR, 5.0)]), camera)


def test_north_is_up_and_east_is_right():
    x, y = oc.project([(16.0, 1.0)], 5.0, CAMERA)[0]
    k = oc.focal() / 25.0
    assert x == oc.PIC_W / 2 + k and y == oc.PIC_H / 2 - k


def test_the_true_outline_scores_within_a_few_centimetres():
    s = oc.score(oc.project(HOUSE, 5.0, CAMERA), seen())
    assert s['ok'] and s['iou'] > 0.98 and s['edge_p95_m'] <= 0.05
    assert s['on_others'] == 0.0 and s['in_picture'] == 1.0


def test_an_outline_half_a_metre_off_is_measured_half_a_metre_off():
    moved = [(n, e + 0.5) for n, e in HOUSE]
    s = oc.score(oc.project(moved, 5.0, CAMERA), seen())
    assert 0.4 <= s['edge_max_m'] <= 0.6
    assert s['edge_m'] <= 0.5          # the north and south edges still lie on the truth


def test_an_outline_that_takes_the_neighbour_in_says_so():
    both = [(20.0, 5.0), (20.0, -18.5), (10.0, -18.5), (10.0, 5.0)]
    s = oc.score(oc.project(both, 5.0, CAMERA), seen())
    assert s['on_others'] > 0.35 and s['edge_max_m'] > 10.0


def test_a_roof_the_picture_cuts_is_scored_on_what_shows():
    low = (15.0, 4.0, 12.0)            # 7 m over the eave: the picture is 5.4 m tall there
    s = oc.score(oc.project(HOUSE, 5.0, low), seen(low))
    assert s['ok'] and s['in_picture'] < 0.6 and s['edge_p95_m'] <= 0.05


def test_fewer_than_three_corners_is_no_outline():
    assert not oc.score([(1, 1), (5, 5)], seen())['ok']
    assert not oc.score([], seen())['ok']


def test_a_higher_ridge_shows_further_out_than_its_eave():
    # A gable's ridge end is nearer the camera than the eave below it.
    gable = np.array([[(5.0, 20.0, 5.0), (5.0, 10.0, 5.0), (5.0, 15.0, 9.0)]])   # east wall
    s = oc.see(truth(), np.concatenate([slab(HOUSE, 5.0), gable]), CAMERA)
    flat = oc.see(truth(), slab(HOUSE, 5.0), CAMERA)
    assert s.target.sum() > flat.target.sum()
    mid = oc.PIC_H // 2
    assert s.target[mid].nonzero()[0].max() > flat.target[mid].nonzero()[0].max()


def write_truth(tmp_path, name, content):
    os.makedirs(tmp_path / name)
    with open(tmp_path / name / 'truth.json', 'w', encoding='utf-8') as f:
        json.dump(content, f)


def test_a_plain_house_is_read_from_the_old_truth(tmp_path):
    write_truth(tmp_path, 'plain', {'house': {
        'footprint_with_overhang': HOUSE, 'eave_height': 2.7, 'ridge_height': 5.3}})
    t = oc.load_truth('plain', str(tmp_path))
    assert t.target == [(HOUSE, 2.7)] and t.others == [] and t.top == 5.3
    assert oc.centre(t) == (15.0, 0.0)


def test_one_home_of_a_row_is_its_row_between_its_ends(tmp_path):
    units = [{'unit': k + 1, 'from': [16.0, -13.0 + 6.5 * k], 'to': [16.0, -6.5 + 6.5 * k],
              'target': k == 3} for k in range(4)]
    row = [[21.5, 13.5], [21.5, -13.5], [10.5, -13.5], [10.5, 13.5]]
    write_truth(tmp_path, 'row', {'buildings': [
        {'name': 'row', 'kind': 'row', 'target': True, 'height': 8.5, 'units': units,
         'footprints': [{'block': 'row', 'corners': row, 'eave_height': 5.3}]},
        {'name': 'n', 'kind': 'house', 'target': False, 'height': 5.0,
         'footprints': [{'block': 'n', 'corners': NEIGHBOUR, 'eave_height': 2.7}]}]})
    t = oc.load_truth('row', str(tmp_path))
    east = [e for _, e in t.target[0][0]]
    north = [n for n, _ in t.target[0][0]]
    # The last home runs on to the roof's end, past its wall.
    assert (min(east), max(east)) == (6.5, 13.5) and (min(north), max(north)) == (10.5, 21.5)
    assert len(t.others) == 4 and t.whole is not None and t.top == 8.5
    s = oc.see(t, slab([tuple(c) for c in row], 5.3), (16.0, 10.0, 30.0))
    whole = oc.project([tuple(c) for c in row], 5.3, (16.0, 10.0, 30.0))
    cut = oc.score(oc.project(t.target[0][0], 5.3, (16.0, 10.0, 30.0)), s)
    assert cut['iou'] > 0.97 and cut['on_others'] == 0.0
    assert oc.score(whole, s)['on_others'] > 0.5


def test_the_picture_sent_has_its_centre_marked(tmp_path):
    photo = str(tmp_path / 'photo.jpg')
    Image.new('RGB', (oc.PHOTO_W, oc.PHOTO_H), (200, 200, 200)).save(photo)
    plain = Image.open(oc.mark(photo, str(tmp_path / 'plain.jpg'), grid=False))
    grid = Image.open(oc.mark(photo, str(tmp_path / 'grid.jpg'), grid=True))
    assert plain.size == grid.size == (oc.PIC_W, oc.PIC_H)
    r, g, b = plain.getpixel((oc.PIC_W // 2, oc.PIC_H // 2))
    assert r > 200 and g < 80 and b < 80
    assert np.asarray(grid)[150, 100, 2] < np.asarray(plain)[150, 100, 2] - 15   # a yellow line


class Draws:
    """An engine that answers every picture with one outline."""

    name, model = 'draws', 'one-outline'

    def __init__(self, outline):
        self.outline = outline
        self.asked = []

    def ask(self, system, parts, schema, effort='medium', max_tokens=16000):
        self.asked.append(parts[1].text)
        return schema(target=[{'x': x, 'y': y} for x, y in self.outline], cut_by_picture=False,
                      hidden=[], others=[], trees=[], top_height_m=8.0, kind='detached',
                      note='x')


def test_a_photo_is_marked_asked_about_and_scored(tmp_path):
    write_truth(tmp_path, 'one', {'house': {
        'footprint_with_overhang': HOUSE, 'eave_height': 5.0, 'ridge_height': 7.5}})
    t = oc.load_truth('one', str(tmp_path))
    photo = str(tmp_path / 'photo.jpg')
    Image.new('RGB', (oc.PHOTO_W, oc.PHOTO_H), (200, 200, 200)).save(photo)
    view = oc.VIEWS[1]
    engine = Draws(oc.project(HOUSE, 5.0, oc.camera_at(t, view)))
    marked = oc.mark(photo, str(tmp_path / 'one_h30_marked.jpg'), view.grid)
    row = oc.measure('one', view, marked, t, slab(HOUSE, 5.0), engine, str(tmp_path), 'low',
                     site='detached')
    assert row['ok'] and row['edge_p95_m'] <= 0.05 and row['top_error_m'] == 0.5
    assert 'a detached house' in engine.asked[0] and 'yellow grid' in engine.asked[0]
    assert os.path.exists(tmp_path / 'one_h30_scored.jpg')
    assert any('h30' in line for line in oc.summary([row], 0.5))


def test_a_scene_that_is_there_is_not_generated_again(tmp_path):
    write_truth(tmp_path, 'there', {'house': {}})
    for name in ('map.yaml', 'wukong_there.sdf'):
        open(tmp_path / 'there' / name, 'w').close()
    oc.prepare('there', str(tmp_path))       # runs nothing: no scenario file has this name
    try:
        oc.prepare('not_a_scene', str(tmp_path))
    except FileNotFoundError as e:
        assert 'not_a_scene' in str(e)
    else:
        raise AssertionError('a scene with no scenario file was prepared')


def test_a_missing_scene_is_generated_from_its_scenario(tmp_path):
    oc.prepare('basic', str(tmp_path))
    t = oc.load_truth('basic', str(tmp_path))
    assert len(t.target) == 1 and os.path.exists(tmp_path / 'basic' / 'wukong_basic.sdf')


def test_a_flight_s_outline_is_scored_by_the_believed_pose_and_by_the_true_one(tmp_path):
    """The mark alone by the true pose; with the drone's pose error by the believed one."""
    from wukong_mission import outline
    from wukong_perception.geometry import photo_project
    truth = oc.Truth([(HOUSE, 3.0)], [(NEIGHBOUR, 3.0)], 3.0, [])
    tris = np.concatenate([slab(HOUSE, 3.0), slab(NEIGHBOUR, 3.0)])
    true = (15.0, 0.0, 30.0, math.radians(20.0), 0.0, 0.0)          # where the photo was taken
    down = (math.radians(-90.0), 0.0)
    pts = np.array([(n, e, 3.0) for n, e in HOUSE])
    px = photo_project(pts, true + down)[:, :2] * (outline.PIC_W / 1920)
    believed = (15.5, 0.0, 30.0, math.radians(20.0), 0.0, 0.0) + down   # half a metre north

    class Poses:
        def at(self, t):
            return true if t == 100.0 else None

    marks = [{'photo': 'a.jpg', 'pose': list(believed), 'taken': 100.0,
              'answer': {'target': [{'x': float(x), 'y': float(y)} for x, y in px],
                         'cut_by_picture': False}}]
    row = oc.score_flight(marks, truth, tris, Poses())[0]
    assert row['pose_error'] == [0.5, 0.0, 0.0, 0.0]
    assert row['true_pose']['edge_p95_m'] <= 0.05 and row['true_pose']['iou'] > 0.98
    assert 0.4 <= row['as_flown']['edge_max_m'] <= 0.6
    assert row['as_flown']['in_picture'] == 1.0
    # Without true poses only the believed pose is scored.
    alone = oc.score_flight(marks, truth, tris)[0]
    assert 'true_pose' not in alone and alone['as_flown'] == row['as_flown']


def test_an_outline_on_the_map_is_measured_against_the_roofs_in_plan():
    """As a map has it: no perspective, metres, both ways."""
    t = oc.Truth([(HOUSE, 3.0)], [], 3.0, [])
    tris = slab(HOUSE, 3.0)
    same = oc.score_plan(HOUSE, t, tris)
    assert same['ok'] and same['edge_max_m'] <= 0.1 and same['iou'] > 0.98
    # A metre out, east and west.
    wider = oc.score_plan([(n, e * 1.2) for n, e in HOUSE], t, tris)
    assert 0.9 <= wider['edge_max_m'] <= 1.1 and wider['edge_m'] < 0.5
    assert not oc.score_plan(HOUSE[:2], t, tris)['ok']


def test_the_roof_in_plan_is_the_scene_s_not_the_footprint_s():
    """A shed roof's footprint in the truth is half a metre longer than the roof."""
    long = [(n + math.copysign(0.5, n - 15.0), e) for n, e in HOUSE]
    t = oc.Truth([(long, 3.0)], [], 3.0, [])
    assert oc.score_plan(HOUSE, t, slab(HOUSE, 3.0))['edge_max_m'] <= 0.1


def test_one_home_of_a_row_is_measured_within_its_part_of_the_row():
    row = [(20.0, 15.0), (20.0, -15.0), (10.0, -15.0), (10.0, 15.0)]
    t = oc.Truth([(HOUSE, 3.0)], [], 3.0, [], [(row, 3.0)])
    assert oc.score_plan(HOUSE, t, slab(row, 3.0))['edge_max_m'] <= 0.1
    assert oc.score_plan(row, t, slab(row, 3.0))['edge_max_m'] > 9.0


def test_a_low_roof_placed_on_a_higher_level_is_right_again_once_it_has_its_height():
    """The mark is right in the picture; on the map the low roof lies too near the camera."""
    from wukong_mission import outline
    from wukong_perception.geometry import photo_project
    t = oc.Truth([(HOUSE, 3.0)], [], 3.0, [])
    tris = slab(HOUSE, 3.0)
    pose = (5.0, 0.0, 30.0, 0.0, 0.0, 0.0, math.radians(-90.0), 0.0)   # 10 m south of its middle
    px = photo_project(np.array([(n, e, 3.0) for n, e in HOUSE]), pose)[:, :2] * (oc.PIC_W / 1920)
    answer = {'target': [{'x': float(x), 'y': float(y)} for x, y in px]}
    m = outline.place('a.jpg', pose, 1.0, answer, 8.0)               # placed 5 m too high
    far = max(m.outline)[0]
    assert far < max(n for n, _ in HOUSE) - 1.5                       # nearer, not further out
    row = oc.score_flight([m.as_dict()], t, tris)[0]
    assert row['as_flown']['edge_p95_m'] <= 0.05
    assert row['placed']['edge_max_m'] > 1.5 and row['placed_at_m'] == 8.0
    assert not row['measured']['ok']                                  # no corner has a height
    m.corners = [outline.Corner(n, e, 3.1 if k else 4.0, k != 1)
                 for k, (n, e) in enumerate(HOUSE)]
    row = oc.score_flight([m.as_dict()], t, tris)[0]['measured']
    assert row['edge_max_m'] <= 0.1 and (row['seen'], row['corners']) == (3, 4)
    assert row['height_errors_m'] == [1.0, 0.1, 0.1]                  # of those measured


def test_a_flight_whose_outline_got_no_heights_does_not_pass(tmp_path, monkeypatch, capsys):
    """A good mark is not enough; a flight from before there were heights is as it was."""
    import raycast
    from wukong_mission import outline
    from wukong_perception.geometry import photo_project
    tris = slab(HOUSE, 3.0)
    monkeypatch.setattr(oc, 'prepare', lambda scene: None)
    monkeypatch.setattr(oc, 'load_truth', lambda scene: oc.Truth([(HOUSE, 3.0)], [], 3.0, []))
    monkeypatch.setattr(raycast, 'load_triangles', lambda path: tris)
    pose = (15.0, 0.0, 30.0, 0.0, 0.0, 0.0, math.radians(-90.0), 0.0)
    px = photo_project(np.array([(n, e, 3.0) for n, e in HOUSE]), pose)[:, :2] * (oc.PIC_W / 1920)
    answer = {'target': [{'x': float(x), 'y': float(y)} for x, y in px]}
    m = outline.place('a.jpg', pose, 1.0, answer, 3.0)

    def flown(*marks):
        (tmp_path / 'outline.json').write_text(json.dumps(marks))
        code = oc.flight(str(tmp_path), 'house')
        return code, capsys.readouterr().out
    empty = m.as_dict()
    assert empty['corners'] == []
    code, said = flown(empty)
    assert code == 1 and 'no corner was given a height by depth' in said
    code, said = flown({k: v for k, v in empty.items() if k != 'corners'})
    assert code == 0 and 'by depth' not in said
    m.corners = [outline.Corner(n, e, 3.0, True) for n, e in HOUSE]
    # Only the last outline is measured: an earlier one without heights is no failure.
    code, said = flown(empty, m.as_dict())
    assert code == 0 and 'no corner' not in said


def test_a_mask_is_traced_by_its_corners():
    m = np.zeros((60, 80), bool)
    m[10:40, 20:70] = True
    m[25:40, 45:70] = False                        # an ell
    m[50:53, 5:9] = True                           # a smaller piece beside it
    found = oc.trace(m)
    ell = [(20, 10), (70, 10), (70, 25), (45, 25), (45, 40), (20, 40)]
    assert sorted(found) == sorted((float(x), float(y)) for x, y in ell)
    assert oc.trace(np.zeros((5, 5), bool)) == []


def test_a_faultless_answer_is_placed_on_the_truth_s_roofs():
    """Offline it stands in for the model: the roofs it marks come back where they are."""
    from wukong_mission import outline
    pose = (16.0, -5.0, 30.0, 0.1, 0.0, 0.0, math.radians(-90.0), 0.0)
    t = truth()
    a = oc.perfect_answer(t, pose)
    assert not a['cut_by_picture'] and a['kind'] == 'detached' and len(a['others']) == 1
    m = outline.place('a.jpg', pose, 1.0, a, 5.0)
    for found, true in ((m.outline, HOUSE), (m.beside('others')[0], NEIGHBOUR)):
        for c in true:
            assert min(math.dist(c, p) for p in found) < 0.1
    assert m.whole and len(m.outline) == 4
    off = oc.perfect_answer(t, (30.0,) + pose[1:])
    assert off['cut_by_picture'] and off['target']

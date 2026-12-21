# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""House-kind judgement: the ruler, its readings, and which side faces the drone."""

import json
import math
import os

from fake_engine import FakeEngine
import numpy as np
from PIL import Image
import pytest
from wukong_mission.classify import (_ClassifyHouse, annotate, from_answer, front_of,
                                     HouseKind, in_photo, LOOK_PROMPT, ModelClassifier,
                                     on_buildings, outline, TruthClassifier, WhatIsIt)
from wukong_perception.heightmap import Rectangle


def test_front_is_the_side_facing_the_viewer_left_to_right():
    rect = Rectangle((16.0, 0.0), 30.0, 10.0, 90.0)          # a row east-west, 16 m north
    a, b = front_of(rect, (0.0, 0.0))
    assert a[0] == pytest.approx(11.0) and b[0] == pytest.approx(11.0)    # the south side
    assert a[1] < b[1]                       # looking north: west (left) first


def test_ruler_readings_become_ground_positions():
    front = ((11.0, -15.0), (11.0, 15.0))
    ans = HouseKind(kind='townhouse_row', storeys=2, garage='none', units=5, unit_from_m=12.0,
                    unit_to_m=18.5, end_unit=False, confidence='high', notes='')
    c = from_answer(ans, front)
    assert c.unit == ((11.0, -3.0), (11.0, 3.5))
    det = from_answer(HouseKind(kind='detached', storeys=2, garage='attached',
                                confidence='high', notes=''), front)
    assert det.unit is None and det.kind == 'detached'


def test_too_narrow_unit_is_ignored():
    ans = HouseKind(kind='townhouse_row', storeys=2, garage='none', unit_from_m=3.0,
                    unit_to_m=4.0, confidence='low', notes='')
    assert from_answer(ans, ((0, 0), (0, 20))).unit is None


def test_annotate_draws_on_the_photo(tmp_path):
    photo = tmp_path / 'p.jpg'
    Image.new('RGB', (1920, 1080), (128, 128, 128)).save(photo)
    out = tmp_path / 'ruler.jpg'
    # Drone at 6 m facing north; a 12 m front 11 m away, ruler at 2.5 m.
    pose = (0.0, 0.0, 6.0, 0.0, 0.0, 0.0)
    got = annotate(str(photo), ((11.0, -6.0), (11.0, 6.0)), 2.5, pose, str(out))
    assert got == str(out)
    img = Image.open(out)
    assert img.getpixel((960, 50))[0] > 200            # the red line of sight
    yellow = sum(1 for x in range(0, 1920, 4)
                 for y in range(540, 1080, 4) if img.getpixel((x, y))[2] < 80
                 and img.getpixel((x, y))[0] > 200 and img.getpixel((x, y))[1] > 180)
    assert yellow > 50                                  # the ruler, below the horizon


def test_offline_truth_of_an_m2_scenario_is_a_single_storey_house(tmp_path):
    """An M2 scenario's truth has one house, no buildings list: still judged, as detached."""
    (tmp_path / 'truth.json').write_text(json.dumps({'house': {'center': [15.0, 0.0]},
                                                     'gutters': []}))
    c = TruthClassifier.beside(str(tmp_path / 'map.yaml'))
    assert c is not None
    answer = c.classify_house([('', (0.0, 0.0, 6.0, 0.0, 0.0, 0.0))], 0, ((0, 0), (1, 0)), 1.0,
                              '')
    assert (answer.kind, answer.storeys, answer.confidence) == ('detached', 1, 'high')
    assert TruthClassifier.beside(str(tmp_path / 'nowhere' / 'map.yaml')) is None


def test_a_recorded_answer_is_given_again_on_this_flight_s_ruler(tmp_path):
    from wukong_mission.classify import RecordedClassifier
    ans = HouseKind(kind='townhouse_row', storeys=2, garage='not_visible', unit_from_m=-1.5,
                    unit_to_m=4.5, end_unit=False, confidence='medium', notes='as recorded')
    (tmp_path / 'answer.json').write_text(ans.model_dump_json())
    photo = tmp_path / 'p.jpg'
    Image.new('RGB', (1920, 1080), (128, 128, 128)).save(photo)
    c = RecordedClassifier(str(tmp_path / 'answer.json')).classify_house(
        [(str(photo), (0.0, 0.0, 6.0, 0.0, 0.0, 0.0))], 0, ((11.0, -6.0), (11.0, 6.0)), 2.5,
        str(tmp_path))
    assert (tmp_path / 'house_overview_ruler.jpg').exists()      # the photo is still marked
    assert c.unit == ((11.0, -7.5), (11.0, -1.5)) and c.end_unit is False
    assert c.notes == 'as recorded' and c.source == 'model'


def test_photos_turned_aside_get_the_ruler_and_no_line_of_sight(tmp_path):
    """Left, straight, right: the same ruler where it falls; the red line only straight on."""
    asked = {}

    class _Asked(_ClassifyHouse):
        def classify(self, annotated, aim=0):
            asked['paths'], asked['aim'] = list(annotated), aim
            return HouseKind(kind='detached', storeys=2, garage='attached', confidence='high',
                             notes='three photos')
    photo = tmp_path / 'p.jpg'
    Image.new('RGB', (1920, 1080), (128, 128, 128)).save(photo)
    front = ((11.0, -6.0), (11.0, 6.0))
    poses = [(0.0, 0.0, 6.0, math.radians(a), 0.0, 0.0) for a in (-45.0, 0.0, 45.0)]
    c = _Asked().classify_house([(str(photo), p) for p in poses], 1, front, 2.5, str(tmp_path))
    assert c.kind == 'detached' and asked['aim'] == 1
    assert [os.path.basename(p) for p in asked['paths']] == [
        'house_overview_ruler_left.jpg', 'house_overview_ruler.jpg',
        'house_overview_ruler_right.jpg']
    left = Image.open(tmp_path / 'house_overview_ruler_left.jpg')
    assert left.getpixel((960, 50))[0] < 200                     # no red line turned aside
    assert Image.open(tmp_path / 'house_overview_ruler.jpg').getpixel((960, 50))[0] > 200
    # One turned so far that the ruler is out of it goes as taken.
    poses[2] = (0.0, 0.0, 6.0, math.radians(120.0), 0.0, 0.0)
    _Asked().classify_house([(str(photo), p) for p in poses], 1, front, 2.5, str(tmp_path))
    assert asked['paths'][2] == str(photo)


def _wall(e=4.0):
    """Tops of a wall 6 m long, 5 m high, running north-south e metres east of the drone."""
    n = np.arange(8.0, 14.0, 0.2)
    return np.column_stack([n, np.full(n.size, e), np.full(n.size, 5.0)])


def test_what_was_measured_is_outlined_on_a_gimbal_photo(tmp_path):
    """
    The points as dots in an outline, where the gimbal camera saw them; or nothing.

    The drone at 10 m facing north, the gimbal 30 deg down: the wall, 8 to 14 m ahead
    and 5 m lower, lies in the lower middle of the picture. Turned away from it, the
    photo does not show it.
    """
    photo = tmp_path / 'p.jpg'
    Image.new('RGB', (1920, 1080), (128, 128, 128)).save(photo)
    pose = (0.0, 0.0, 10.0, 0.0, 0.0, 0.0, math.radians(-30.0), 0.0)
    out = tmp_path / 'outlined.jpg'
    assert outline(str(photo), _wall(), pose, str(out)) == str(out)
    img = Image.open(out)
    magenta = [(x, y) for x in range(0, 1920, 4) for y in range(0, 1080, 4)
               if img.getpixel((x, y))[1] < 80 and min(img.getpixel((x, y))[::2]) > 200]
    assert len(magenta) > 50
    assert 960 < np.mean([x for x, _ in magenta]) < 1500        # to the right of the middle
    away = (0.0, 0.0, 10.0, math.pi, 0.0, 0.0, math.radians(-30.0), 0.0)
    assert outline(str(photo), _wall(), away, str(tmp_path / 'away.jpg')) is None


def test_which_points_a_photo_shows():
    """In the picture and in front of the camera; the camera's own size when none is given."""
    pose = (0.0, 0.0, 10.0, 0.0, 0.0, 0.0, math.radians(-30.0), 0.0)
    assert in_photo(_wall(), pose).all()
    assert not in_photo(_wall(), (0.0, 0.0, 10.0, math.pi, 0.0, 0.0, math.radians(-30.0),
                                  0.0)).any()                  # behind it
    half = (0.0, 0.0, 10.0, math.radians(85.0), 0.0, 0.0, math.radians(-30.0), 0.0)
    shown = in_photo(_wall(e=12.0), half)
    assert 0 < shown.sum() < len(shown)                       # its far end out of the side
    assert in_photo(_wall(), pose, (10.0, 10.0)).sum() == 0   # a tiny picture
    assert in_photo(np.zeros((0, 3)), pose).shape == (0,)


def test_the_model_is_asked_what_the_outline_holds(tmp_path):
    photo = tmp_path / 'p.jpg'
    Image.new('RGB', (1920, 1080), (128, 128, 128)).save(photo)
    pose = (0.0, 0.0, 10.0, 0.0, 0.0, 0.0, math.radians(-30.0), 0.0)
    engine = FakeEngine(WhatIsIt(kind='building', confidence='high', notes='a wall'))
    out = str(tmp_path / 'look_01_outlined.jpg')
    a = ModelClassifier(engine).what_is_it((str(photo), pose), _wall(), out)
    assert a.kind == 'building' and os.path.isfile(out)
    asked = engine.asked[0]
    assert asked['system'] == LOOK_PROMPT and asked['schema'] is WhatIsIt
    assert len(engine.images()) == 1 and 'outlined' in engine.texts()
    away = (0.0, 0.0, 10.0, math.pi, 0.0, 0.0, math.radians(-30.0), 0.0)
    with pytest.raises(ValueError):
        ModelClassifier(FakeEngine()).what_is_it((str(photo), away), _wall(), out)


def test_offline_the_truth_says_a_building_only_of_what_lies_on_one():
    truth = {'buildings': [{'footprints': [{'corners': [[8, 3], [8, 10], [14, 10], [14, 3]]}]}]}
    t = TruthClassifier(truth)
    assert t.what_is_it(('', ()), _wall(e=4.0), '').kind == 'building'
    assert t.what_is_it(('', ()), _wall(e=2.6), '').kind == 'building'    # 0.4 m off: an eave
    assert t.what_is_it(('', ()), _wall(e=2.0), '').kind == 'tree'
    half = np.vstack([_wall(e=4.0), _wall(e=1.0)])
    assert t.what_is_it(('', ()), half, '').kind == 'tree'


def test_offline_the_truth_tells_a_tree_by_a_wall_or_over_a_roof_from_the_wall():
    """
    Near a footprint is not enough: above its top, or near a tree's branch, is not a building's.

    The tree stands by the wall's middle, its crown 3 to 5 m up (a box, as the truth keeps
    them: x east, y north); the roof's top is 6 m.
    """
    truth = {'buildings': [{'footprints': [{'corners': [[8, 3], [8, 10], [14, 10], [14, 3]],
                                            'top': 6.0}]}],
             'obstacles': [{'name': 'tree_1', 'kind': 'deciduous', 'at': [11.0, 3.6],
                            'boxes': [[3.6, 11.0, 4.0, 0, 0, 0, 1.0, 1.0, 2.0]]}]}
    pts = np.array([[9.0, 4.0, 5.0],        # the wall's top, away from the tree: a building's
                    [11.0, 3.6, 5.0],       # the crown's top, inside the footprint's reach
                    [11.0, 2.9, 4.0],       # 0.2 m from the crown's side
                    [9.0, 4.0, 6.6],        # 0.6 m over the roof's top
                    [9.0, 4.0, 6.4]])       # 0.4 m over it: what the roof's edge measures
    assert on_buildings(pts, truth).tolist() == [True, False, False, False, True]
    t = TruthClassifier(truth)
    assert t.what_is_it(('', ()), pts[[0, 4]], '').kind == 'building'
    assert t.what_is_it(('', ()), pts[:2], '').kind == 'tree'
    assert on_buildings(np.zeros((0, 3)), truth).shape == (0,)


def test_offline_the_truth_marks_the_target_from_above_where_it_stands():
    """An offline flight has its outline too: the truth's roofs, as a faultless model's."""
    from wukong_mission import outline
    house = [[12.0, -6.0], [12.0, 6.0], [22.0, 6.0], [22.0, -6.0]]
    other = [[12.0, -20.0], [12.0, -9.0], [22.0, -9.0], [22.0, -20.0]]
    truth = {'buildings': [
        {'target': True, 'kind': 'detached', 'height': 7.5,
         'footprints': [{'corners': house, 'eave_height': 5.0}]},
        {'target': False, 'kind': 'detached', 'height': 7.5,
         'footprints': [{'corners': other, 'eave_height': 5.0}]}]}
    pose = (16.0, -5.0, 30.0, 0.1, 0.0, 0.0, math.radians(-90.0), 0.0)
    t = TruthClassifier(truth)
    assert hasattr(t, 'mark_target')             # what HouseTask asks before the climb
    a = t.mark_target(('a.jpg', pose), '', 0.0, 1.2)
    assert a['kind'] == 'detached' and not a['cut_by_picture'] and len(a['others']) == 1
    m = outline.place('a.jpg', pose, 1.0, a, 5.0)
    for c in house:
        assert min(math.dist(c, p) for p in m.outline) < 0.1

# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""The target's outline from a photo straight down: marking, asking, placing."""

import math

import numpy as np
import pytest
from wukong_mission import outline
from wukong_perception.geometry import photo_project

POSE = (3.0, -2.0, 30.0, 0.7, 0.02, -0.03, math.radians(-90.0), 0.0)
ROOF = [(10.0, 5.0, 3.0), (10.0, -9.0, 3.0), (-2.0, -9.0, 3.0), (-2.0, 5.0, 3.0)]


def _pixels(points, pose=POSE):
    return photo_project(np.array(points), pose)[:, :2] * (outline.PIC_W / 1920)


def test_pixels_are_placed_where_the_photo_shows_them():
    """to_ground is the inverse of the photo's projection, for points on that level."""
    back = outline.to_ground(_pixels(ROOF), POSE, 3.0)
    assert np.allclose(back, np.array(ROOF)[:, :2], atol=1e-6)
    # Straight down, the picture's centre is below the lens, a few centimetres ahead of
    # the vehicle's position (the gimbal's place on the body).
    below = outline.to_ground([(outline.PIC_W / 2, outline.PIC_H / 2)], POSE, 0.0)[0]
    assert math.hypot(below[0] - 3.0, below[1] + 2.0) < 0.1


def test_a_camera_that_does_not_look_down_places_nothing():
    level = POSE[:6] + (0.0, 0.0)
    assert np.isnan(outline.to_ground([(100.0, 100.0)], level, 0.0)).all()
    corners = [{'x': 1, 'y': 1}, {'x': 9, 'y': 1}, {'x': 9, 'y': 9}]
    m = outline.place('a.jpg', level, 1.0, {'target': corners}, 0.0)
    assert not m.ok and 'look down' in m.why


def test_an_answer_is_placed_with_its_middle_and_how_far_off_it_lies():
    px = _pixels(ROOF)
    answer = {'target': [{'x': float(x), 'y': float(y)} for x, y in px]}
    m = outline.place('a.jpg', POSE, 12.5, answer, 3.0)
    assert m.ok and m.middle() == pytest.approx((4.0, -2.0), abs=1e-6)
    assert m.off_centre() == pytest.approx(1.0, abs=0.1)
    d = m.as_dict()
    assert d['taken'] == 12.5 and d['picture'] == [outline.PIC_W, outline.PIC_H]
    assert d['outline'][0] == [10.0, 5.0] and d['height'] == 3.0
    few = outline.place('a.jpg', POSE, 1.0, {'target': answer['target'][:2]}, 3.0)
    assert not few.ok and 'three corners' in few.why


@pytest.mark.parametrize('heading, said', [
    (0.0, 'North is up.'), (math.radians(-2.0), 'North is up.'),
    (math.radians(90.0), 'faces east (90 degrees'),
    (math.radians(-45.0), 'faces north-west (315 degrees'),
])
def test_the_question_says_which_way_the_picture_s_top_faces(heading, said):
    assert said in outline.up_note(heading)


def test_the_question_carries_the_height_the_lens_the_grid_and_the_owner_s_word(tmp_path):
    from PIL import Image
    photo = str(tmp_path / 'p.jpg')
    Image.new('RGB', (1920, 1080), (90, 120, 90)).save(photo)
    marked = outline.mark(photo, str(tmp_path / 'm.jpg'))
    assert Image.open(marked).size == (outline.PIC_W, outline.PIC_H)

    class Engine:
        def ask(self, system, parts, schema, effort='medium'):
            self.text = parts[-1].text
            return schema(target=[], cut_by_picture=False, hidden=[], others=[], trees=[],
                          top_height_m=5.0, kind='detached', note='')

    e = Engine()
    out = outline.ask(e, marked, 29.6, 69.0, outline.up_note(math.pi / 2), site='detached')
    assert '30 m above the ground' in e.text and '69 degrees across' in e.text
    assert 'faces east' in e.text and 'yellow grid' in e.text
    # The owner's word, with what it means for the mark.
    assert 'The owner says the home is a detached house: it shares no wall or roof' in e.text
    assert "every roof that touches the home's roof is part of the home" in e.text
    assert out['kind'] == 'detached' and 'seconds' in out

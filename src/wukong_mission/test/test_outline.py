# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""The target's outline from a photo straight down: marking, asking, placing."""

import math

import numpy as np
import pytest
from wukong_mission import outline
from wukong_perception.geometry import photo_project
from wukong_perception.heightmap import HeightMap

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


# A house two levels high: the main roof at 5.5 m, a wing at 2.6 m on its east side. The
# outline as a picture from above shows it: where the wing meets the main roof, its
# edges end at the main roof's eave.
MAIN, WING = (10.0, 20.0, -6.0, 6.0), (12.0, 18.0, 6.0, 11.0)      # north from, to; east
TWO_LEVELS = [(20.0, -6.0, 5.5), (20.0, 6.0, 5.5), (18.0, 6.0, 5.5), (18.0, 11.0, 2.6),
              (12.0, 11.0, 2.6), (12.0, 6.0, 5.5), (10.0, 6.0, 5.5), (10.0, -6.0, 5.5)]
OVER = (15.0, 1.0, 30.0, 0.1, 0.0, 0.0, math.radians(-90.0), 0.0)


def _inside(n, e, box, grow=0.0):
    return ((n > box[0] - grow) & (n < box[1] + grow) & (e > box[2] - grow) & (e < box[3] + grow))


def _measured(wing=True, ground=True, ground_level=0.0):
    """Return the height map of that house's scans; without the wing or the ground if not seen."""
    n, e = (v.ravel() for v in np.meshgrid(np.arange(4.0, 26.0, 0.1), np.arange(-12.0, 17.0, 0.1),
                                           indexing='ij'))
    main, low = _inside(n, e, MAIN), _inside(n, e, WING)
    z = np.where(main, 5.5, np.where(low, 2.6, 0.0))
    keep = main | (low if wing else False) | (~main & ~low if ground else False)
    return HeightMap.from_points(np.column_stack([n, e, z + ground_level])[keep],
                                 ground_level=ground_level)


def _mark(points=TWO_LEVELS, level=6.2, pose=OVER):
    answer = {'target': [{'x': float(x), 'y': float(y)} for x, y in _pixels(points, pose)]}
    return outline.place('a.jpg', pose, 1.0, answer, level)


def _near(corners, n, e, h, by=0.3):
    return [c for c in corners if math.hypot(c.north - n, c.east - e) <= by
            and abs(c.height - h) <= 0.1]


@pytest.mark.parametrize('turn', [1, -1])
def test_each_corner_comes_to_lie_at_the_height_of_the_roof_there(turn):
    """Whichever way round the model drew it; a low roof's corner moves out to its eave."""
    m = _mark(TWO_LEVELS[::turn])
    flat = np.array(m.outline)
    assert np.hypot(*(flat - (18.0, 11.0)).T).min() > 1.0        # on one level, too near
    corners = outline.measure(m, _measured())
    assert all(c.seen for c in corners)
    for n, e, h in TWO_LEVELS:
        assert _near(corners, n, e, h), (n, e, h)
    # Where the wing meets the main roof the outline steps down: a corner on each level.
    step = [c for c in corners if math.hypot(c.north - 18.0, c.east - 6.0) < 1.0]
    assert sorted(round(c.height, 1) for c in step) == [2.6, 5.5]
    assert len(corners) == len(TWO_LEVELS) + 2


def test_heights_are_above_the_takeoff_point_where_the_ground_is_not_level_with_it():
    low = [(n, e, h - 0.7) for n, e, h in TWO_LEVELS]
    corners = outline.measure(_mark(low), _measured(ground_level=-0.7))
    assert _near(corners, 18.0, 11.0, 1.9) and _near(corners, 20.0, -6.0, 4.8)


def test_a_roof_with_nothing_measured_past_its_edge_still_gives_its_height():
    """The ground beside a wall is often out of range (tree_corner's porch)."""
    corners = outline.measure(_mark(), _measured(ground=False))
    assert _near(corners, 18.0, 11.0, 2.6) and _near(corners, 20.0, -6.0, 5.5)
    assert all(c.seen for c in corners)


def test_a_corner_never_measured_says_so():
    """The wing was not scanned: its outer corners take the nearest height, not seen."""
    corners = outline.measure(_mark(), _measured(wing=False, ground=False))
    assert sum(not c.seen for c in corners) == 2
    assert all(abs(c.height - 5.5) < 0.1 for c in corners)
    m = _mark()
    m.corners = corners
    assert [c[3] for c in m.as_dict()['corners']].count(False) == 2


def test_nothing_is_measured_without_an_outline_or_a_roof():
    few = outline.place('a.jpg', OVER, 1.0, {'target': []}, 6.2)
    assert outline.measure(few, _measured()) == []
    n, e = (v.ravel() for v in np.meshgrid(np.arange(0.0, 30.0, 0.1), np.arange(-15.0, 15.0, 0.1)))
    assert outline.measure(_mark(), HeightMap.from_points(np.column_stack([n, e, n * 0]))) == []


def test_a_side_s_height_at_its_end_follows_a_gable_and_stops_at_a_jump():
    along = np.arange(0.2, 4.0, 0.4)
    eave = outline._at_end(along, 2.6 + 0.47 * along)            # a gable's edge, climbing
    assert eave.height == pytest.approx(2.6) and eave.near == pytest.approx(0.2)
    # The porch's side runs on under the main roof's eave.
    porch = outline._at_end(np.array([0.2, 0.6, 1.0, 1.4]), np.array([2.6, 2.7, 5.7, 5.7]))
    assert porch.height == pytest.approx(2.65) and porch.count == 2
    # Measured far from the end only: its height if it is level, and how far off.
    level = outline._at_end(np.array([5.0, 6.0]), np.array([5.5, 5.6]))
    assert level.height == pytest.approx(5.55) and level.near == 5.0
    assert outline._at_end(np.array([5.0, 6.0]), np.array([5.5, 2.6])) is None


def test_two_sides_make_two_levels_only_where_both_were_measured_at_the_corner():
    end = outline._End

    def heights(*sides):
        return [v.height for v in outline._levels(sides)]
    assert heights(end(5.5, 0.2, 6), end(5.7, 0.2, 6)) == [pytest.approx(5.6)]
    assert heights(end(5.5, 0.2, 6), end(2.6, 0.2, 6)) == [5.5, 2.6]
    assert heights(end(2.6, 0.2, 6), end(5.7, 1.2, 2)) == [2.6]               # seen further off
    assert heights(end(6.1, 0.2, 1), end(5.4, 1.4, 6)) == [5.4]               # once only
    assert heights(end(2.6, 2.0, 3)) == [2.6] and heights() == []


def test_a_height_is_as_near_as_the_side_it_comes_from():
    """Not as the other side, whose one measure at the corner was set aside."""
    end = outline._End
    assert outline._levels([end(6.1, 0.2, 1), end(2.6, 5.0, 6)]) == [end(2.6, 5.0, 6)]
    # Where the two agree, the nearer of them measured it.
    assert outline._levels([end(5.5, 5.0, 6), end(5.7, 0.2, 1)])[0].near == 0.2


def test_a_corner_whose_height_was_measured_far_from_it_is_not_seen(monkeypatch):
    """One measure beside the corner, which was not taken, does not make it seen."""
    m, hm = _mark(), _measured()
    far = outline._End(2.6, outline.CORNER_REACH + 2.5, 6)
    ends = iter([outline._End(6.1, 0.2, 1), far] * len(m.pixels))
    monkeypatch.setattr(outline, '_at_end', lambda *a: next(ends))
    corners = outline.measure(m, hm)
    assert corners and all(c.height == pytest.approx(2.6) and not c.seen for c in corners)

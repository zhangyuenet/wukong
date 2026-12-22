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


# -- what the survey goes round, and what it left unmeasured ------------------------------

def _eave(start, end, height=5.5):
    from wukong_perception.geometry import Eave
    return Eave('an eave', start, end, height, 0.0)


def _with_others(others, level=5.5, **answer):
    m = _mark(level=level)
    m.answer['others'] = [[{'x': float(x), 'y': float(y)} for x, y in
                           _pixels([(n, e, level) for n, e in shape], OVER)] for shape in others]
    m.answer.update(answer)
    return m


def test_how_far_outside_a_polygon_a_point_lies():
    ell = [(0.0, 0.0), (0.0, 4.0), (2.0, 4.0), (2.0, 2.0), (4.0, 2.0), (4.0, 0.0)]
    far = outline.beyond(np.array([(1.0, 3.0), (3.0, 1.0), (3.0, 3.0), (5.0, 1.0), (-3.0, -4.0)]),
                         ell)
    assert far == pytest.approx([0.0, 0.0, 1.0, 1.0, 5.0])       # (3, 3) is in the ell's corner


def _corners(r):
    return sorted((round(r.to_ne(u * r.length / 2, v * r.width / 2)[0], 1),
                   round(r.to_ne(u * r.length / 2, v * r.width / 2)[1], 1))
                  for u in (-1, 1) for v in (-1, 1))


def test_the_survey_goes_round_the_outline_and_what_was_measured_of_the_home():
    """Seen so far: the front of the main roof. The outline has the rest."""
    front = np.array([(n, e) for n in np.arange(10.1, 13.0, 0.2) for e in np.arange(-5.9, 6, 0.2)])
    r = outline.around(_with_others([]), front)
    # The low wing's edge, on the main roof's level, lies 1.1 m too near the camera.
    assert _corners(r) == [(10.0, -6.0), (10.0, 9.9), (20.0, -6.0), (20.0, 9.9)]
    # A piece the model left out, measured as part of the house, counts too.
    porch = np.array([(n, e) for n in np.arange(6.1, 10, 0.2) for e in np.arange(-1.9, 2, 0.2)])
    r = outline.around(_with_others([]), np.vstack([front, porch]))
    assert _corners(r)[0][0] == pytest.approx(6.1, abs=0.11)
    # Not what it marked as another building's: the neighbour's roof, joined to the house
    # where the gap was not seen.
    shed = [(6.0, -2.0), (6.0, 2.0), (9.0, 2.0), (9.0, -2.0)]
    r = outline.around(_with_others([shed]), np.vstack([front, porch[porch[:, 0] < 9.0]]))
    assert _corners(r)[0][0] == pytest.approx(10.0, abs=0.05)


def test_an_outline_that_is_not_the_whole_home_s_lays_nothing_out():
    front = np.array([(n, e) for n in np.arange(10.1, 13.0, 0.2) for e in np.arange(-5.9, 6, 0.2)])
    assert outline.around(_with_others([], cut_by_picture=True), front) is None
    assert outline.around(_with_others([], kind='row'), front) is None
    assert outline.around(_with_others([]), front - (25.0, 0.0)) is None      # another home's
    assert outline.around(_with_others([]), np.zeros((0, 2))) is None


def test_what_was_never_measured_of_the_outline_is_named_with_its_place_and_height():
    """The wing was not scanned: its three sides, at the nearest height known."""
    round_main = [_eave((20.0, -6.0), (20.0, 6.0)), _eave((10.0, 6.0), (10.0, -6.0)),
                  _eave((10.0, -6.0), (20.0, -6.0)), _eave((18.0, 6.0), (20.0, 6.0)),
                  _eave((12.0, 6.0), (10.0, 6.0))]
    hm = _measured(wing=False, ground=False)
    left = outline.unmeasured(_mark(), hm, round_main)
    assert sorted((round(a), round(b)) for a, b in (outline.outward(p, q) for p, q, _ in left)
                  ) == [(-1, 0), (0, 1), (1, 0)]
    assert all(h == pytest.approx(5.5, abs=0.1) for _, _, h in left)
    assert sum(math.dist(p, q) for p, q, _ in left) > 11.0
    # Nothing is left where an eave runs along it, photographed or set aside.
    wing = [_eave((18.0, 6.0), (18.0, 11.0), 2.6), _eave((18.0, 11.0), (12.0, 11.0), 2.6),
            _eave((12.0, 11.0), (12.0, 6.0), 2.6)]
    assert outline.unmeasured(_mark(), hm, round_main + wing) == []


def test_a_level_edge_that_made_no_eave_is_named_and_a_gable_s_is_not():
    """A roof 10 m by 12 m, its ridge along east: eaves north and south, gables at the ends."""
    n, e = (v.ravel() for v in np.meshgrid(np.arange(4.0, 26.0, 0.1), np.arange(-12.0, 12.0, 0.1),
                                           indexing='ij'))
    on = _inside(n, e, MAIN)
    z = np.where(on, 5.5 + 0.6 * (5.0 - np.abs(n - 15.0)), 0.0)
    hm = HeightMap.from_points(np.column_stack([n, e, z]), ground_level=0.0)
    m = _mark([(20.0, -6.0, 5.5), (20.0, 6.0, 5.5), (10.0, 6.0, 5.5), (10.0, -6.0, 5.5)], 5.5)
    north = _eave((20.0, -6.0), (20.0, 6.0))
    (p, q, h), = outline.unmeasured(m, hm, [north])
    assert p[0] == pytest.approx(10.0, abs=0.2) and math.dist(p, q) > 11.0
    assert outline.outward(p, q) == pytest.approx((-1.0, 0.0), abs=0.05)
    assert h == pytest.approx(5.5, abs=0.2)
    # A piece of it reported cell by cell already says so.
    told = [(10.1, e) for e in np.arange(-5.9, 1.0, 0.2)]
    (p, q, _), = outline.unmeasured(m, hm, [north], told)
    assert math.dist(p, q) == pytest.approx(4.6, abs=0.6) and max(p[1], q[1]) > 5.5


def test_an_eave_is_carried_on_along_the_outline_to_where_it_ends():
    """A level edge measured over part of its length; the rest only marked from above."""
    from wukong_perception.geometry import Eave
    west = Eave('west', (16.0, -6.0), (20.0, -6.0), 5.5, 270.0)
    left = [((10.2, -6.2), (12.9, -6.2), 5.4), ((13.0, -6.1), (15.5, -6.1), 5.6),
            ((10.0, 6.0), (10.0, -6.0), 5.5)]
    got, = outline.run_on([west], left)
    assert got.start == pytest.approx((10.2, -6.0)) and got.end == west.end
    assert (got.name, got.height, got.side_bearing_deg) == ('west', 5.5, 270.0)
    # Not along another level, another line, another side of the house, or past a gap.
    for s in ((10.2, -6.2), (15.5, -6.2), 2.6), ((10.2, -7.2), (15.5, -7.2), 5.5), \
             ((15.5, -6.0), (10.2, -6.0), 5.5), ((10.2, -6.0), (14.0, -6.0), 5.5):
        assert outline.run_on([west], [s]) == [west]
    # As far as the air on its line was not seen free: what was seen goes first.
    got, = outline.run_on([west], left, lambda p: p[:, 0] < 13.0)
    assert got.start[0] == pytest.approx(13.0, abs=0.26)
    assert outline.run_on([west], left, lambda p: np.ones(len(p), bool)) == [west]


# -- every stretch of the outline lies along an eave's segment, or is told of -------------

BOX = [(20.0, -6.0), (20.0, 6.0), (10.0, 6.0), (10.0, -6.0)]   # a level roof's corners
LINE, RUNS = 1.0, 0.9      # a claim lies along a gutter: its ends this near, this much its way
PHOTO = 3.0                # m; the longest stretch of an eave one photo claims


def _level_roof():
    n, e = (v.ravel() for v in np.meshgrid(np.arange(4.0, 26.0, 0.1), np.arange(-12.0, 12.0, 0.1),
                                           indexing='ij'))
    z = np.where(_inside(n, e, MAIN), 5.5, 0.0)
    return HeightMap.from_points(np.column_stack([n, e, z]), ground_level=0.0)


def _on(p, a, b):
    """Return where p lies along the line from a to b, and how far from it."""
    u = (np.array(b) - a) / math.dist(a, b)
    r = np.array(p) - a
    return float(r @ u), abs(float(r @ np.array([-u[1], u[0]])))


def _skewed_eaves(rng):
    """Return eaves by the box's sides, some along them and some askew, and how many askew."""
    eaves, askew = [], 0
    for k in range(4):
        a, b = np.array(BOX[k]), np.array(BOX[(k + 1) % 4])
        u = (b - a) / math.dist(a, b)
        out = np.array([u[1], -u[0]])
        for _ in range(int(rng.integers(0, 4))):
            s0 = float(rng.uniform(-0.5, math.dist(a, b) - 1.0))
            size = float(rng.uniform(0.8, math.dist(a, b) - s0 + 0.5))
            turn = math.radians(float(rng.choice([0.0, rng.uniform(-35.0, 35.0)])))
            askew += abs(turn) > math.radians(10.0)
            way = u * math.cos(turn) + out * math.sin(turn)
            # From off the side too, so that an eave may come to it as well as leave it.
            start = a + u * s0 + out * float(rng.uniform(-0.6, 0.6) * rng.choice([1.0, 2.7]))
            eaves.append(_eave(tuple(start), tuple(start + way * size)))
    return eaves, askew


def _claims(eave, rng):
    """Return the stretches of an eave its photos claim: none longer than PHOTO, cut anywhere."""
    a, b = np.array(eave.start), np.array(eave.end)
    size = math.dist(a, b)
    cuts = [0.0]
    while size - cuts[-1] > PHOTO:
        cuts.append(cuts[-1] + float(rng.uniform(0.5, PHOTO)))
    cuts.append(size)
    return [(a + (b - a) * (s / size), a + (b - a) * (t / size)) for s, t in zip(cuts, cuts[1:])]


def test_each_place_of_the_outline_lies_along_a_claim_of_an_eave_or_in_a_stretch_told_of():
    """
    What an eave accounts for is what its photos can claim, however they cut it.

    The scorer, and anyone reading the report, takes a stretch claimed for a gutter's
    when both its ends lie within a metre of the gutter's line and it runs the gutter's
    way. An eave measured askew crosses the roof's edge: near the crossing its line is
    within a metre of the edge, and a photo's stretch of it there ends further off. On
    tree_corner (20261221-040019) 2.5 m of the west gutter was neither photographed nor
    reported so. The claims are cut here by the test, not as the product cuts them: the
    invariant must hold for any.
    """
    rng = np.random.default_rng(7)
    hm, m = _level_roof(), _mark([(n, e, 5.5) for n, e in BOX], 5.5)
    counts = {'worlds': 0, 'askew': 0, 'places': 0, 'claimed': 0, 'told': 0, 'short': 0}
    for _ in range(150):
        eaves, askew = _skewed_eaves(rng)
        left = outline.unmeasured(m, hm, eaves)
        claims = [c for e in eaves for c in _claims(e, rng)]
        counts['worlds'] += 1
        counts['askew'] += askew
        for k in range(4):
            a, b = BOX[k], BOX[(k + 1) % 4]
            size = math.dist(a, b)
            spans = []                 # of the side: what a claim lies along
            for p, q in claims:
                (s0, d0), (s1, d1) = _on(p, a, b), _on(q, a, b)
                if max(d0, d1) <= LINE and abs(s1 - s0) > RUNS * math.dist(p, q):
                    spans.append((min(s0, s1) - 0.35, max(s0, s1) + 0.35))
            told = []
            for p, q, _ in left:
                (s0, d0), (s1, d1) = _on(p, a, b), _on(q, a, b)
                if max(d0, d1) <= 0.3 and abs(s1 - s0) > 0.5:
                    told.append((min(s0, s1) - 0.05, max(s0, s1) + 0.05))
            run = 0.0
            for s in np.arange(0.3, size - 0.3, 0.1):
                counts['places'] += 1
                if any(lo <= s <= hi for lo, hi in told):
                    counts['told'] += 1
                    run = 0.0
                elif any(lo <= s <= hi for lo, hi in spans):
                    counts['claimed'] += 1
                    run = 0.0
                else:                  # a stretch under a metre is left: a gap, a corner
                    counts['short'] += 1
                    run += 0.1
                    assert run < 1.0 + outline.SPACING, (k, s, eaves, left)
    assert counts['worlds'] == 150 and counts['askew'] > 100, counts
    assert counts['claimed'] > 10000 and counts['told'] > 10000, counts
    assert counts['short'] < 0.1 * counts['places'], counts


def test_an_eave_askew_accounts_for_the_edge_only_where_its_photos_lie_along_it():
    """The west eaves of 20261221-040019, by the gutter's own line: north along it, east out."""
    places = np.column_stack([np.arange(0.2, 10.0, 0.4), np.zeros(25)])
    way = np.array([10.0, 0.0])
    # Along it, 0.5 m off: all of what it runs by, and 0.3 m past its ends.
    got = outline._along(places, way, _eave((2.0, 0.5), (6.0, 0.5)))
    assert places[got][[0, -1], 0] == pytest.approx([1.8, 6.2])
    # 12.7 deg askew, 7.4 m long, 0.47 m to one side at its start and 1.16 m to the other
    # at its end: the old rule took all 7 m of it; a photo's stretch from 4.7 m ended
    # 1.23 m off. Now only where every stretch of 3 m ends within the metre: abreast of
    # 3.0 m the eave is 0.26 m off, and 3 m on, 0.94 m.
    askew = _eave((-0.2, -0.47), (7.0, 1.16))
    got = outline._along(places, way, askew)
    assert places[got][-1, 0] == pytest.approx(3.0) and got[:8].all() and not got[8:].any()
    # 28 deg askew: none of it, however near.
    assert not outline._along(places, way, _eave((6.2, -0.68), (10.1, 1.41))).any()
    # A short one, 1 m off at one end: it is one photo's, so nothing of it counts.
    assert not outline._along(places, way, _eave((4.0, 0.6), (6.0, 1.1))).any()
    assert outline._along(places, way, _eave((4.0, 0.6), (6.0, 0.95))).sum() == 7

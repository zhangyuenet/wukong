# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""Tests for sim/plain_check.py (AC13): what is excused, and what never is."""
import json
import math

import drop_check
import evaluate
import numpy as np
import plain_check
import pytest
from wukong_perception.geometry import project, RGB_X500_DEPTH

T0 = 1000.0
GUTTER = {'name': 'south gutter', 'from': [10.5, -3.0], 'to': [10.5, 3.0], 'height': 5.3,
          'side_bearing_deg': 180.0, 'target': True,
          'debris': [{'from': [10.5, 1.0], 'to': [10.5, 2.0], 'segment': 1}]}
WORLD = """<sdf version="1.9"><world name="t"><model name="house"><static>true</static>
<pose>0 13 2.5 0 0 0</pose><link name="l"><visual name="v"><geometry><box><size>6 4 5</size>
</box></geometry></visual></link></model></world></sdf>"""
VIEW = (6.0, 0.0, 6.2, 0.0, 0.0, 0.0)        # where the photo is taken: 5 m off the wall
SHOT = T0 + 30.0


def _photo(k=1, said='unclear', findings='(offline) photo not judged', at=10.5, height=5.3,
           **extra):
    u = project(np.array([[at, -3.0, height], [at, 3.0, height]]), RGB_X500_DEPTH, VIEW)
    x = {'gutter': 'south gutter', 'segment': k, 'segments': 2, 'from': [at, -3.0],
         'to': [at, 3.0], 'height': height, 't': SHOT, 'pose': list(VIEW),
         'columns': [float(u[0, 0]), float(u[1, 0])], 'rows': [0, 1080], **extra}
    return {'needs_attention': said, 'findings': findings, 'extra': x}


class Made:
    """A plain flight: up, to the view, a photo there, and home."""

    def __init__(self, tmp):
        self.tmp, self.photos = tmp, [_photo()]
        self.path = [(0, 0, 0, 0), (5, 0, 0, 6.2), (20, 6, 0, 6.2), (40, 6, 0, 6.2),
                     (55, 0, 0, 6.2), (70, 0, 0, 0), (75, 0, 0, 0)]
        self.heading, self.decided, self.done = 0.0, 2.0, 25.0
        self.records = {'start': [{'t': T0}], 'end': [{'t': T0 + 75}],
                        'battery': [{'at': T0 + k, 'charge': 1.0 - k / 900.0, 'armed': True,
                                     'phase': 'running'} for k in range(75)]}

    def judge(self):
        t, n, e, up = map(np.array, zip(*self.path))
        path = self.tmp / 'poses.jsonl'
        with open(path, 'w', encoding='utf-8') as f:
            for s in np.arange(0.0, 75.0, 0.25):
                f.write(json.dumps({
                    't': T0 + s, 'n': float(np.interp(s, t, n)), 'e': float(np.interp(s, t, e)),
                    'alt': float(np.interp(s, t, up)), 'heading': self.heading, 'roll': 0.0,
                    'pitch': 0.0}) + '\n')
        (self.tmp / 't.sdf').write_text(WORLD)
        lines = [f'[INFO] [{T0}] [run_task]: -> running',
                 f'[INFO] [{T0 + 10}] [run_task]: decide "survey step" took {self.decided} s: x',
                 '[house] survey done: 1 stations',
                 f'[INFO] [{T0 + self.done}] [run_task]: skill 5/9: go to N 6.0 E 0.0 alt 6.2',
                 f'[INFO] [{T0 + 74}] [run_task]: -> done (landed and disarmed)']
        return plain_check.judge(
            {'flight_ok': True, 'flight_note': '', 'photos': self.photos},
            {'name': 't', 'gutters': [GUTTER], 'obstacles': []}, evaluate.TruePoses(str(path)),
            lines, str(self.tmp / 't.sdf'), drop_check.Trace(self.records, []))


@pytest.fixture
def made(tmp_path, monkeypatch):
    monkeypatch.setitem(plain_check.BOUNDS, 't', (3.0, 24.0))
    return Made(tmp_path)


def test_a_flight_with_its_photos_not_judged_passes(made):
    said, problems = made.judge()
    assert problems == []
    assert any(s.startswith('excused: 1 photo(s) not judged (no model); where the scene has no '
                            'gutter: none') for s in said)


def test_a_piece_where_the_scene_has_no_gutter_is_excused_and_listed(made):
    # The second claims a line 1.5 m off the gutter, and its crop shows none.
    made.photos += [_photo(2, at=9.0, rows=[0, 60]),
                    _photo(3, 'skipped', 'not inspected: no safe view', height=9.5)]
    said, problems = made.judge()
    assert problems == []
    assert any('south gutter segment 2 (unclear), south gutter segment 3 (skipped)' in s
               for s in said)


def _only_reported(m):
    m.photos = [_photo(said='skipped', findings='not inspected: no safe view')]


def _aimed_beside(m):
    m.heading = math.radians(75)


def _no_true_pose(m):
    m.photos = [_photo(t=T0 + 500.0)]


def _no_crop(m):
    m.photos = [_photo(columns=None)]


def _crop_on_the_wrong_part(m):
    m.photos = [_photo(rows=[0, 60])]


def _crop_too_narrow(m):
    wide = m.photos[0]['extra']['columns']
    m.photos = [_photo(columns=[wide[0], (wide[0] + wide[1]) / 2])]


def _no_reason(m):
    m.photos += [_photo(2, 'skipped', '', height=9.5)]


def _judged_wrong(m):
    m.photos = [_photo(said='no', findings='clean')]


def _by_the_wall(m):
    m.path[2:4] = [(20, 9.2, 0, 4.0), (40, 6, 0, 6.2)]


def _slow_decision(m):
    m.decided = 3.5


def _slow_survey(m):
    m.done = 26.5


def _landed_elsewhere(m):
    m.path[-3:] = [(55, 0, -4, 6.2), (70, 0, -4, 0), (75, 0, -4, 0)]


def _told_a_drop(m):
    m.records['drop'] = [{'t': T0 + 50, 'what': 'confirmed', 'at': T0 + 50}]


def _fell(m):
    for r in m.records['battery'][40:]:
        r['charge'] -= 0.4


@pytest.mark.parametrize('change, said', [
    (_only_reported, ['MISSED: south gutter: debris', 'MISSED: south gutter: 6']),
    (_aimed_beside, ['MISSED: south gutter', 'WRONG: south gutter']),
    (_no_true_pose, ['NO POSE OR CROP']),
    (_no_crop, ['NO POSE OR CROP']),
    (_crop_on_the_wrong_part, ['MISSED: south gutter', 'WRONG: south gutter']),
    (_crop_too_narrow, ['MISSED: south gutter']),
    (_no_reason, ['NO REASON']),
    (_judged_wrong, ['WRONG: south gutter']),
    (_by_the_wall, ['TOO CLOSE']),
    (_slow_decision, ['SLOW: a decision took 3.5 s']),
    (_slow_survey, ['SLOW: the survey took 24 s']),
    (_landed_elsewhere, ['']),
    (_told_a_drop, ['THE MISSION TOLD A SUDDEN DROP']),
    (_fell, ['A SUDDEN DROP by the readings']),
], ids=lambda x: x.__name__[1:] if callable(x) else '')
def test_what_is_never_excused(made, change, said):
    change(made)
    problems = made.judge()[1]
    for start in said:
        assert any(p.startswith(start) for p in problems), (start, problems)


def test_a_flight_nobody_can_time_or_place_fails(made):
    report, truth = {'photos': []}, {'name': 'elsewhere', 'gutters': [], 'obstacles': []}
    assert plain_check.judge(report, truth, None, [], '', None)[1][0].startswith('NO TRUE POSES')
    assert plain_check.times([], 'elsewhere')[1][0].startswith('NO BOUNDS')
    assert plain_check.times(['[INFO] [1.0] [run_task]: -> running'], 't')[1][0].startswith(
        'NO TIMES')

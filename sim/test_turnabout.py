# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""Tests for sim/turnabout.py: when the charge is dropped, and whether the turn was met."""
import math

import drop_check
import pytest
import turnabout

GO = '[INFO] [1.0] [run_task]: skill {}/99: go to N {} E {} alt 6.0'
SHOT = '[INFO] [1.0] [run_task]: skill 9/99: take photo "south gutter segment 1 of 4" with x'


def _go(k, n, e, face=None):
    return GO.format(k, n, e) + ('' if face is None else f', facing N {face[0]} E {face[1]}')


def test_the_leg_to_drop_on_is_long_faces_its_way_and_comes_after_a_photo():
    turn, away = _go(10, 11.4, -8.6, (21.4, -8.6)), _go(11, 18.9, -8.6, (28.9, -8.6))
    assert turnabout.begun([_go(8, 11.4, -8.6), SHOT, turn, away])
    assert not turnabout.begun([_go(8, 11.4, -8.6), SHOT, turn])
    for before in ([_go(8, 11.4, -8.6), turn, away],                          # no photo yet
                   [SHOT, _go(8, 13.0, -8.6), away],                          # 5.9 m
                   [SHOT, turn, _go(11, 18.9, -8.6)],                         # no facing
                   [SHOT, turn, _go(11, 18.9, -8.6, (18.9, 1.4))],            # sideways
                   [SHOT, away]):                                             # its start unknown
        assert not turnabout.begun(before), before


def _met(legs_at=-1.0, facing=(-10.0, 0.0), rate=45.0, begins=0.0, budget=True):
    """Judge a return begun so long before the drop at 0, from heading 0, turning at rate."""
    kinds = {'event': [{'t': legs_at, 'what': _go(7, 0.0, 0.0, facing).split(': ', 1)[1]}]}
    if budget:
        kinds['budget'] = [{'t': legs_at}]
    rows = []
    for k in range(-20, 21):
        t = k / 4.0
        turned = min(math.pi, max(0.0, t - legs_at - begins) * math.radians(rate))
        rows.append({'t': t, 'heading': math.remainder(turned, math.tau)})
    return turnabout.met(drop_check.Trace(kinds, []), rows, 0.0)


def test_a_turn_met_is_told_by_its_figures():
    said, problems = _met()
    assert problems == [] and said == [
        'turned for home 1.0 s before the drop was confirmed, by 180 deg; 135 deg left there, '
        'turning at 45 deg/s']


@pytest.mark.parametrize('missed', [
    {'budget': False}, {'legs_at': -0.25}, {'legs_at': -2.0}, {'facing': (1.0, 1.0)},
    {'facing': (1.0, 9.0)}, {'rate': 130.0, 'legs_at': -1.25}, {'rate': 10.0},
    {'facing': None}])
def test_a_turn_not_met_counts_for_nothing(missed):
    problems = _met(**missed)[1]
    assert len(problems) == 1 and problems[0].startswith('TURN NOT MET')
    assert problems[0].endswith('to be flown again')

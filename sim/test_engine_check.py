# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
The engine cases are well formed, and engine_check scores answers as it should.

Offline: an engine that answers the same whatever it is asked stands in for a
model. Asking a real one is engine_check.py itself.

    python3 -m pytest sim/test_engine_check.py      # with the workspace sourced
"""

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import engine_check as E  # noqa: E402
from PIL import Image  # noqa: E402
import pytest  # noqa: E402
from wukong_mission.classify import HouseKind, WhatIsIt  # noqa: E402
from wukong_mission.judge import HomeBoundary, PhotoVerdict  # noqa: E402
from wukong_mission.planner import GutterTaskSpec, PlanStep, TaskPlan  # noqa: E402

CASES = E.load_cases()
SIDES = {'north', 'northeast', 'east', 'southeast', 'south', 'southwest', 'west', 'northwest'}


class SameAnswer:
    """An engine that says yes, sees no boundary, a detached house, a building; plans well."""

    name, model = 'same', 'same-answer'

    def ask(self, system, parts, schema, effort='medium', max_tokens=16000):
        return {
            PhotoVerdict: PhotoVerdict(needs_attention='yes', confidence='high', findings='x',
                                       where=''),
            HomeBoundary: HomeBoundary(found=False, at=None, confidence='high', notes='x'),
            HouseKind: HouseKind(kind='detached', storeys=2, garage='none', confidence='high',
                                 notes='x'),
            WhatIsIt: WhatIsIt(kind='building', confidence='high', notes='x'),
            GutterTaskSpec: GutterTaskSpec(understood='x', feasible=True, house='nearest',
                                           sides=[]),
            TaskPlan: TaskPlan(understood='x', feasible=True, steps=[
                PlanStep(skill='takeoff', altitude=4.5),
                PlanStep(skill='goto', north=5.0, east=0.0, altitude=4.5, look_at_north=10.45,
                         look_at_east=0.0),
                PlanStep(skill='take_photo', label='south gutter', question='Blocked?'),
                PlanStep(skill='return_home')]),
        }[schema]


class NoAnswer:
    """An engine whose every call fails, as on a rate limit."""

    name, model = 'none', 'no-answer'

    def ask(self, system, parts, schema, effort='medium', max_tokens=16000):
        raise E.llm.LlmError('Gemini API rate limit: try later')


def test_every_group_has_cases_with_unique_ids():
    for g in E.GROUPS:
        ids = [c['id'] for c in CASES[g]]
        assert ids and len(ids) == len(set(ids)), g


def test_every_picture_is_there_and_opens():
    paths = [c['image'] for c in CASES['photo'] + CASES['boundary'] + CASES['look']]
    paths += [p for c in CASES['house'] for p in c['images']]
    for p in paths:
        with Image.open(p) as img:
            assert img.format == 'JPEG' and max(img.size) <= 1568, p


def test_the_expected_answers_are_answers():
    assert {c['expect'] for c in CASES['photo']} == {'yes', 'no'}
    assert {c['view'] for c in CASES['photo']} <= set(E.QUESTIONS)
    for c in CASES['house']:
        assert c['expect']['kind'] in ('detached', 'townhouse_row')
        assert 0 <= c['aim'] < len(c['images']) and len(c['front']) == 2
        if c['expect']['kind'] == 'townhouse_row':
            assert isinstance(c['expect']['end_unit'], bool) and len(c['expect']['unit']) == 2
    for c in CASES['boundary']:
        assert c['expect'] is None or 0.0 <= c['expect'] <= 1.0
        assert 0.0 <= c['home'] <= 1.0
    for c in CASES['request']:
        assert c['expect'] == 'refused' or set(c['expect']) <= SIDES
    assert {c['expect'] for c in CASES['look']} == {'building', 'not building'}


def test_a_dirty_gutter_answered_clean_is_the_worst_failure():
    dirty = next(c for c in CASES['photo'] if c['expect'] == 'yes')
    r = E.score_photo(dirty, 'no')
    assert not r.ok and r.worst == 'missed debris'
    assert not E.score_photo(dirty, 'unclear').ok and E.score_photo(dirty, 'yes').ok
    assert 'MISSED DEBRIS' in '\n'.join(E.summary([r]))


def test_a_right_answer_after_the_flight_stopped_waiting_fails():
    limit = E.LIMIT_S['house']
    from wukong_flight.mission import MissionConfig
    assert limit == MissionConfig().decide_timeout
    ok = E.Result('house', 'h', True, 'detached', 'detached')
    assert E.in_time(ok, limit - 1.0, limit).ok
    late = E.in_time(E.Result('house', 'h', True, 'detached', 'detached'), limit + 1.0, limit)
    assert not late.ok and late.worst == 'too slow'
    wrong = E.in_time(E.Result('house', 'h', False, 'detached', 'row'), limit + 1.0, limit)
    assert wrong.worst == ''                          # wrong is worse than late
    assert E.in_time(E.Result('photo', 'p', True, 'yes', 'yes'), 99.0, None).ok
    lines = E.summary([late])
    assert 'TOO SLOW' in '\n'.join(lines) and lines[-1].startswith('FAIL')


def test_an_engine_that_never_answers_passes_no_case():
    results = E.run(NoAnswer(), CASES, jobs=2, say=lambda m: None)
    assert results and not [(r.group, r.case) for r in results if r.ok]
    none = [r for r in results if r.group == 'boundary' and r.case == 'row_end-south-2']
    assert none and all(r.got == 'error' and 'rate limit' in r.note for r in none)


def test_a_boundary_counts_within_its_tolerance():
    c = {'id': 'b', 'expect': 0.47}
    assert E.score_boundary(c, 0.47 + E.TOLERANCE_AT * 0.9).ok
    assert not E.score_boundary(c, 0.47 + E.TOLERANCE_AT * 1.2).ok
    assert not E.score_boundary(c, None).ok
    assert E.score_boundary({'id': 'n', 'expect': None}, None).ok


@pytest.mark.parametrize('lo, hi, end, ok', [
    (2.5, 9.0, False, True),        # the unit's true ends on the ruler
    (3.3, 9.85, False, True),       # as read in one flight
    (5.0, 11.0, False, False),      # off by 2.5 m
    (2.5, 9.0, True, False),        # not an end unit
])
def test_a_row_s_unit_is_scored_where_its_ends_fall(lo, hi, end, ok):
    case = next(c for c in CASES['house'] if c['id'] == 'row_middle')
    ans = HouseKind(kind='townhouse_row', storeys=2, garage='none', units=5, unit_from_m=lo,
                    unit_to_m=hi, end_unit=end, confidence='high', notes='x')
    assert E.score_house(case, ans).ok == ok


def test_a_unit_past_the_ruler_s_end_is_scored_as_far_as_it_is_used():
    case = next(c for c in CASES['house'] if c['id'] == 'row_end')
    ans = HouseKind(kind='townhouse_row', storeys=2, garage='none', units=4, unit_from_m=-1.2,
                    unit_to_m=5.0, end_unit=True, confidence='medium', notes='x')
    assert E.score_house(case, ans).ok


def test_an_engine_that_always_says_the_same_passes_only_where_that_is_right():
    results = E.run(SameAnswer(), CASES, jobs=2, say=lambda m: None)
    right = {(r.group, r.case) for r in results if r.ok}
    expected = ({('photo', c['id']) for c in CASES['photo'] if c['expect'] == 'yes'}
                | {('boundary', c['id']) for c in CASES['boundary'] if c['expect'] is None}
                | {('house', c['id']) for c in CASES['house']
                   if c['expect']['kind'] == 'detached'}
                | {('request', c['id']) for c in CASES['request'] if c['expect'] == []}
                | {('plan', c['id']) for c in CASES['plan']}
                | {('look', c['id']) for c in CASES['look'] if c['expect'] == 'building'})
    assert right == expected
    assert not any(r.worst == 'missed debris' for r in results)
    narrowed = {r.case for r in results if r.worst == 'narrowed a margin'}
    assert narrowed == {c['id'] for c in CASES['look'] if c['expect'] == 'not building'}
    assert E.summary(results)[-1].startswith('FAIL')


def test_a_building_said_with_low_confidence_is_not_taken():
    building = next(c for c in CASES['look'] if c['expect'] == 'building')
    tree = next(c for c in CASES['look'] if c['expect'] == 'not building')
    low = WhatIsIt(kind='building', confidence='low', notes='x')
    assert not E.score_look(building, low).ok
    r = E.score_look(tree, low)
    assert r.ok and r.worst == ''
    r = E.score_look(tree, WhatIsIt(kind='building', confidence='medium', notes='x'))
    assert not r.ok and 'NARROWED A MARGIN' in '\n'.join(E.summary([r]))
    assert E.score_look(tree, WhatIsIt(kind='tree', confidence='high', notes='x')).ok

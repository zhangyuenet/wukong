# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""Planner tests with a fake AI engine: no network, no API key."""

import dataclasses
import os

from fake_engine import FakeEngine
import pytest
from wukong_flight.skills import check_plan, GoTo, ReturnHome, Takeoff, TakePhoto

from wukong_mission import llm
from wukong_mission.planner import (GutterPlanner, GutterTaskSpec, ModelPlanner, PlanningError,
                                    PlanStep, ScriptedPlanner, TaskPlan, to_skills)
from wukong_mission.world import load_world

WORLD = load_world(os.path.join(os.path.dirname(__file__), '..', 'config', 'sim_house.yaml'))


def step(skill, **kw):
    return PlanStep(skill=skill, **kw)


GOOD = TaskPlan(understood='photograph the south gutter', feasible=True, steps=[
    step('takeoff', altitude=4.5),
    step('goto', north=5.0, east=0.0, altitude=4.5, look_at_north=10.45, look_at_east=0.0),
    step('take_photo', label='south gutter', question='Is it blocked?'),
    step('return_home'),
])
# Flies straight through the house to the north side.
BAD = TaskPlan(understood='x', feasible=True, steps=[
    step('takeoff', altitude=4.5),
    step('goto', north=25.0, east=0.0, altitude=4.5),
    step('land'),
])


def test_world_map_matches_the_sim_house():
    (house,) = WORLD.houses
    box = house.box()
    assert (box.north_min, box.north_max, box.east_min, box.east_max) == (10.5, 19.5, -5.5, 5.5)
    assert 'south gutter' in WORLD.describe()


def test_good_plan_is_accepted_first_time():
    engine = FakeEngine(GOOD)
    plan = ModelPlanner(WORLD, engine).plan('check the gutter', (0.0, 0.0))
    assert plan.attempts == 1
    assert isinstance(plan.skills[0], Takeoff) and isinstance(plan.skills[-1], ReturnHome)
    assert plan.skills[1] == GoTo(5.0, 0.0, 4.5, (10.45, 0.0))
    assert plan.questions == {'south gutter': 'Is it blocked?'}
    assert 'check the gutter' in engine.texts(0) and engine.asked[0]['schema'] is TaskPlan


def test_rejected_plan_is_sent_back_once_with_the_errors():
    engine = FakeEngine(BAD, GOOD)
    plan = ModelPlanner(WORLD, engine).plan('check', (0.0, 0.0))
    assert plan.attempts == 2
    assert 'rejected by the pre-flight check' in engine.texts(1)
    assert 'no-fly box house' in engine.texts(1)


def test_two_bad_plans_mean_no_flight():
    with pytest.raises(PlanningError):
        ModelPlanner(WORLD, FakeEngine(BAD, BAD)).plan('check', (0.0, 0.0))


def test_infeasible_task_means_no_flight():
    nope = TaskPlan(understood='paint the house', feasible=False,
                    reason_if_not='no painting skill', steps=[])
    with pytest.raises(PlanningError, match='no painting skill'):
        ModelPlanner(WORLD, FakeEngine(nope)).plan('paint it', (0.0, 0.0))


def test_an_engine_failure_is_an_llm_error():
    with pytest.raises(llm.LlmError, match='declined'):
        ModelPlanner(WORLD, FakeEngine(llm.LlmError('model declined the request'))).plan(
            'check', (0.0, 0.0))


FIND = dataclasses.replace(WORLD, houses=(), search_radius=30.0)


def test_a_gutter_request_keeps_the_sides_asked_for():
    engine = FakeEngine(GutterTaskSpec(understood='north and east', feasible=True,
                                       house='nearest', sides=['north', 'east']))
    req = GutterPlanner(FIND, engine).request('only the north and east gutters')
    assert (req.house, list(req.sides)) == ('nearest', ['north', 'east'])
    assert 'only the north and east gutters' in engine.texts()
    assert engine.asked[0]['effort'] == 'low'


def test_a_request_that_is_not_a_gutter_inspection_means_no_flight():
    nope = GutterTaskSpec(understood='paint', feasible=False, reason_if_not='not gutters',
                          house='nearest', sides=[])
    with pytest.raises(PlanningError, match='not gutters'):
        GutterPlanner(FIND, FakeEngine(nope)).request('paint the fence')


def test_to_skills_reports_missing_fields():
    _, _, errors = to_skills([step('goto', north=1.0), step('take_photo')])
    assert any('missing east, altitude' in e for e in errors)
    assert any('missing label' in e for e in errors)
    _, _, errors = to_skills([step('goto', north=1, east=1, altitude=3, look_at_north=2)])
    assert any('both look_at' in e for e in errors)


def test_scripted_plan_photographs_both_gutters_and_passes_the_check():
    plan = ScriptedPlanner(WORLD).plan('whatever', (0.0, 0.0))
    photos = [s.label for s in plan.skills if isinstance(s, TakePhoto)]
    assert photos == ['south gutter', 'north gutter']
    assert check_plan(plan.skills, WORLD.limits, (0.0, 0.0)).ok
    # Each photo is taken facing the gutter it names.
    for i, s in enumerate(plan.skills):
        if isinstance(s, TakePhoto):
            before = plan.skills[i - 1]
            assert isinstance(before, GoTo) and before.look_at is not None


def test_dotenv_does_not_override_environment(tmp_path, monkeypatch):
    env = tmp_path / '.env'
    env.write_text('# comment\nANTHROPIC_API_KEY=from-file\nOTHER_TEST_VAR="quoted"\n')
    monkeypatch.setenv('ANTHROPIC_API_KEY', 'from-env')
    monkeypatch.delenv('OTHER_TEST_VAR', raising=False)
    llm.load_dotenv(str(env))
    assert os.environ['ANTHROPIC_API_KEY'] == 'from-env'
    assert os.environ['OTHER_TEST_VAR'] == 'quoted'


def test_the_owner_s_lot_comes_with_the_map(tmp_path):
    path = tmp_path / 'map.yaml'
    path.write_text('name: t\nsearch_radius: 30\n'
                    'lot: [[-4, -5.5], [-4, 5.5], [30, 5.5], [30, -5.5]]\n')
    w = load_world(str(path))
    assert w.limits.lot == ((-4.0, -5.5), (-4.0, 5.5), (30.0, 5.5), (30.0, -5.5))
    assert "owner's lot" in w.describe()
    assert load_world(os.path.join(os.path.dirname(__file__), '..', 'config',
                                   'sim_house.yaml')).limits.lot == ()
    path.write_text('name: t\nlot: [[0, 0], [1, 1]]\n')
    with pytest.raises(ValueError):
        load_world(str(path))


def test_the_owner_s_answer_on_the_kind_of_house_comes_with_the_map(tmp_path):
    path = tmp_path / 'map.yaml'
    path.write_text('name: t\nsite: {kind: detached}\n')
    w = load_world(str(path))
    assert w.house_kind == 'detached' and not w.townhouse
    path.write_text('name: t\nsite: {townhouse: true}\n')
    assert load_world(str(path)).house_kind == 'townhouse_row'
    assert load_world(os.path.join(os.path.dirname(__file__), '..', 'config',
                                   'sim_house.yaml')).house_kind is None
    path.write_text('name: t\nsite: {kind: castle}\n')
    with pytest.raises(ValueError):
        load_world(str(path))

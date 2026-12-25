# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
Tests for sim/battery_routes.py: the five routes' drains, offline, and how they are judged.

Each case is flown here on a vehicle that goes straight to its setpoint (the mission's
unit tests' own), its charge drained as the policy asks: the decision must be the case's,
on its leg, and no sudden drop. In Gazebo the same is scored on the true poses.
"""

import dataclasses
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, '..', 'src', 'wukong_flight', 'test')]

import battery_routes  # noqa: E402
import drop_check  # noqa: E402
import evaluate  # noqa: E402
import pytest  # noqa: E402
from test_mission import DT, FakeVehicle, SlowVehicle  # noqa: E402
from wukong_flight.mission import FLYING_PHASES, Mission  # noqa: E402

ROUTES = ['loop', 'hover', 'home', 'away', 'hold']


def _flown(name, late, tmp, lag=0.0, tick=0, vehicle=FakeVehicle):
    """
    Fly a case, each change of the drain late by so much; return its trace and poses.

    lag: s, the time constant the drain takes a change up with. tick: of the 20 in a second,
    the one the charge is sampled on.
    """
    case = battery_routes.cases()[name]
    m, v, policy = Mission(case['plan'], case['config']), vehicle(), battery_routes.Drain(case)
    left, rate, changes, rows, poses = 1.0, 1.0 / battery_routes.BASE, [], [], []
    to_be = rate
    for i in range(int(600 / DT)):
        s = v.s
        while changes and changes[0][0] <= s.t:
            to_be = 1.0 / changes.pop(0)[1]
        rate += (to_be - rate) * min(1.0, DT / lag if lag else 1.0)
        if s.armed:
            left -= rate * DT
        if i == 0 or i % int(1.0 / DT) == tick:
            sample = s.t, left
            if m.phase in FLYING_PHASES and s.armed:
                rows.append({'k': 'battery', 'at': s.t, 'charge': left, 'armed': True,
                             'phase': m.phase.value})
        v.s = s = dataclasses.replace(s, battery=sample[1], battery_t=sample[0])
        poses.append({'t': s.t, 'n': s.x, 'e': s.y, 'alt': -s.z, 'heading': 0.0, 'roll': 0.0,
                      'pitch': 0.0})
        out = m.step(s)
        rows += [{'k': kind, 't': s.t, **fields} for kind, fields in out.records]
        if m.phase in FLYING_PHASES and m.flown:
            to = policy.step(m, s)
            if to is not None:
                changes.append((s.t + late, to))
        v.apply(out)
        if m.finished:
            break
    assert m.finished and v.s.landed
    rows = [{'k': 'start', 't': 0.0}, *rows, {'k': 'end', 't': v.s.t}]
    (tmp / 'trace').write_text(''.join(json.dumps({'n': n, **r}) + '\n'
                                       for n, r in enumerate(rows)))
    (tmp / 'poses').write_text(''.join(json.dumps(p) + '\n' for p in poses))
    return (case, m, drop_check.read_trace(str(tmp / 'trace')),
            evaluate.TruePoses(str(tmp / 'poses')))


@pytest.mark.parametrize('late', [0.1, 1.0])
@pytest.mark.parametrize('name', ROUTES)
def test_each_route_is_decided_on_its_leg_with_no_sudden_drop(name, late, tmp_path):
    case, m, trace, poses = _flown(name, late, tmp_path)
    said, problems = battery_routes.judge_route(case, trace, poses)
    assert problems == [] and said
    said, problems = drop_check.no_drop(trace)
    assert problems == [] and m.emergency is None
    # Two percent of a charge at the least from being told as a drop.
    assert drop_check.expected_drop(drop_check.samples(trace), 1e9)[2] >= 2.0, said
    assert m.battery >= 0.15


@pytest.mark.parametrize('tick', range(0, 20, 2))
@pytest.mark.parametrize('name', ROUTES)
def test_each_route_is_decided_on_its_leg_on_a_battery_that_lags(name, tick, tmp_path):
    """
    The simulated battery takes a change of its drain up over a second or two.

    At 01:25 on 2026-12-25 the charge went on falling after it was to be held, through the
    line, and `home` turned in its hover (log/eval_battery/20261225-011900).
    """
    for lag in (0.7, 1.1, 1.4):
        case, m, trace, poses = _flown(name, 0.1, tmp_path, lag, tick, SlowVehicle)
        assert battery_routes.judge_route(case, trace, poses)[1] == [], lag
        assert drop_check.no_drop(trace)[1] == [] and m.emergency is None, lag
        assert drop_check.expected_drop(drop_check.samples(trace), 1e9)[2] >= 2.0, lag
        assert m.battery >= 0.15, lag


def test_a_decision_elsewhere_fails(tmp_path):
    """AC12c: another way, skill or phase; the drone not there; another way flown after it."""
    case, _, trace, poses = _flown('away', 0.5, tmp_path)
    first = trace.of('budget')[0]

    def wrong(**changed):
        kinds = {**trace.kinds, 'budget': [{**first, **changed}]}
        return battery_routes.judge_route(case, trace._replace(kinds=kinds), poses)[1]
    assert not wrong()
    for changed in ({'way': 'on'}, {'skill': 4}, {'phase': 'hold'}):
        assert any(p.startswith('ANOTHER DECISION') for p in wrong(**changed)), changed
    # The same words while the drone was still on its first leg.
    assert any(p.startswith('NOT THERE') for p in wrong(t=8.0))
    assert any(p.startswith('NO TRUE POSE') for p in wrong(t=1e9))
    assert battery_routes.judge_route(case, trace._replace(kinds={}), poses)[1] == [
        'NO DECISION for the battery is recorded']
    straight = dict(case, then=[(0, 0)])
    assert any(p.startswith('ANOTHER WAY') for p in
               battery_routes.judge_route(straight, trace, poses)[1])
    longer = dict(case, then=[(-15, -15), (-15, 0), (0, 20), (0, 0)])
    assert any('it never came to N 0 E 20' in p for p in
               battery_routes.judge_route(longer, trace, poses)[1])


def test_early_stays_over_the_takeoff_point():
    """Its reading is lost while the drone waits there; poses 1.5 m off, or none, fail it."""
    case = battery_routes.cases()['early']
    m, v, lost = Mission(case['plan'], case['config']), SlowVehicle(), None
    due, rows = math.inf, []
    poses = evaluate.TruePoses.__new__(evaluate.TruePoses)
    poses.rows = []
    for i in range(int(200 / DT)):
        if due == math.inf and case['when'](m):
            due = v.s.t + case['after']
        if lost is None and v.s.t >= due:
            lost = v.s.t
        if i % int(1.0 / DT) == 0 and lost is None:
            sample = v.s.t, 1.0 - v.s.t / battery_routes.BASE
            rows.append({'at': v.s.t, 'charge': sample[1], 'armed': v.s.armed,
                         'phase': m.phase.value})
        v.s = dataclasses.replace(v.s, battery=sample[1], battery_t=sample[0])
        poses.rows.append({'n': v.s.x, 'e': v.s.y})
        v.apply(m.step(v.s))
        if m.finished:
            break
    assert m.finished and v.s.landed and lost is not None
    assert m.failure.startswith('no battery reading for 5 s and no rate measured')
    # Enough was heard to be held to a drop's line.
    said, problems = drop_check.no_drop(drop_check.Trace(
        {'battery': rows, 'end': [{'t': v.s.t}]}, []))
    assert said and problems == []
    assert battery_routes.strayed(case, poses) == []
    poses.rows.append({'n': 0.0, 'e': -1.5})
    for wrong in (poses, None):
        assert battery_routes.strayed(case, wrong)[0].startswith('LEFT THE TAKEOFF POINT')
    assert battery_routes.strayed(battery_routes.cases()['away'], poses) == []


@pytest.fixture(scope='module')
def sawn(tmp_path_factory):
    """Fly `turns` as the drone does, on its steady drain; return its case, trace and poses."""
    tmp, case = tmp_path_factory.mktemp('turns'), battery_routes.cases()['turns']
    m, v, rows, poses = Mission(case['plan'], case['config']), SlowVehicle(), [], []
    for i in range(int(400 / DT)):
        s = v.s
        if i % int(1.0 / DT) == 0:
            sample = s.t, 1.0 - s.t / case['base']
            if m.phase in FLYING_PHASES and s.armed:
                rows.append({'k': 'battery', 'at': s.t, 'charge': sample[1], 'armed': True,
                             'phase': m.phase.value})
        v.s = s = dataclasses.replace(s, battery=sample[1], battery_t=sample[0])
        if i % 5 == 0:                     # four a second, as sim/truth_pose.py has them
            poses.append({'t': s.t, 'n': s.x, 'e': s.y, 'alt': -s.z, 'heading': s.heading,
                          'roll': 0.0, 'pitch': 0.0})
        out = m.step(s)
        rows += [{'k': kind, 't': s.t, **fields} for kind, fields in out.records]
        v.apply(out)
        if m.finished:
            break
    assert m.finished and v.s.landed and m.battery >= 0.15
    rows = [{'k': 'start', 't': 0.0}, *rows, {'k': 'end', 't': v.s.t}]
    (tmp / 'trace').write_text(''.join(json.dumps({'n': n, **r}) + '\n'
                                       for n, r in enumerate(rows)))
    (tmp / 'poses').write_text(''.join(json.dumps(p) + '\n' for p in poses))
    return (case, drop_check.read_trace(str(tmp / 'trace')),
            evaluate.TruePoses(str(tmp / 'poses')))


def _track(poses, trace, points, turn=True):
    """Return the poses with the way home replaced: through points, turning to each or not."""
    began, ended = trace.of('return')[0]['t'], trace.of('end')[0]['t']
    rows = [r for r in poses.rows if r['t'] < began]
    at, heading = (rows[-1]['n'], rows[-1]['e']), rows[-1]['heading']
    each, t = (ended - began - 1.0) / len(points), began
    for p in points:
        way = math.atan2(p[1] - at[1], p[0] - at[0]) if turn else heading
        for k in range(12):                # turns in the first half, flies in the second
            a, b = min(1.0, k / 5), max(0.0, (k - 5) / 6)
            rows.append({**rows[-1], 't': t + each * k / 12,
                         'n': at[0] + b * (p[0] - at[0]), 'e': at[1] + b * (p[1] - at[1]),
                         'heading': heading + a * math.remainder(way - heading, math.tau)})
        at, heading, t = p, way, t + each
    made = evaluate.TruePoses.__new__(evaluate.TruePoses)
    made.__dict__.update({**poses.__dict__, 'rows': rows})
    return made


def test_turns_is_judged_by_the_legs_flown_and_the_time_they_take(sawn):
    """AC12b, c: flown as planned it passes; nothing decided for the battery, no sudden drop."""
    case, trace, poses = sawn
    said, problems = battery_routes.judge_turns(case, trace, poses)
    print(said)
    assert problems == [] and '13 legs back' in said[0]
    assert not trace.of('budget') and drop_check.no_drop(trace)[1] == []
    assert battery_routes.judge_turns(case, trace, _track(poses, trace, case['then']))[1] == []


def test_a_way_home_with_legs_left_out_fails(sawn):
    """AC12c: straight home, any leg or two left out, another order, no turns: each fails."""
    case, trace, poses = sawn
    then = case['then']
    wrong = {'straight home': then[-1:],
             # The third review's: down the middle, turning at each as if it flew the legs.
             'down the middle': [(n, -1.5 + 0.1 * (e < -1)) for n, e in then[:-1]] + then[-1:]}
    wrong.update({f'without {i}': then[:i] + then[i + 1:] for i in range(len(then) - 1)})
    wrong.update({f'without {i}, {i + 1}': then[:i] + then[i + 2:] for i in range(len(then) - 2)})
    wrong['two the other way round'] = then[:4] + [then[5], then[4]] + then[6:]
    for name, points in wrong.items():
        _, problems = battery_routes.judge_turns(case, trace, _track(poses, trace, points))
        assert any(p.startswith('ANOTHER WAY') for p in problems), name
    _, problems = battery_routes.judge_turns(case, trace, _track(poses, trace, then, turn=False))
    assert any(p.startswith('ANOTHER WAY') for p in problems)


def test_turns_that_was_not_what_it_is_for_fails(sawn):
    """AC12c: the wait cut short, another leg, a turn for the battery, too slow, a false sum."""
    case, trace, poses = sawn
    hold, back = trace.of('hold')[0], trace.of('return')[0]

    def wrong(**kinds):
        return battery_routes.judge_turns(case, trace._replace(
            kinds={**trace.kinds, **kinds}), poses)[1]
    for want, kinds in (
            ('NOT WAITED OUT', {'hold': [{**hold, 't': hold['t'] + 10.0}]}),
            ('ANOTHER HOLD', {'hold': [{**hold, 'skill': 5}]}),
            ('ANOTHER HOLD', {'hold': [{**hold, 'why': 'held for a test'}]}),
            ('NO SUCH WAY HOME', {'hold': []}),
            ('NO SUCH WAY HOME', {'return': []}),
            ('ANOTHER DECISION', {'budget': [{'way': 'back', 'phase': 'hold', 't': 1.0}]}),
            ('LONGER THAN BUDGETED', {'return': [{**back, 'seconds': 50.0}]}),
            ('ANOTHER BUDGET', {'return': [{**back, 'seconds': 200.0}]})):
        assert any(p.startswith(want) for p in wrong(**kinds)), want


@pytest.mark.parametrize('name', ['away', 'hold'])
def test_no_turning_point_of_a_route_can_be_left_out_unseen(name, tmp_path):
    """Whatever the case, a way home that cuts a corner fails: its legs are long enough."""
    case, _, trace, poses = _flown(name, 0.1, tmp_path)
    began = trace.of('budget')[0]['t']
    timed = trace._replace(kinds={**trace.kinds, 'return': [{'t': began}]})
    assert not battery_routes.judge_route(case, trace, _track(poses, timed, case['then']))[1]
    for i in range(len(case['then']) - 1):
        points = case['then'][:i] + case['then'][i + 1:]
        assert battery_routes.judge_route(case, trace, _track(poses, timed, points))[1], (name, i)

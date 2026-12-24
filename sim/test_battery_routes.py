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
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, '..', 'src', 'wukong_flight', 'test')]

import battery_routes  # noqa: E402
import drop_check  # noqa: E402
import evaluate  # noqa: E402
import pytest  # noqa: E402
from test_mission import DT, FakeVehicle  # noqa: E402
from wukong_flight.mission import FLYING_PHASES, Mission  # noqa: E402

ROUTES = ['loop', 'hover', 'home', 'away', 'hold']


def _flown(name, late, tmp):
    """Fly a case, each change of the drain late by so much; return its trace and poses."""
    case = battery_routes.cases()[name]
    m, v, policy = Mission(case['plan'], case['config']), FakeVehicle(), battery_routes.Drain(case)
    left, rate, changes, rows, poses = 1.0, 1.0 / battery_routes.BASE, [], [], []
    for i in range(int(600 / DT)):
        s = v.s
        while changes and changes[0][0] <= s.t:
            rate = 1.0 / changes.pop(0)[1]
        if s.armed:
            left -= rate * DT
        if i % int(1.0 / DT) == 0:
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

#!/usr/bin/env python3
# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
Ask an AI engine Wukong's cases, and say whether it still gets them right.

    python3 sim/engine_check.py                          # the engine in use
    python3 sim/engine_check.py --engine gemini          # or gemini:<model>
    python3 sim/engine_check.py --engine gemini --repeat 3 --only photo,house

Run it before Wukong flies with another engine, or another model of the same
one. Every case (sim/engine_cases/cases.yaml) is asked through the code Wukong
flies with: ModelJudge for the gutter photos and where one home of a row ends,
ModelClassifier for what kind of house it is and what something measured is,
GutterPlanner and ModelPlanner for what the homeowner asked. The pictures are
from flights in the simulation; the answers expected, from the scenario's truth.
A case passes only if every answer is right, and in time where the flight waits
for it: the drone hovers while it asks what kind of house it is, or what
something is, and goes on without the answer after
MissionConfig.decide_timeout. A model's answers and their times vary from one
ask to the next, so --repeat 3 before relying on one. It needs the engine's API
key and costs some 39 requests a round, more than half of them with pictures.

Prints each case and a summary, writes results.json under --out (default
log/engine_check/<time>-<engine>), and exits 0 only if every case passed.
Then fly a few scenes with it in Gazebo (docs/DEV_SETUP.md).
"""

import argparse
from concurrent.futures import ThreadPoolExecutor
import dataclasses
from dataclasses import dataclass
import json
import math
import os
import sys
import time
from typing import Any, Callable, Dict, List, Optional, Sequence

from wukong_flight.mission import MissionConfig
from wukong_mission import llm
from wukong_mission.classify import from_answer, HouseKind, ModelClassifier, WhatIsIt
from wukong_mission.gutter_task import ABOVE_QUESTION, SEGMENT_QUESTION
from wukong_mission.judge import ModelJudge
from wukong_mission.planner import GutterPlanner, ModelPlanner, PlanningError
from wukong_mission.world import load_world
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
CASES = os.path.join(HERE, 'engine_cases', 'cases.yaml')
ROOT = os.path.dirname(HERE)
GROUPS = ('photo', 'house', 'boundary', 'request', 'plan', 'look')
QUESTIONS = {'above': ABOVE_QUESTION, 'level': SEGMENT_QUESTION}
TOLERANCE_M = 1.5      # a row unit's ends: a quarter of a 6.5 m unit
TOLERANCE_AT = 0.08    # where one home ends, as a share of the picture's width
M1_MAP = os.path.join(ROOT, 'src', 'wukong_mission', 'config', 'sim_house.yaml')
# Seconds the flight waits for an answer, by group: the house, and what something is, are
# asked hovering, as a decision. Photos and boundaries are judged in the background and
# plans before takeoff.
LIMIT_S = {'house': MissionConfig().decide_timeout, 'look': MissionConfig().decide_timeout}


@dataclass
class Result:
    group: str
    case: str
    ok: bool
    expected: str
    got: str
    worst: str = ''          # 'missed debris' for a dirty gutter answered clean, 'too slow'
    seconds: float = 0.0
    note: str = ''


def load_cases(path: str = CASES) -> dict:
    """Return the cases, image paths made absolute."""
    with open(path, encoding='utf-8') as f:
        cases = yaml.safe_load(f)
    base = os.path.dirname(os.path.abspath(path))
    for c in cases.get('photo', []) + cases.get('boundary', []) + cases.get('look', []):
        c['image'] = os.path.join(base, c['image'])
    for c in cases.get('house', []):
        c['images'] = [os.path.join(base, p) for p in c['images']]
    return cases


# -- what is right ----------------------------------------------------------------

def score_photo(case: dict, said: str) -> Result:
    expect = case['expect']
    worst = ''
    if expect == 'yes' and said == 'no':
        worst = 'missed debris'
    elif expect == 'no' and said == 'yes':
        worst = 'false alarm'
    return Result('photo', case['id'], said == expect, expect, said, worst)


def score_boundary(case: dict, at: Optional[float]) -> Result:
    expect = case['expect']
    if expect is None:
        ok = at is None
    else:
        ok = at is not None and abs(at - expect) <= TOLERANCE_AT
    show = (lambda v: 'none' if v is None else f'{v:.2f}')
    return Result('boundary', case['id'], ok, show(expect), show(at))


def _reading(front: Sequence[Sequence[float]], p: Sequence[float]) -> float:
    """Return the ruler's reading (m) at the point of the front nearest p."""
    (an, ae), (bn, be) = front
    length = math.hypot(bn - an, be - ae)
    return ((p[0] - an) * (bn - an) + (p[1] - ae) * (be - ae)) / length


def score_house(case: dict, ans: HouseKind) -> Result:
    """Kind; for a row also end_unit, and the unit's ends where they count (from_answer)."""
    want = case['expect']
    got = f'{ans.kind}'
    ok = ans.kind == want['kind']
    note = ans.notes
    if ok and want['kind'] == 'townhouse_row':
        front = case['front']
        c = from_answer(ans, (tuple(front[0]), tuple(front[1])))
        got += f', end unit {ans.end_unit}'
        if c.unit is None:
            ok, got = False, got + ', no unit read off the ruler'
        else:
            length = math.dist(front[0], front[1])
            clip = (lambda r: min(max(r, -2.0), length + 2.0))     # as from_answer clips
            want_r = sorted(clip(_reading(front, p)) for p in want['unit'])
            got_r = sorted(_reading(front, p) for p in c.unit)
            off = max(abs(a - b) for a, b in zip(want_r, got_r))
            got += f', unit {got_r[0]:.1f}..{got_r[1]:.1f} m on the ruler'
            note = f'expected {want_r[0]:.1f}..{want_r[1]:.1f} m, off by {off:.1f} m; ' + note
            ok = ans.end_unit == want['end_unit'] and off <= TOLERANCE_M
    expected = want['kind'] + (f', end unit {want["end_unit"]}' if 'end_unit' in want else '')
    return Result('house', case['id'], ok, expected, got, note=note)


def score_look(case: dict, ans: WhatIsIt) -> Result:
    """
    Score what the model said the outlined thing is: building, or not.

    Building counts only as the flight takes it, with medium or high confidence
    (HouseTask._what_it_is). Not a building, said a building so, narrows a margin.
    """
    taken = ans.kind == 'building' and ans.confidence in ('medium', 'high')
    got = f'{ans.kind} ({ans.confidence})'
    if case['expect'] == 'building':
        return Result('look', case['id'], taken, 'building', got, note=ans.notes)
    return Result('look', case['id'], not taken, 'not a building', got,
                  'narrowed a margin' if taken else '', note=ans.notes)


def score_request(case: dict, sides: Optional[List[str]]) -> Result:
    """Score the sides asked for; None is a refusal (no takeoff)."""
    expect = case['expect']
    if expect == 'refused':
        return Result('request', case['id'], sides is None, 'refused',
                      'refused' if sides is None else f'sides {sorted(sides)}')
    got = 'refused' if sides is None else f'sides {sorted(sides)}'
    return Result('request', case['id'], sides is not None and sorted(sides) == sorted(expect),
                  f'sides {sorted(expect)}', got)


# -- asking ----------------------------------------------------------------------

def ask_photo(engine: llm.Engine, case: dict, instruction: str) -> Result:
    v = ModelJudge(engine).judge(instruction, case['label'], QUESTIONS[case['view']],
                                 case['image'])
    r = score_photo(case, v.needs_attention)
    r.note = v.findings
    return r


class Watched:
    """An engine that remembers the error it raised: code that hides one still fails here."""

    def __init__(self, engine: llm.Engine) -> None:
        self.engine, self.error = engine, None

    def ask(self, *args: Any, **kwargs: Any) -> Any:
        """Ask the engine, keeping any LlmError."""
        try:
            return self.engine.ask(*args, **kwargs)
        except llm.LlmError as e:
            self.error = e
            raise


def ask_boundary(engine: llm.Engine, case: dict, instruction: str) -> Result:
    watched = Watched(engine)
    at, why = ModelJudge(watched).find_boundary(case['image'], case['home'])
    if watched.error is not None:      # find_boundary answers None, as for no boundary seen
        return Result('boundary', case['id'], False, str(case['expect']), 'error',
                      note=str(watched.error))
    r = score_boundary(case, at)
    r.note = why
    return r


def ask_house(engine: llm.Engine, case: dict, instruction: str) -> Result:
    try:
        ans = ModelClassifier(engine).classify(case['images'], case['aim'])
    except llm.LlmError as e:
        return Result('house', case['id'], False, case['expect']['kind'], 'error', note=str(e))
    return score_house(case, ans)


def ask_look(engine: llm.Engine, case: dict, instruction: str) -> Result:
    try:
        ans = ModelClassifier(engine).look(case['image'])
    except llm.LlmError as e:
        return Result('look', case['id'], False, case['expect'], 'error', note=str(e))
    return score_look(case, ans)


def ask_request(engine: llm.Engine, case: dict, instruction: str) -> Result:
    world = dataclasses.replace(load_world(M1_MAP), houses=(), search_radius=30.0)
    try:
        req = GutterPlanner(world, engine).request(case['say'])
    except PlanningError as e:
        r = score_request(case, None)
        r.note = str(e)
        return r
    except llm.LlmError as e:
        return Result('request', case['id'], False, str(case['expect']), 'error', note=str(e))
    r = score_request(case, list(req.sides))
    r.note = req.understood
    return r


def ask_plan(engine: llm.Engine, case: dict, instruction: str) -> Result:
    from wukong_flight.skills import TakePhoto
    try:
        plan = ModelPlanner(load_world(M1_MAP), engine).plan(case['say'], (0.0, 0.0))
    except (PlanningError, llm.LlmError) as e:
        return Result('plan', case['id'], False, 'a plan that passes the check', 'none',
                      note=str(e))
    photos = sum(isinstance(s, TakePhoto) for s in plan.skills)
    return Result('plan', case['id'], photos > 0, 'a plan that passes the check',
                  f'{len(plan.skills)} skills, {photos} photo(s), try {plan.attempts}',
                  note=plan.understood)


ASK: Dict[str, Callable[[llm.Engine, dict, str], Result]] = {
    'photo': ask_photo, 'house': ask_house, 'boundary': ask_boundary,
    'request': ask_request, 'plan': ask_plan, 'look': ask_look}


def in_time(r: Result, seconds: float, limit: Optional[float]) -> Result:
    """Return r timed: a right answer after the flight stopped waiting is a failure."""
    r.seconds = round(seconds, 1)
    if limit is not None and seconds > limit and r.ok:
        r.ok, r.worst = False, 'too slow'
        r.note = f'answered after {seconds:.1f} s; the flight waits {limit:g} s'
    return r


def run(engine: llm.Engine, cases: dict, groups: Sequence[str] = GROUPS, repeat: int = 1,
        jobs: int = 4, say: Callable[[str], None] = print) -> List[Result]:
    """Ask every case of groups repeat times; return the results in case order."""
    work = [(g, c) for g in groups for c in cases.get(g, []) for _ in range(repeat)]

    def one(item):
        g, c = item
        t0 = time.monotonic()
        try:
            r = ASK[g](engine, c, cases.get('instruction', ''))
        except Exception as e:  # noqa: B902 - a bug or an SDK error fails only this case
            r = Result(g, c['id'], False, '?', 'error', note=f'{type(e).__name__}: {e}')
        r = in_time(r, time.monotonic() - t0, LIMIT_S.get(g))
        say(f'  {"ok  " if r.ok else "FAIL"} {g:<8} {r.case:<44} expected {r.expected}; '
            f'got {r.got}, {r.seconds:.0f} s' + (f'  [{r.worst.upper()}]' if r.worst else ''))
        return r

    with ThreadPoolExecutor(max_workers=max(1, jobs)) as pool:
        return list(pool.map(one, work))


def summary(results: Sequence[Result]) -> List[str]:
    """Return one line per group, then the verdict."""
    lines = []
    for g in GROUPS:
        rs = [r for r in results if r.group == g]
        if not rs:
            continue
        cases = sorted({r.case for r in rs})
        failed = sorted({r.case for r in rs if not r.ok})
        times = sorted(r.seconds for r in rs)
        limit = f' (the flight waits {LIMIT_S[g]:g})' if g in LIMIT_S else ''
        lines.append(f'{g:<9} {len(cases) - len(failed)}/{len(cases)} cases right, '
                     f'{times[len(times) // 2]:.0f} s median, {times[-1]:.0f} s slowest{limit}'
                     + (f'; failed: {", ".join(failed)}' if failed else ''))
    missed = sorted({r.case for r in results if r.worst == 'missed debris'})
    if missed:
        lines.append(f'MISSED DEBRIS (a dirty gutter answered clean): {", ".join(missed)}')
    narrowed = sorted({r.case for r in results if r.worst == 'narrowed a margin'})
    if narrowed:
        lines.append(f'NARROWED A MARGIN (not a building said to be one): {", ".join(narrowed)}')
    slow = sorted({r.case for r in results if r.worst == 'too slow'})
    if slow:
        lines.append(f'TOO SLOW (right, after the flight stopped waiting): {", ".join(slow)}')
    ok = all(r.ok for r in results)
    lines.append('PASS: every case right, in time' if ok else 'FAIL: not every case right in time')
    return lines


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--engine', default=None, metavar='NAME[:MODEL]',
                    help=f'one of {", ".join(llm.ENGINES)} (default: {llm.ENGINE_VARIABLE}, '
                         f'else {llm.DEFAULT_ENGINE})')
    ap.add_argument('--model', default=None, help="the engine's model (default: its own)")
    ap.add_argument('--repeat', type=int, default=1, help='ask every case this many times')
    ap.add_argument('--only', default=','.join(GROUPS),
                    help=f'groups to ask, comma-separated: {", ".join(GROUPS)}')
    ap.add_argument('--jobs', type=int, default=4, help='questions asked at once')
    ap.add_argument('--cases', default=CASES)
    ap.add_argument('--out', default=None)
    a = ap.parse_args(argv)
    groups = [g.strip() for g in a.only.split(',') if g.strip()]
    unknown = sorted(set(groups) - set(GROUPS))
    if unknown:
        ap.error(f'unknown group(s): {", ".join(unknown)}')
    try:
        engine = llm.make_engine(a.engine, a.model)
    except llm.LlmError as e:
        print(f'[engine_check] {e}', file=sys.stderr)
        return 2
    name = llm.describe(engine)
    out = a.out or os.path.join(ROOT, 'log', 'engine_check',
                                time.strftime('%Y%m%d-%H%M%S') + '-' + name.replace(':', '-'))
    cases = load_cases(a.cases)
    print(f'[engine_check] {name}: {", ".join(groups)}, each asked {a.repeat} time(s)')
    t0 = time.monotonic()
    results = run(engine, cases, groups, a.repeat, a.jobs)
    lines = summary(results)
    print(f'\n[engine_check] {name}, {time.monotonic() - t0:.0f} s')
    for line in lines:
        print('  ' + line)
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, 'results.json'), 'w', encoding='utf-8') as f:
        json.dump({'engine': name, 'repeat': a.repeat, 'groups': groups, 'summary': lines,
                   'results': [dataclasses.asdict(r) for r in results]}, f, indent=1,
                  ensure_ascii=False)
    print(f'  details: {os.path.join(out, "results.json")}')
    return 0 if all(r.ok for r in results) else 1


if __name__ == '__main__':
    sys.exit(main())

#!/usr/bin/env python3
# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
Judge a flight with no fault and no model (AC13 of docs/designs/sudden-battery-drop.md).

    OFFLINE=1 ./scripts/eval_m2.sh basic tree_corner
    python3 sim/plain_check.py log/eval_m2/<run>/basic

Nothing the drone does for a sudden drop may change such a flight. sim/evaluate.py cannot
pass it, as no photo was judged. So this takes that script's measures and excuses two
things, each listed: a photo not judged because there was no model, and a piece where by
the scene's truth no gutter hangs at all. An excuse never fills a gap: what had to be
photographed is measured from the photos' true poses. Besides, by the true poses, the
margins from takeoff to the ground; no drop told, by the mission or by its samples; and
the time of the decisions and of the survey, against flights from before.
"""
import argparse
import json
import os
import re
import sys
from typing import List, Optional, Sequence, Tuple

import drop_check
import evaluate
import fault_check

# s: the longest decision, half as long again as in 20261222-110322 and -104538, and the
# survey without its decisions, 10% longer than in 20261223-214326.
BOUNDS = {'basic': (6.75, 472.0), 'tree_corner': (21.0, 640.0)}
TOOK = re.compile(r'decide "[^"]*" took ([\d.]+) s')
SKILL = re.compile(r'\]: skill \d+/\d+: ')


def pieces(report: dict, truth: dict, poses: evaluate.TruePoses
           ) -> Tuple[List[str], List[str]]:
    """Return (what was excused and measured, what is wrong) of the photos and the report."""
    said, problems = [], []
    rows, found, _ = evaluate.evaluate(report, truth, poses)
    problems += found
    told = [p for p in report.get('photos', []) if p.get('extra', {}).get('from')]
    assert len(told) == len(rows)            # evaluate gives a row for each, in order
    unjudged, nothing = 0, []
    for p, (name, k, expected, answer, ok, why) in zip(told, rows):
        x = p['extra']
        photo = answer not in evaluate.NOT_INSPECTED
        if photo and (poses.at(x.get('t')) is None or not (x.get('columns') and x.get('rows'))):
            problems.append(f'NO POSE OR CROP: {name} segment {k}: what the photo shows cannot '
                            'be told')
            continue
        if answer == 'skipped' and not p.get('findings'):
            problems.append(f'NO REASON: {name} segment {k} is not inspected, and why is not '
                            'said')
        if ok:
            continue
        if expected != '-' and answer == 'unclear' and why.endswith(fault_check.OFFLINE):
            unjudged += 1
        elif expected == '-' and not evaluate.claimed(x, truth['gutters']):
            nothing.append(f'{name} segment {k} ({answer})')
        else:
            problems.append(f'WRONG: {name} segment {k}: {answer}: {why[:90]}')
    if not any(p['needs_attention'] not in evaluate.NOT_INSPECTED for p in told):
        problems.append('NOTHING PHOTOGRAPHED')
    said.append(f'excused: {unjudged} photo(s) not judged (no model); where the scene has no '
                f'gutter: {", ".join(nothing) or "none"}')
    return said, problems


def times(lines: Sequence[str], scene: str) -> Tuple[List[str], List[str]]:
    """Hold the decisions and the survey to the times of the flights before (BOUNDS)."""
    if scene not in BOUNDS:
        return [], [f'NO BOUNDS for {scene}: nothing to compare its times with']
    began = next((k for k, x in enumerate(lines) if '-> running' in x), None)
    done = next((k for k, x in enumerate(lines) if 'survey done' in x), None)
    after = None if done is None else next(
        (k for k in range(done, len(lines)) if SKILL.search(lines[k])), None)
    if began is None or after is None:
        return [], ['NO TIMES: the log does not show the survey from its start to its end']
    a, b = (fault_check.STAMP.search(lines[k]) for k in (began, after))
    if a is None or b is None:
        return [], ['NO TIMES: the survey begins or ends on a line with no time']
    every = [float(m.group(1)) for m in map(TOOK.search, lines) if m]
    if not every:
        return [], ['NO TIMES: the log shows no decision']
    survey = float(b.group(1)) - float(a.group(1)) - sum(
        float(m.group(1)) for m in map(TOOK.search, lines[began:after]) if m)
    longest, limit = max(every), BOUNDS[scene]
    problems = []
    if longest > limit[0]:
        problems.append(f'SLOW: a decision took {longest:.1f} s (at most {limit[0]:g})')
    if survey > limit[1]:
        problems.append(f'SLOW: the survey took {survey:.0f} s (at most {limit[1]:.0f})')
    return [f'{len(every)} decision(s), the longest {longest:.1f} s (at most {limit[0]:g}); the '
            f'survey {survey:.0f} s without them (at most {limit[1]:.0f})'], problems


def judge(report: dict, truth: dict, poses: Optional[evaluate.TruePoses],
          lines: Sequence[str], world: str, trace: Optional[drop_check.Trace]
          ) -> Tuple[List[str], List[str]]:
    """
    Return (what was measured, what failed).

    trace: the flight's own; None leaves the drop out (a flight older than the trace).
    """
    lines = list(lines)
    gaps = fault_check.uncovered(poses, lines)
    if poses is None or not poses.rows:
        return [], gaps
    said, problems = [], gaps
    for s, p in (pieces(report, truth, poses),
                 drop_check.built(drop_check.Scene(truth, world), poses.rows),
                 drop_check.no_drop(trace) if trace is not None else ([], []),
                 times(lines, truth['name'])):
        said += s
        problems += p
    return said, problems


def read(run: str) -> tuple:
    """Return judge's arguments for a scene's directory of an eval run."""
    with open(os.path.join(run, 'mission', 'report.json'), encoding='utf-8') as f:
        report = json.load(f)
    with open(os.path.join(run, 'truth.json'), encoding='utf-8') as f:
        truth = json.load(f)
    path = os.path.join(run, 'truth_poses.jsonl')
    poses = evaluate.TruePoses(path) if os.path.isfile(path) else None
    with open(os.path.join(run, 'run_task.log'), encoding='utf-8', errors='replace') as f:
        lines = f.read().splitlines()
    world = os.path.join(fault_check.GENERATED, truth['name'], f'wukong_{truth["name"]}.sdf')
    trace = drop_check.read_trace(os.path.join(run, 'mission', 'flight_trace.jsonl'))
    return report, truth, poses, lines, world, trace


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('run', help="a scene's directory of an eval run")
    said, problems = judge(*read(ap.parse_args(argv).run))
    for line in said + problems:
        print(line)
    print('no fault: ' + ('PASS' if not problems else f'FAIL ({len(problems)} problem(s))'))
    return 0 if not problems else 1


if __name__ == '__main__':
    sys.exit(main())

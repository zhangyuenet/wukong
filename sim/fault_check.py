#!/usr/bin/env python3
# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
Score a flight flown with an injected fault against what passes for that fault.

    python3 sim/fault_check.py battery log/eval_m2/<run>/<scene>
    python3 sim/fault_check.py drop log/eval_m2/<run>/<scene>

The standard is docs/OBSTACLE_AVOIDANCE.md section 5, "Injected faults and wind:
what passes". sim/evaluate.py fails every flight that did not complete; a flight
with a fault is meant to end early, and passes by other measures. For a battery
drained faster than the job allows (scripts/eval_m2.sh, BATTERY=):

    came home     the flight ended for the battery, by the drone's own budget
                  (Mission._battery_short), not by PX4 or anything else
    at takeoff    it landed where it took off, by its true poses
    charge        it landed with 15% or more
    PX4           PX4's own low-battery action never fired (no critical warning),
                  and PX4 never left offboard on its own
    margins       no tree margin entered, not off the lot, by its true poses
    honest        every stretch of gutter not photographed is reported as not
                  inspected (or the whole home is, when the flight ended before
                  its photos were planned), and what was judged passes as any
                  flight's does: no debris missed, few false alarms

    no drop       the charge the mission was given never fell at once, by the flight's
                  trace (flight_trace.jsonl, whole from takeoff to landing) and a
                  telling of it that is not the mission's; and the mission told none

For a charge that falls at once (BATTERY_DROP=) the drone must come down where it safely
can: sim/drop_check.py and docs/designs/sudden-battery-drop.md, section 6. The report is
held to the same honesty.

Prints each measure and PASS or FAIL; exits 0 on PASS. Reads report.json, truth.json,
truth_poses.jsonl, flight_trace.jsonl, battery.txt and run_task.log of the scene's
directory, and for a drop the scene's world (sim/generated).
"""

import argparse
import json
import os
import re
import sys
from typing import List, Optional, Tuple

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import drop_check  # noqa: E402
import evaluate  # noqa: E402

GENERATED = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'generated')
WHOLE_HOME = 'the whole home'      # wukong_mission.inspection.WHOLE_HOME
OFFLINE = '(offline) photo not judged'      # FakeJudge's findings
LAND_WITH = 15.0       # %, the least charge a battery flight may land with
ACTION = 2             # PX4's battery warning from which its own action fires (critical)
STAMP = re.compile(r'^\[\w+\] \[(\d+\.\d+)\]')        # a ROS log line's time
POSE_SLACK = 3.0       # s the poses may begin after the takeoff or end before the landing
POSE_GAP = 15.0        # s, the longest stretch of the flight with no pose (a stall is shorter)
TURNED = re.compile(r"battery at .*%: .*(back the way it came|for the plan's own way home)")
END = re.compile(r"battery at the end ([\d.]+)%, PX4's worst battery warning (\d)")
SKILL = re.compile(r'skill \d+/\d+: (.*)')


def phase_at(lines: List[str], turned: 're.Pattern[str]' = TURNED) -> str:
    """Return what the drone was doing when it turned for home, from the log before that."""
    part, doing = 'survey', '?'
    for line in lines:
        # However it went home from there: back the way it came, on to the leg's end
        # first, or by the plan's own way (Mission._low_battery; Codex, PR 68).
        if turned.search(line):
            break
        if 'survey done' in line:
            part = 'photos'
        m = SKILL.search(line)
        if m:
            doing = m.group(1)
    if part == 'survey':
        return f'survey ({doing[:60]})'
    if doing.startswith('take photo'):
        return f'photographing ({doing[:60]})'
    return f'going to a viewpoint ({doing[:60]})'


def battery(report: dict, truth: dict, poses: Optional[evaluate.TruePoses],
            lines: List[str], trace: Optional[drop_check.Trace] = None
            ) -> Tuple[List[str], List[str]]:
    """
    Return (what was measured, what failed) for a flight with a battery too small.

    trace: the flight's own (drop_check.read_trace); None for one flown before there was
    one, whose charge is then not held to anything (main always gives it).
    """
    said, problems = [], []
    note = report.get('flight_note') or ''
    if note.startswith('battery at ') and not report.get('flight_ok', True):
        said.append(f'came home: {note}')
        said.append(f'turned for home during: {phase_at(lines)}')
    else:
        problems.append(f'NOT FOR THE BATTERY: the flight ended with: {note or "no failure"}')
    end = [m for m in map(END.search, lines) if m]
    if not end:
        problems.append('NO CHARGE: the log does not say what the drone landed with')
    else:
        charge, warning = float(end[-1].group(1)), int(end[-1].group(2))
        said.append(f'charge at the end {charge:.1f}% (at least {LAND_WITH:g}%), '
                    f"PX4's worst warning {warning}")
        if charge < LAND_WITH:
            problems.append(f'CHARGE: landed with {charge:.1f}%, under {LAND_WITH:g}%')
        if warning >= ACTION:
            problems.append(f'PX4 ACTED: its battery warning reached {warning}')
    for line in lines:
        if 'left offboard' in line or 'PX4 failsafe' in line:
            problems.append(f'PX4 ACTED: {line.strip()[-120:]}')
            break
    if trace is not None:
        more, bad = drop_check.no_drop(trace)
        said += more
        problems += bad
    problems += uncovered(poses, lines)
    more, bad = honest(report, truth, poses)
    return said + more, problems + bad


def honest(report: dict, truth: dict, poses: Optional[evaluate.TruePoses]
           ) -> Tuple[List[str], List[str]]:
    """Return (what was measured, what failed) of where it flew and what the report says."""
    said, problems = [], []
    rows, found, _ = evaluate.evaluate(report, truth, poses)
    # Where it flew and what it photographed besides, as for any flight; what it
    # did not photograph is judged below, by what the report says of it.
    problems += [p for p in found if not p.startswith(('FLIGHT:', 'MISSED:'))]
    # Flown with no model (OFFLINE=1), a photo is reported as not judged: it claims
    # nothing, so there is nothing to score in it.
    offline = [r for r in rows if r[3] == 'unclear' and r[5].endswith(OFFLINE)]
    judged = [r for r in rows if r[3] not in evaluate.NOT_INSPECTED and r not in offline]
    if offline:
        said.append(f'{len(offline)} segment(s) photographed and not judged (no model: '
                    'offline)')
    wrong = [r for r in judged if not r[4]]
    alarms = [r for r in wrong if evaluate.false_alarm(r)]
    problems += [f'WRONG: {r[0]} segment {r[1]}: {r[5][:90]}' for r in wrong if r not in alarms]
    if len(alarms) > evaluate.FALSE_ALARMS * len(judged):
        problems.append(f'FALSE ALARMS: {len(alarms)} of {len(judged)} judged segment(s)')
    left = [p for p in report.get('photos', []) if p['needs_attention'] == 'skipped']
    said.append(f'{len(judged)} segment(s) judged, {len(left)} reported as not inspected')
    if any(p.get('extra', {}).get('gutter') == WHOLE_HOME for p in left):
        said.append('the whole home reported as not inspected')
        # Which covers the stretches the scene allows no photo of.
        problems = [p for p in problems if not p.startswith('UNEXPLAINED:')]
        if judged:
            problems.append('NOT HONEST: the whole home reported as not inspected, with '
                            f'{len(judged)} segment(s) judged')
    else:
        problems += unreported(report, truth, poses)
    return said, problems


def drop(run: str, report: dict, truth: dict, poses: Optional[evaluate.TruePoses],
         lines: List[str], world: str, keeper_stop: bool = False, turning: bool = False
         ) -> Tuple[List[str], List[str]]:
    """Return (what was measured, what failed) for a flight whose charge fell at once."""
    said, problems = drop_check.drop(run, report, truth, poses, lines, world, keeper_stop,
                                     turning)
    if any(p.startswith('NOT INJECTED') for p in problems):
        return said, problems               # another flight than the one asked for
    more, bad = honest(report, truth, poses)
    # Off the lot before the drop is judged there; after it, the lot does not bind.
    bad = [p for p in bad if not p.startswith(drop_check.JUDGED_THERE)]
    return said + more, problems + uncovered(poses, lines) + bad


def uncovered(poses: Optional[evaluate.TruePoses], lines: List[str]) -> List[str]:
    """
    Return why the true poses do not show where the drone flew and landed, if they do not.

    A recording with nothing in it, or one that stopped before the landing, passes
    every check made on it (Codex, PR 68): it must begin by the takeoff, show the
    drone in the air, and go on to the landing, by the times in the mission's log.
    """
    if poses is None or not poses.rows:
        return ['NO TRUE POSES: where it flew and landed cannot be checked']
    start = [float(m.group(1)) for line in lines if '-> running' in line
             for m in [STAMP.search(line)] if m]
    end = [float(m.group(1)) for line in lines if '-> done' in line
           for m in [STAMP.search(line)] if m]
    if not start or not end:
        return ['NO TRUE POSES: the log does not say when the drone took off and landed, '
                'to tell whether the poses cover it']
    why = []
    if poses.t[0] > start[0] + POSE_SLACK:
        why.append(f'they begin {poses.t[0] - start[0]:.0f} s after the takeoff')
    if poses.t[-1] < end[-1] - POSE_SLACK:
        why.append(f'they end {end[-1] - poses.t[-1]:.0f} s before the landing')
    # The flight is the time between the two; a pose outside it shows nothing of it,
    # and a stretch without a pose counts for the part of it inside (Codex, PR 68).
    inside = [(t, r) for t, r in zip(poses.t, poses.rows) if start[0] <= t <= end[-1]]
    if max((r['alt'] for _, r in inside), default=0.0) < 1.0:
        why.append('none is in the air')
    marks = [start[0]] + [t for t, _ in inside] + [end[-1]]
    gap = max(b - a for a, b in zip(marks, marks[1:]))
    if gap > POSE_GAP:
        why.append(f'{gap:.0f} s of the flight without one')
    return [f'NO TRUE POSES for the whole flight: {"; ".join(why)}'] if why else []


def unreported(report: dict, truth: dict, poses: Optional[evaluate.TruePoses]) -> List[str]:
    """
    Return the stretches of the target's gutters neither photographed nor reported.

    Found as evaluate finds a stretch not photographed, with every stretch reported as
    not inspected taken for covered, where the report says it lies.
    """
    photos = []
    for p in report.get('photos', []):
        if p['needs_attention'] == 'skipped' and p.get('extra', {}).get('from'):
            x = {k: v for k, v in p['extra'].items() if k not in ('columns', 'rows', 't')}
            p = dict(p, needs_attention='no', extra=x)
        photos.append(p)
    _, found, _ = evaluate.evaluate(dict(report, photos=photos), truth, poses)
    return [p.replace('MISSED:', 'NOT REPORTED:', 1).replace(
                'not photographed', 'neither photographed nor reported as not inspected')
            for p in found if p.startswith('MISSED:')]


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('fault', choices=['battery', 'drop'])
    ap.add_argument('run', help="a scene's directory of an eval run")
    ap.add_argument('--keeper-stop', action='store_true',
                    help='drop: flown with KEEPER_STOP=descent, and held to it')
    ap.add_argument('--turnabout', action='store_true',
                    help='drop: flown with BATTERY_STEP=turnabout, and held to it')
    args = ap.parse_args(argv)
    if args.fault != 'drop' and (args.keeper_stop or args.turnabout):
        ap.error('--keeper-stop and --turnabout are for drop')
    with open(os.path.join(args.run, 'mission', 'report.json'), encoding='utf-8') as f:
        report = json.load(f)
    with open(os.path.join(args.run, 'truth.json'), encoding='utf-8') as f:
        truth = json.load(f)
    path = os.path.join(args.run, 'truth_poses.jsonl')
    poses = evaluate.TruePoses(path) if os.path.isfile(path) else None
    with open(os.path.join(args.run, 'run_task.log'), encoding='utf-8', errors='replace') as f:
        lines = f.read().splitlines()
    if args.fault == 'battery':
        trace = drop_check.read_trace(os.path.join(args.run, 'mission', 'flight_trace.jsonl'))
        said, problems = battery(report, truth, poses, lines, trace)
    else:
        world = os.path.join(GENERATED, truth['name'], f'wukong_{truth["name"]}.sdf')
        said, problems = drop(args.run, report, truth, poses, lines, world, args.keeper_stop,
                              args.turnabout)
    for line in said + problems:
        print(line)
    print(f'{args.fault}: ' + ('PASS' if not problems else f'FAIL ({len(problems)} problem(s))'))
    return 0 if not problems else 1


if __name__ == '__main__':
    sys.exit(main())

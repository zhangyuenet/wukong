#!/usr/bin/env python3
# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
Score a flight flown with an injected fault against what passes for that fault.

    python3 sim/fault_check.py battery log/eval_m2/<run>/<scene>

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

For a charge that falls at once (BATTERY_DROP=, a pack's fault), `drop` in place of
`battery`: the way home may no longer be covered, and the drone then comes down at the
first place on its way that it found open below (Mission._land_short). The same
measures, but:

    where         it landed at the takeoff point, or said that it came down short of
                  it and where; then, by its true poses, it ended within 2 m of the
                  place it named, on the ground (not on a roof or in a tree), and no
                  nearer than 1 m to the house
    charge        it landed with charge left; PX4's warning may be critical

Prints each measure and PASS or FAIL; exits 0 on PASS. Reads report.json,
truth.json, truth_poses.jsonl and run_task.log of the scene's directory.
"""

import argparse
import json
import os
import re
import sys
from typing import List, Optional, Tuple

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import evaluate  # noqa: E402

WHOLE_HOME = 'the whole home'      # wukong_mission.inspection.WHOLE_HOME
OFFLINE = '(offline) photo not judged'      # FakeJudge's findings
LAND_WITH = 15.0       # %, the least charge a battery flight may land with
ACTION = 2             # PX4's battery warning from which its own action fires (critical)
STAMP = re.compile(r'^\[\w+\] \[(\d+\.\d+)\]')        # a ROS log line's time
POSE_SLACK = 3.0       # s the poses may begin after the takeoff or end before the landing
POSE_GAP = 15.0        # s, the longest stretch of the flight with no pose (a stall is shorter)
TURNED = re.compile(r"battery at .*%: .*(back the way it came|for the plan's own way home"
                    r'|down short of it)')
SHORT = re.compile(r'down short of it, .* at N (-?[\d.]+) E (-?[\d.]+), a place')
RETURNING = 3.0        # s on its way home before a fall, for the fall to be on the return
HOUSE_CLEAR = 1.0      # m, the least a place come down at may lie from the house
END = re.compile(r"battery at the end ([\d.]+)%, PX4's worst battery warning (\d)")
SKILL = re.compile(r'skill \d+/\d+: (.*)')


def phase_at(lines: List[str]) -> str:
    """
    Return what the drone was doing when it turned for home, from the log before that.

    Where it came down short of home (a sudden drop), what it was doing when the
    charge fell: on its way home already ('return') if it had turned for home
    RETURNING s or more before. Sooner than that, the budget only spoke first of the
    same fall, a step or two before the charge was too low for the way home.
    """
    part, doing = 'survey', '?'
    said = [float(m.group(1)) for line in lines if 'down short of it' in line
            for m in [STAMP.search(line)] if m]
    for line in lines:
        # However it went home from there: back the way it came, on to the leg's end
        # first, or by the plan's own way (Mission._low_battery; Codex, PR 68).
        if TURNED.search(line):
            m = STAMP.search(line)
            if ('down short of it' not in line and said and m
                    and said[0] - float(m.group(1)) >= RETURNING):
                part = 'return'
                continue
            break
        if 'survey done' in line:
            part = 'photos'
        m = SKILL.search(line)
        if m:
            doing = m.group(1)
    if part == 'return':
        return f'return ({doing[:60]})'
    if part == 'survey':
        return f'survey ({doing[:60]})'
    if doing.startswith('take photo'):
        return f'photographing ({doing[:60]})'
    return f'going to a viewpoint ({doing[:60]})'


def came_down(note: str, poses: Optional[evaluate.TruePoses], scene: str) -> List[str]:
    """
    Return what is wrong with where a flight that came down short of home ended.

    By its true poses: within HOME_TOLERANCE of the place its note names (the
    estimate drifts as on any flight), on the ground the takeoff point lies on, and
    HOUSE_CLEAR or more from the scene's house on the way down. The trees' margins
    and the lot are measured on all of the flight, the way down too (evaluate).
    """
    m = SHORT.search(note)
    if m is None:
        return ['WHERE: the note does not name the place it came down at']
    if poses is None or not poses.rows:
        return []                               # uncovered() says so
    import math
    import numpy as np
    import raycast
    first, last = poses.rows[0], poses.rows[-1]
    n, e = float(m.group(1)), float(m.group(2))
    out = []
    off = math.hypot(last['n'] - n, last['e'] - e)
    if off > evaluate.HOME_TOLERANCE:
        out.append(f'WHERE: ended at N {last["n"]:.1f} E {last["e"]:.1f}, {off:.1f} m from the '
                   f'place it named, N {n:.1f} E {e:.1f} (tolerance '
                   f'{evaluate.HOME_TOLERANCE:g} m)')
    up = last['alt'] - first['alt']
    if abs(up) > evaluate.GROUND_TOLERANCE:
        out.append(f'NOT ON THE GROUND: ended {up:.1f} m above where it took off, at '
                   f'N {last["n"]:.1f} E {last["e"]:.1f}')
    world = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'generated', scene,
                         f'wukong_{scene}.sdf')
    if not os.path.isfile(world):
        return out + [f'NO SCENE: {world} is not there to measure the house from']
    tris = raycast.load_triangles(world, skip_debris=True)
    down = [r for r in poses.rows if r['t'] >= last['t'] - 120.0
            and math.hypot(r['n'] - last['n'], r['e'] - last['e']) < evaluate.HOME_TOLERANCE]
    d = raycast.mesh_distance(np.array([(r['e'], r['n'], r['alt']) for r in down]), tris)
    if float(d.min()) < HOUSE_CLEAR:
        r = down[int(d.argmin())]
        out.append(f'TOO CLOSE: {float(d.min()):.1f} m from the house on the way down, at '
                   f'N {r["n"]:.1f} E {r["e"]:.1f} alt {r["alt"]:.1f} (at least '
                   f'{HOUSE_CLEAR:g} m)')
    return out


def battery(report: dict, truth: dict, poses: Optional[evaluate.TruePoses],
            lines: List[str], drop: bool = False, scene: str = ''
            ) -> Tuple[List[str], List[str]]:
    """
    Return (what was measured, what failed) for a flight with a battery too small.

    drop: the charge fell at once; the flight may end short of home (the module's
    docstring). scene: its name, to measure the house from.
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
        if charge < (0.5 if drop else LAND_WITH):
            problems.append(f'CHARGE: landed with {charge:.1f}%, under {LAND_WITH:g}%'
                            if not drop else f'CHARGE: landed with none left ({charge:.1f}%)')
        if warning >= ACTION and not drop:
            problems.append(f'PX4 ACTED: its battery warning reached {warning}')
    for line in lines:
        if 'left offboard' in line or 'PX4 failsafe' in line:
            problems.append(f'PX4 ACTED: {line.strip()[-120:]}')
            if drop and end and int(end[-1].group(2)) >= ACTION:
                # Under PX4's own critical level its battery action flies the drone
                # (COM_LOW_BAT_ACT), and the mission does not contest it: a fall that
                # deep is PX4's case, not the one measured here. Still no pass.
                problems.append("PX4'S CASE: the charge fell under PX4's critical level "
                                f'({float(end[-1].group(1)):.1f}% at the end) and its own '
                                'battery action took the drone over')
            break
    problems += uncovered(poses, lines)
    rows, found, _ = evaluate.evaluate(report, truth, poses)
    # Where it flew and what it photographed besides, as for any flight; what it
    # did not photograph is judged below, by what the report says of it.
    problems += [p for p in found if not p.startswith(('FLIGHT:', 'MISSED:'))]
    if drop and 'down short of it' in note:
        # Meant to end away from home: where it ended is measured on its own.
        problems = [p for p in problems if not p.startswith('NOT BACK:')]
        where = came_down(note, poses, scene)
        problems += where
        if not where and poses is not None and poses.rows:
            last = poses.rows[-1]
            said.append(f'came down short of home at N {last["n"]:.1f} E {last["e"]:.1f}, by '
                        f'its true poses: on the ground, at the place it named, clear of '
                        f'the house')
    elif drop:
        said.append('the charge covered the way home: landed at the takeoff point')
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
    args = ap.parse_args(argv)
    with open(os.path.join(args.run, 'mission', 'report.json'), encoding='utf-8') as f:
        report = json.load(f)
    with open(os.path.join(args.run, 'truth.json'), encoding='utf-8') as f:
        truth = json.load(f)
    path = os.path.join(args.run, 'truth_poses.jsonl')
    poses = evaluate.TruePoses(path) if os.path.isfile(path) else None
    with open(os.path.join(args.run, 'run_task.log'), encoding='utf-8', errors='replace') as f:
        lines = f.read().splitlines()
    said, problems = battery(report, truth, poses, lines, drop=args.fault == 'drop',
                             scene=os.path.basename(os.path.normpath(args.run)))
    for line in said + problems:
        print(line)
    print(f'{args.fault}: ' + ('PASS' if not problems else f'FAIL ({len(problems)} problem(s))'))
    return 0 if not problems else 1


if __name__ == '__main__':
    sys.exit(main())

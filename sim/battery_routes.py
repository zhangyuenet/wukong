#!/usr/bin/env python3
# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
Fly the ways home a short battery can take, with plain plans, and score each flight.

    python3 sim/battery_routes.py fly loop              # in a running simulation
    python3 sim/battery_routes.py score loop RUN_DIR    # run.log, truth_poses.jsonl,
                                                       # flight_trace.jsonl
    ./scripts/eval_battery_routes.sh                    # every case, simulation and all

A gutter inspection turns for home in its survey or among its photos, where the
way home is the way it came. The other ways (docs/OBSTACLE_AVOIDANCE.md, L5,
"How the budget is kept") need the charge to fall at a place an inspection is
rarely at, so each is flown here with a plan of a few legs over the open ground
south of the takeoff point, 5 m up, and the simulated charge made to fall fast
(scripts/sim.sh, SIM_BAT_DRAIN) when the plan reaches that place. Fast is no faster than
what a drain is: a charge that falls at once is another fault, told by its own rule
(docs/designs/sudden-battery-drop.md, 4.4), and it would take the flight from the budget.
So the charge is brought near the budget's line before that place, by the margin the
mission itself reckons (Drain); what it then decides is judged without it:

    loop   on a leg that ends at a point passed earlier, with a hover after it:
           the leg is flown out and the way back taken from its end
    hover  in a hover with only the plan's return after it: the hover is left and
           the plan's return flown
    home   on the plan's last leg home: nothing is turned, the plan is flown out
    away   on a last leg that goes further out before the plan's return: back
           the way it came, at once
    hold   holding for the pilot after a leg home timed out: the wait is cut
           short and the way back flown
    turns  thirteen legs of 3 to 4 m that turn about, the last timed
           out; a steady drain on which the pilot's wait is flown out whole; then back the
           way it came, thirteen legs that turn about, in the time budgeted for it
    blind  the reading stops in a long hover, 4% of a charge before the budget's line,
           on a battery of 400 s that drains steadily: the drone turns by the
           charge reckoned from the last reading, before 30 s of silence send it
    early  the reading stops over the takeoff point, before the flight has measured a
           rate of its own: down there 5 s after the last sample, not off on a guessed one
    ground no reading from before the start: the drone is not armed

score: what the mission's log must say for the case; the first decision for the battery
made in the phase and on the leg the case is about, the drone truly there, and the way
flown from there the one expected, by its true poses; no sudden drop in the charge the
mission was given (sim/drop_check.py); landed where it took off, by true poses that cover
the flight; 15% or more at the end; PX4's battery warning below critical and offboard
never left. Prints the measures and PASS or FAIL.
"""

import argparse
import math
import os
import subprocess
import sys
import threading
import time
from typing import List, Optional, Sequence, Tuple

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

BASE = 1500            # s a full charge lasts until the fall
NEARING = 250          # s, while the charge is brought near the budget's line
CREEPING = 1000        # s, while it is brought the last CLOSE to the line
HOLDING = 10000        # s, while it is held there
FAST = 120             # s, from the place on: 0.8% of a charge a second
FAR = 0.12             # of a charge above the line, until the plan's last hover before it
CLOSE = 0.045          # of a charge above the line, from where it is brought nearer slowly
ON_LEG = 1.0           # m the true drone may be off the leg or point it decides on
ON_WAY = 2.0           # m, off the way flown after it (a flight's estimate drifts 1.5 m)
TURN = 'battery at .*%: '
# turns: the drone faces a leg it flies to within FACING (degrees) before it is at its end,
# NEAR_END (m) or less from it; the wait is WAIT s and no more than a second longer; and
# the budget is the sum done here, by the speeds of section 6.2, to within a second.
FACING, NEAR_END = 20.0, 1.0
WAIT = 60.0
LEVEL, ABOUT, STOP, LANDING = 3.0, 45.0, 2.0, 0.4


class Drain:
    """
    When the simulated charge falls fast and when slowly, for a case; the same every flight.

    Fast until the charge is down to FAR above the budget's line, or to the case's own
    figure from its hover before the place on; then hardly at all; and from the place on
    fast until the drone turns. Before the hover the line is reckoned at NEARING's rate at
    the least: the flight measures its own only after its first 20 s.

    Within CLOSE of the line it falls slowly. The simulated battery takes up a change of its
    drain in about two seconds, and while a slow stretch leaves the minute the rate is
    measured over, the line rises by up to 0.8% a second. At NEARING's rate the charge fell
    through the 1.5% it was to stay above the line by, and `home` turned in its hover
    (log/eval_battery/20261225-011900).
    """

    def __init__(self, case: dict) -> None:
        self.case = case
        self.fell: Optional[float] = None        # when the place was reached
        self.over = False                        # the drone has turned, or the time is up
        self.rate = BASE

    def step(self, mission: 'object', state: 'object') -> Optional[int]:
        """Return the seconds a full charge is to last from here, if that is to change."""
        now = BASE
        turned = self.fell is not None and (
            mission.backing_out or state.t - self.fell > self.case['limit'])
        self.over = self.over or turned or mission.finished
        if self.fell is None and self.case['when'](mission):
            self.fell = state.t
        if self.over:
            now = BASE
        elif self.fell is not None:
            now = FAST
        elif mission.flown and mission.index >= 1:
            cfg = mission.config
            need, seconds = mission.battery_needed(state)
            hover, least = self.case['near']
            if mission.index < hover:
                need, least = max(need, seconds / NEARING), FAR
            line = need + cfg.battery_reserve + cfg.battery_margin
            above = mission.charge(state) - line
            now = HOLDING if above <= least else CREEPING if above < CLOSE else NEARING
        if now == self.rate:
            return None
        self.rate = now
        return now


def cases() -> dict:
    """
    Return each case: plan, config, when the charge falls, and what to see.

    near: the hover (its skill) in which the charge is brought down to so much of a full
    one above the budget's line: what the leg after it costs more than the hover did (less,
    where the leg closes a loop: then it falls on the leg), and 2 or 3%. on: the way the budget
    takes, the skill and the phase it decides in. then: the way flown from there, by the
    points it leads through (the first of them the next one reached).
    """
    from wukong_flight.mission import MissionConfig, Phase
    from wukong_flight.skills import GoTo, Hover, ReturnHome, Takeoff
    square = [Takeoff(5), GoTo(-25, 0, 5), GoTo(-25, -25, 5), GoTo(0, -25, 5)]
    # From side to side, 3 m across and 0.4 m on, facing the way they go; then 4 m. Down
    # the middle of them is 1.5 m from every end: out of NEAR_END.
    teeth = [(0.0, 0.0)] + [(-0.4 * k, -3.0 * (k % 2)) for k in range(1, 13)]
    ends = teeth[1:] + [(-5.2, -4.0)]
    saw = [GoTo(*b, 5, look_at=(2 * b[0] - a[0], 2 * b[1] - a[1]))
           for a, b in zip(teeth, ends)]
    return {
        'turns': {
            'plan': [Takeoff(5), *saw, ReturnHome()],
            'config': MissionConfig(time_out_at_leg=13), 'base': 330,
            'held': 13, 'leg': [teeth[-1], ends[-1]], 'then': teeth[::-1], 'up': 5.0,
            'see': ['-> hold .*timed out',
                    'nobody took over in 60 s: back the way it came, 13 leg'],
            'never': [TURN]},
        'loop': {
            'plan': [Takeoff(5), GoTo(-8, 0, 5), GoTo(-8, -6, 5), GoTo(-33, -6, 5),
                     GoTo(-33, 0, 5), Hover(60), Hover(30), GoTo(-8, 0, 5), Hover(30),
                     GoTo(-8, 10, 5), ReturnHome()],
            'config': MissionConfig(max_speed=1.5), 'near': (5, 0.015), 'limit': 30.0,
            'when': lambda m: m.index == 7 and m.phase == Phase.RUNNING,
            'on': ('on', 7, 'running'), 'leg': [(-33, 0), (-8, 0)], 'then': [(-8, 0), (0, 0)],
            'see': [TURN + '.*on to the end of this leg, then back the way it came, 1 leg'],
            'never': ['nobody took over']},
        'hover': {
            'plan': square + [Hover(60), Hover(60), ReturnHome()],
            'config': MissionConfig(), 'near': (4, 0.03), 'limit': 30.0,
            'when': lambda m: m.index == 5 and m.phase == Phase.RUNNING,
            'on': ('plan', 5, 'running'), 'leg': [(0, -25)], 'then': [(0, 0)],
            'see': [TURN + ".*for the plan's own way home"],
            'never': ['back the way it came']},
        'home': {
            'plan': square + [Hover(60), Hover(30), GoTo(0, -4, 5), ReturnHome()],
            'config': MissionConfig(max_speed=1.5), 'near': (4, 0.015), 'limit': 14.0,
            'when': lambda m: m.index == 6 and m.phase == Phase.RUNNING,
            'on': ('plan', 6, 'running'), 'leg': [(0, -25), (0, -4)],
            'then': [(0, -4), (0, 0)],
            'see': [TURN + ".*on the plan's own way home already", 'mission complete'],
            'never': ['back the way it came', 'mission failed']},
        'away': {
            'plan': [Takeoff(5), GoTo(-15, 0, 5), GoTo(-15, -15, 5), Hover(60),
                     Hover(30), GoTo(-45, -15, 5), ReturnHome()],
            'config': MissionConfig(), 'near': (3, 0.08), 'limit': 30.0,
            'when': lambda m: m.index == 5 and m.phase == Phase.RUNNING,
            'on': ('back', 5, 'running'), 'leg': [(-15, -15), (-45, -15)],
            'then': [(-15, -15), (-15, 0), (0, 0)],
            'see': [TURN + '.*: back the way it came'],
            'never': ['on to the end of this leg', 'nobody took over']},
        'hold': {
            'plan': square + [GoTo(0, 0, 5), ReturnHome()],
            'config': MissionConfig(time_out_at_leg=4), 'near': (4, 0.12), 'limit': 40.0,
            'when': lambda m: m.phase == Phase.HOLD,
            'on': ('back', 4, 'hold'), 'leg': [(0, -25), (0, 0)],
            'then': [(0, -25), (-25, -25), (-25, 0), (0, 0)],
            'see': ['-> hold', TURN + '.*: back the way it came'],
            'never': ['nobody took over']},
        'blind': {
            'plan': [Takeoff(5), GoTo(-25, 0, 5), GoTo(-25, -25, 5)] + [Hover(60)] * 5
            + [GoTo(-40, -25, 5), ReturnHome()],
            'config': MissionConfig(), 'base': 400, 'deaf': 0.04, 'limit': 60.0,
            'when': lambda m: m.index >= 3 and m.phase == Phase.RUNNING,
            'see': ['the charge is not heard',
                    'battery at about .*reckoned with no reading .*%: back the way it came'],
            'never': ['no battery reading for', 'nobody took over']},
        'early': {
            'plan': [Takeoff(5), GoTo(-25, 0, 5), GoTo(-25, -25, 5), Hover(30), ReturnHome()],
            'config': MissionConfig(), 'deaf': math.inf, 'limit': 30.0, 'stay': 1.0,
            # 15 s after the takeoff begins, amid the wait: it is up after 7 s, and the
            # drain is known at 20 s. Any sooner, and drop_check has too few readings
            # 10 s old to hold the flight to anything.
            'when': lambda m: m.phase == Phase.RUNNING, 'after': 15.0,
            'see': ['waiting here until the drain', 'the charge is not heard',
                    'no battery reading for 5 s and no rate measured .*: back the way it came'],
            'never': [TURN, 'no battery reading for 30 s', 'nobody took over']},
        'ground': {
            'plan': [Takeoff(5), GoTo(-25, 0, 5), ReturnHome()],
            'config': MissionConfig(ready_timeout=15.0), 'ground': True,
            'when': lambda m: False,
            'see': ['no battery reading from PX4: no takeoff'],
            'never': ['-> arming', '-> running']},
    }


def drain(seconds: float) -> None:
    """Set how long the simulated battery's full charge lasts."""
    subprocess.run([os.path.join(ROOT, 'scripts', 'px4cmd.sh'), 'param', 'set',
                    'SIM_BAT_DRAIN', str(seconds)], timeout=5, check=False,
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def fly(name: str, trace: Optional[str] = None) -> int:
    """
    Fly the case's plan; let the charge fall when the plan is where the case says.

    trace: the file the flight is recorded in, for score.
    """
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from wukong_flight.mission import FLYING_PHASES
    from wukong_flight.mission_node import MissionNode, spin_mission
    case = cases()[name]
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = MissionNode(case['plan'], case['config'], name='battery_routes', trace=trace)
    mission, log = node.mission, node.get_logger()
    node.link.battery_deaf = bool(case.get('ground'))

    def spend() -> None:
        policy = Drain(case)
        while not (mission.finished or policy.over):
            state = node.link.state()
            fell = policy.fell
            to = policy.step(mission, state) if mission.phase in FLYING_PHASES else None
            if to is not None:
                drain(to)
                what = 'the charge falls' if policy.fell is not None and not policy.over else (
                    'the charge falls as before' if policy.over else 'the charge is brought near')
                log.info(f'{what}: a full one in {to} s')
            elif fell is None and policy.fell is not None:
                log.info('the charge falls on as it does')
            time.sleep(0.05)

    def fall() -> None:
        while not mission.finished and not case['when'](mission):
            time.sleep(0.05)
        time.sleep(case.get('after', 0.0))
        if mission.finished:
            return
        before = mission.failure
        # Near the line by the readings, on the steady drain (at once where the
        # case's line is everything); then no more of them.
        cfg = mission.config
        line = cfg.battery_reserve + cfg.battery_margin + case['deaf']
        while not mission.finished and not (
                mission.battery - mission.battery_needed(node.link.state())[0] < line):
            time.sleep(0.05)
        node.link.battery_deaf = True
        log.info(f'the charge is not heard from here (the last {100 * mission.battery:.1f}%)')
        t0 = time.monotonic()
        # Until the drone turns for the battery: it says so in its failure, or, where
        # it had one already (the hold's), by starting the way back.
        while (time.monotonic() - t0 < case['limit'] and not mission.finished
               and not mission.backing_out
               and (mission.failure == before or not (mission.failure or '').startswith(
                   ('battery at', 'no battery')))):
            time.sleep(0.05)
        node.link.battery_deaf = False       # the charge it lands with is to be heard
        log.info(f'the charge is heard again, after {time.monotonic() - t0:.1f} s')
    drain(case.get('base', BASE))
    if 'when' in case:
        threading.Thread(target=fall if 'deaf' in case or case.get('ground') else spend,
                         daemon=True).start()
    try:
        return 0 if spin_mission(node) else 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def off_way(points: Sequence[Tuple[float, float]], n: float, e: float) -> float:
    """Return the level distance of a place from a way through points (one: from it)."""
    best = min(math.hypot(n - p[0], e - p[1]) for p in points)
    for a, b in zip(points, points[1:]):
        length = math.dist(a, b)
        k = ((n - a[0]) * (b[0] - a[0]) + (e - a[1]) * (b[1] - a[1])) / max(length ** 2, 1e-9)
        if 0.0 < k < 1.0:
            best = min(best, abs((n - a[0]) * (b[1] - a[1]) - (e - a[1]) * (b[0] - a[0])) / length)
    return best


def judge_route(case: dict, trace: 'object', poses: 'object') -> Tuple[List[str], List[str]]:
    """
    Return (what was measured, what failed) of the first decision for the battery (6.1).

    Which decision it was, on which skill and in which phase, is the mission's own record,
    made before it changed anything; where the drone was, and what it flew then, the truth.
    """
    want = case.get('on')
    if want is None:
        return [], []
    made = trace.of('budget')
    if not made:
        return [], ['NO DECISION for the battery is recorded']
    first = made[0]
    problems = []
    if (first['way'], first['skill'], first['phase']) != want:
        problems.append(f'ANOTHER DECISION: "{first["way"]}" on skill {first["skill"] + 1} '
                        f'while {first["phase"]}, not "{want[0]}" on skill {want[1] + 1} while '
                        f'{want[2]}')
    after = [r for r in poses.rows if r['t'] >= first['t']] if poses is not None else []
    if not after or after[0]['t'] - first['t'] > 1.0:
        return [], problems + ['NO TRUE POSE where it decided']
    here = after[0]['n'], after[0]['e']
    d = off_way(case['leg'], *here)
    said = [f'decided for the battery, "{first["way"]}", {first["phase"]} on skill '
            f'{first["skill"] + 1}, truly at N {here[0]:.1f} E {here[1]:.1f}, {d:.1f} m off its '
            f'{"leg" if len(case["leg"]) > 1 else "point"}']
    if d > ON_LEG:
        problems.append(f'NOT THERE: {d:.1f} m from where the case has it decide')
    # From there through the points in their order, near the lines between, to the end.
    left, was, worst = list(case['then']), here, 0.0
    for r in after:
        p = r['n'], r['e']
        while len(left) > 1 and math.dist(p, left[0]) <= ON_WAY / 2 + 0.5:
            was = left.pop(0)
        worst = max(worst, off_way([was, left[0]], *p))
    said.append(f'then never more than {worst:.1f} m off the way expected')
    if len(left) > 1:
        problems.append(f'ANOTHER WAY: it never came to N {left[0][0]:g} E {left[0][1]:g}')
    if worst > ON_WAY:
        problems.append(f'ANOTHER WAY: {worst:.1f} m off the one expected')
    return said, problems


def judge_turns(case: dict, trace: 'object', poses: 'object') -> Tuple[List[str], List[str]]:
    """
    Return (what was measured, what failed) of a way home of short legs that turn about.

    Nothing is decided for the battery here: the way home begins when the wait for the pilot
    is over. A track is no proof on legs this short, all of it lies within 2 m of a straight
    line home; the heading is. Each leg back faces the other way from the one before, so
    the true heading must come round to each of them in turn, near that leg's end. The
    seconds flown and budgeted are both from the end of the wait to disarmed.
    """
    if 'held' not in case:
        return [], []
    hold, back = trace.of('hold'), trace.of('return')
    problems = [f'ANOTHER DECISION: turned for the battery, "{r["way"]}", {r["phase"]}: the '
                'wait was not to be cut short' for r in trace.of('budget')]
    if len(hold) != 1 or len(back) != 1 or not trace.of('end'):
        return [], problems + [f'NO SUCH WAY HOME: {len(hold)} hold(s) and {len(back)} way(s) '
                               'back recorded, one of each expected']
    began, ended = back[0]['t'], trace.of('end')[-1]['t']
    if hold[0]['skill'] != case['held'] or 'timed out' not in hold[0]['why']:
        problems.append(f'ANOTHER HOLD: on skill {hold[0]["skill"] + 1}, "{hold[0]["why"]}", not '
                        f'skill {case["held"] + 1} timed out')
    waited = began - hold[0]['t']
    if not WAIT <= waited + 0.1 <= WAIT + 1.1:
        problems.append(f'NOT WAITED OUT: {waited:.1f} s, not {WAIT:.0f} s')
    after = [r for r in poses.rows if began <= r['t'] <= ended] if poses is not None else []
    if not after or after[0]['t'] - began > 1.0:
        return [], problems + ['NO TRUE POSE where the way home began']
    here = after[0]['n'], after[0]['e']
    d = off_way(case['leg'], *here)
    if d > ON_LEG:
        problems.append(f'NOT THERE: {d:.1f} m from the leg it was to hold on')
    # The legs back in their order, each by the first pose after the one before's.
    at, facing = here, after[0]['heading']
    k: Optional[int] = 0
    budget, legs = case['up'] / LANDING, 0
    for to in case['then']:
        way = math.atan2(to[1] - at[1], to[0] - at[0])
        budget += STOP + max(math.dist(at, to) / LEVEL,
                             math.degrees(abs(math.remainder(way - facing, math.tau))) / ABOUT)
        if k is not None:
            k = next((j for j in range(k, len(after))
                      if math.dist((after[j]['n'], after[j]['e']), to) <= NEAR_END and abs(
                          math.remainder(after[j]['heading'] - way, math.tau))
                      <= math.radians(FACING)), None)
            legs += k is not None
        at, facing = to, way
    if k is None:
        n, e = case['then'][legs]
        problems.append(f'ANOTHER WAY: {legs} of {len(case["then"])} legs back were flown facing '
                        f'them, in their order; not the one to N {n:.1f} E {e:.1f}')
    flown, said = ended - began, back[0]['seconds']
    if flown > said:
        problems.append(f'LONGER THAN BUDGETED: {flown:.1f} s home, {said:.1f} s budgeted')
    if abs(said - budget) > 1.0:
        problems.append(f'ANOTHER BUDGET: {said:.1f} s, where the legs come to {budget:.1f} s')
    return [f'held {waited:.1f} s, {d:.1f} m off its leg; then {legs} legs back, '
            f'{flown:.1f} s to disarmed, {said:.1f} s budgeted, {budget:.1f} s by hand'], problems


def strayed(case: dict, poses: 'object') -> List[str]:
    """Tell a case that must stay over the takeoff point, and by the true poses did not."""
    if 'stay' not in case:
        return []
    far = max((math.hypot(r['n'], r['e']) for r in poses.rows), default=math.nan) \
        if poses else math.nan
    print(f'never more than {far:.1f} m from the takeoff point')
    return [] if far <= case['stay'] else [
        f'LEFT THE TAKEOFF POINT: {far:.1f} m off, with no drain measured']


def score(name: str, run: str) -> int:
    """Score the case's flight from its log and true poses."""
    import re
    import drop_check
    import evaluate
    import fault_check
    case = cases()[name]
    with open(os.path.join(run, 'run.log'), encoding='utf-8', errors='replace') as f:
        lines = f.read().splitlines()
    problems: List[str] = []
    for pattern in case['see']:
        if not any(re.search(pattern, line) for line in lines):
            problems.append(f'NOT SEEN in the log: {pattern}')
    for pattern in case['never']:
        hit = [line for line in lines if re.search(pattern, line)]
        if hit:
            problems.append(f'SEEN in the log: {hit[0].strip()[-160:]}')
    end = [m for m in map(fault_check.END.search, lines) if m]
    path = os.path.join(run, 'truth_poses.jsonl')
    poses = evaluate.TruePoses(path) if os.path.isfile(path) else None
    if case.get('ground'):
        # Never flown: no charge landed with and no flight to cover, only the ground.
        up = max((r['alt'] for r in poses.rows), default=math.nan) if poses else math.nan
        print(f'highest true pose {up:.2f} m up')
        if not up < 0.5:
            problems.append(f'LEFT THE GROUND, or no true poses: highest {up:.2f} m')
        for p in problems:
            print(p)
        print(f'{name}: ' + ('PASS' if not problems else f'FAIL ({len(problems)} problem(s))'))
        return 0 if not problems else 1
    problems += strayed(case, poses)
    if not end:
        problems.append('NO CHARGE: the log does not say what the drone landed with')
    else:
        charge, warning = float(end[-1].group(1)), int(end[-1].group(2))
        print(f"charge at the end {charge:.1f}%, PX4's worst warning {warning}")
        if charge < fault_check.LAND_WITH:
            problems.append(f'CHARGE: landed with {charge:.1f}%')
        if warning >= fault_check.ACTION:
            problems.append(f'PX4 ACTED: its battery warning reached {warning}')
    if any('left offboard' in line for line in lines):
        problems.append('PX4 ACTED: offboard was left')
    problems += fault_check.uncovered(poses, lines)
    trace = drop_check.read_trace(os.path.join(run, 'flight_trace.jsonl'))
    for said, bad in (drop_check.no_drop(trace), judge_route(case, trace, poses),
                      judge_turns(case, trace, poses)):
        for line in said:
            print(line)
        problems += bad
    if poses is not None and poses.rows:
        last = poses.rows[-1]
        print(f'landed at N {last["n"]:.1f} E {last["e"]:.1f}, {last["alt"]:.1f} m up; '
              f'{sum(r["alt"] > 1.0 for r in poses.rows)} true pose(s) in the air')
        problems += evaluate.not_back(poses)
    for line in lines:
        if re.search(TURN + '|no battery reading|the charge (falls|is )|-> hold', line):
            print('  ' + re.sub(r'^\[\w+\] \[[\d.]+\] \[\w+\]: ', '', line)[:230])
    for p in problems:
        print(p)
    print(f'{name}: ' + ('PASS' if not problems else f'FAIL ({len(problems)} problem(s))'))
    return 0 if not problems else 1


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('what', choices=['fly', 'score'])
    ap.add_argument('case', choices=['loop', 'hover', 'home', 'away', 'hold', 'turns', 'blind',
                                     'early', 'ground'])
    ap.add_argument('run', nargs='?', help='score: the directory of the flight; fly: where '
                                           'its trace is written')
    args = ap.parse_args(argv)
    if args.what == 'fly':
        return fly(args.case, os.path.join(args.run, 'flight_trace.jsonl') if args.run else None)
    if not args.run:
        ap.error('score needs the directory of the flight')
    return score(args.case, args.run)


if __name__ == '__main__':
    sys.exit(main())

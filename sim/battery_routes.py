#!/usr/bin/env python3
# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
Fly the ways home a short battery can take, with plain plans, and score each flight.

    python3 sim/battery_routes.py fly loop              # in a running simulation
    python3 sim/battery_routes.py score loop RUN_DIR    # run.log, truth_poses.jsonl
    ./scripts/eval_battery_routes.sh                    # every case, simulation and all

A gutter inspection turns for home in its survey or among its photos, where the
way home is the way it came. The other ways (docs/OBSTACLE_AVOIDANCE.md, L5,
"How the budget is kept") need the charge to fall at a place an inspection is
rarely at, so each is flown here with a plan of a few legs over the open ground
south of the takeoff point, 5 m up, and the simulated charge made to fall fast
(scripts/sim.sh, SIM_BAT_DRAIN) when the plan reaches that place:

    loop   on a leg that ends at a point passed earlier, with a hover after it:
           the leg is flown out and the way back taken from its end
    hover  in a hover with only the plan's return after it: the hover is left and
           the plan's return flown
    home   on the plan's last leg home: nothing is turned, the plan is flown out
    away   on a last leg that goes further out before the plan's return: back
           the way it came, at once
    hold   holding for the pilot after a leg home timed out: the wait is cut
           short and the way back flown
    blind  the reading stops in a long hover, 4% of a charge before the budget's line,
           on a battery of 400 s that drains steadily: the drone turns by the
           charge reckoned from the last reading, before 30 s of silence send it
    early  the reading stops on the first leg after takeoff, before the flight has
           measured a rate of its own: home 5 s after the last sample, not on a
           guessed rate
    ground no reading from before the start: the drone is not armed

score: what the mission's log must say for the case; landed where it took off, by
true poses that cover the flight; 15% or more at the end; PX4's battery warning
below critical and offboard never left. Prints the measures and PASS or FAIL.
"""

import argparse
import math
import os
import subprocess
import sys
import threading
import time
from typing import List, Optional

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

BASE = 1500            # s a full charge lasts until the fall
TURN = 'battery at .*%: '


def cases() -> dict:
    """Return each case: plan, config, when the charge falls, how fast, and what to see."""
    from wukong_flight.mission import MissionConfig, Phase
    from wukong_flight.skills import GoTo, Hover, ReturnHome, Takeoff
    square = [Takeoff(5), GoTo(-25, 0, 5), GoTo(-25, -25, 5), GoTo(0, -25, 5)]
    return {
        'loop': {
            'plan': [Takeoff(5), GoTo(-8, 0, 5), GoTo(-8, -20, 5), GoTo(-28, -20, 5),
                     GoTo(-28, 0, 5), GoTo(-8, 0, 5), Hover(30), GoTo(-8, 10, 5), ReturnHome()],
            'config': MissionConfig(), 'fast': 20, 'limit': 30.0,
            'when': lambda m: m.index == 5 and m.phase == Phase.RUNNING,
            'see': [TURN + '.*on to the end of this leg, then back the way it came, 1 leg'],
            'never': ['nobody took over']},
        'hover': {
            'plan': square + [Hover(60), ReturnHome()],
            'config': MissionConfig(), 'fast': 20, 'limit': 30.0,
            'when': lambda m: m.index == 4 and m.phase == Phase.RUNNING,
            'see': [TURN + ".*for the plan's own way home"],
            'never': ['back the way it came']},
        'home': {
            'plan': square + [GoTo(0, -8, 5), ReturnHome()],
            'config': MissionConfig(), 'fast': 10, 'limit': 6.0,
            'when': lambda m: m.index == 4 and m.phase == Phase.RUNNING,
            'see': [TURN + ".*on the plan's own way home already", 'mission complete'],
            'never': ['back the way it came', 'mission failed']},
        'away': {
            'plan': [Takeoff(5), GoTo(-15, 0, 5), GoTo(-15, -15, 5), Hover(1),
                     GoTo(-45, -15, 5), ReturnHome()],
            'config': MissionConfig(), 'fast': 20, 'limit': 30.0,
            'when': lambda m: m.index == 4 and m.phase == Phase.RUNNING,
            'see': [TURN + '.*: back the way it came'],
            'never': ['on to the end of this leg', 'nobody took over']},
        'hold': {
            'plan': square + [GoTo(0, 0, 5), ReturnHome()],
            'config': MissionConfig(time_out_at_leg=4), 'fast': 20, 'limit': 30.0,
            'when': lambda m: m.phase == Phase.HOLD,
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
            'config': MissionConfig(), 'deaf': math.inf, 'limit': 30.0,
            'when': lambda m: m.index >= 1 and m.phase == Phase.RUNNING,
            'see': ['the charge is not heard',
                    'no battery reading for 5 s and no rate measured .*: back the way it came'],
            'never': ['battery at ', 'no battery reading for 30 s', 'nobody took over']},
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


def fly(name: str) -> int:
    """Fly the case's plan; let the charge fall when the plan is where the case says."""
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from wukong_flight.mission_node import MissionNode, spin_mission
    case = cases()[name]
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = MissionNode(case['plan'], case['config'], name='battery_routes')
    mission, log = node.mission, node.get_logger()
    node.link.battery_deaf = bool(case.get('ground'))

    def fall() -> None:
        while not mission.finished and not case['when'](mission):
            time.sleep(0.05)
        if mission.finished:
            return
        before = mission.failure
        if 'deaf' in case:
            # Near the line by the readings, on the steady drain (at once where the
            # case's line is everything); then no more of them.
            cfg = mission.config
            line = cfg.battery_reserve + cfg.battery_margin + case['deaf']
            while not mission.finished and not (
                    mission.battery - mission.battery_needed(node.link.state())[0] < line):
                time.sleep(0.05)
            node.link.battery_deaf = True
            log.info(f'the charge is not heard from here (the last {100 * mission.battery:.1f}%)')
        else:
            drain(case['fast'])
            log.info(f'the charge falls: a full one in {case["fast"]} s')
        t0 = time.monotonic()
        # Until the drone turns for the battery: it says so in its failure, or, where
        # it had one already (the hold's), by starting the way back.
        while (time.monotonic() - t0 < case['limit'] and not mission.finished
               and not mission.backing_out
               and (mission.failure == before or not (mission.failure or '').startswith(
                   ('battery at', 'no battery')))):
            time.sleep(0.05)
        if 'deaf' in case:
            node.link.battery_deaf = False       # the charge it lands with is to be heard
            log.info(f'the charge is heard again, after {time.monotonic() - t0:.1f} s')
            return
        drain(BASE)
        log.info(f'the charge falls as before, after {time.monotonic() - t0:.1f} s')
    drain(case.get('base', BASE))
    threading.Thread(target=fall, daemon=True).start()
    try:
        return 0 if spin_mission(node) else 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def score(name: str, run: str) -> int:
    """Score the case's flight from its log and true poses."""
    import re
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
    ap.add_argument('case', choices=['loop', 'hover', 'home', 'away', 'hold', 'blind',
                                     'early', 'ground'])
    ap.add_argument('run', nargs='?', help='score: the directory of the flight')
    args = ap.parse_args(argv)
    if args.what == 'fly':
        return fly(args.case)
    if not args.run:
        ap.error('score needs the directory of the flight')
    return score(args.case, args.run)


if __name__ == '__main__':
    sys.exit(main())

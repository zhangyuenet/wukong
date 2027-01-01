#!/usr/bin/env python3
# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
Put known defects back into the code, one at a time, and see its tests find each.

docs/designs/sudden-battery-drop.md, AC7. A test that passes says little until it has been
seen to fail: here each defect goes into a copy of the packages (the working tree is not
touched), the test meant for it runs there, and it has to fail by an assertion of its own,
not by a crash. The same tests have to pass on the copy without a defect. The defects are
those the reviews of PR 68, 81 and 82 and of the design found, and those the design names.

    python3 sim/mutation_check.py way_down          # the emergency, the keeper, the detector
    python3 sim/mutation_check.py battery           # the ordinary budget
    python3 sim/mutation_check.py way_down 'keeper memory' late      # those with these in the name
"""

import argparse
from concurrent.futures import as_completed, ThreadPoolExecutor
import dataclasses
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile
from typing import Dict, List, Optional, Sequence, Tuple

ROOT = Path(__file__).resolve().parent.parent
PACKAGES = ('wukong_flight', 'wukong_mission', 'wukong_perception')
PATCHES = Path(__file__).resolve().parent / 'mutations'
# A defect that only makes the code crash shows nothing about the test.
CRASHES = ('SyntaxError', 'IndentationError', 'NameError', 'ImportError', 'ModuleNotFoundError',
           'AttributeError', 'TypeError', 'UnboundLocalError')

EMERGENCY = 'wukong_flight/wukong_flight/emergency.py'
MISSION = 'wukong_flight/wukong_flight/mission.py'
BATTERY = 'wukong_flight/wukong_flight/battery.py'
RECORD = 'wukong_flight/wukong_flight/way_down.py'
KEEPER = 'wukong_mission/wukong_mission/keeper.py'
SEARCH = 'wukong_mission/wukong_mission/way_search.py'

ROWS = 'wukong_flight/test/test_way_down.py'
PLANS = 'wukong_flight/test/test_mission.py'
READING = 'wukong_flight/test/test_battery.py'
WORLDS = 'wukong_mission/test/test_keeper.py'
FLIGHTS = 'wukong_mission/test/test_way_down_flights.py'


@dataclasses.dataclass(frozen=True)
class Defect:
    """One thing done wrong again, and the test that is to see it."""

    name: str
    source: str                              # which finding or rule it goes against
    test: str                                # the file, under src/
    select: str                              # pytest -k
    edits: Tuple[Tuple[str, str, str], ...] = ()      # (file, what stands there, what instead)
    patch: str = ''                          # or a patch in sim/mutations/


def swap(file: str, old: str, new: str) -> Tuple[Tuple[str, str, str], ...]:
    """Return one edit."""
    return ((file, old, new),)


WAY_DOWN = [
    # What PR 81's review found: a place ahead not looked at, a leg given up for good,
    # a leg that could not be flown taken again.
    Defect('no search before the way back', 'PR 81, the landing spot ahead', ROWS, 'row3',
           swap(EMERGENCY, '        none = self._choose()                                  '
                '                     # row 3\n', "        none = 'the way back is known'\n")),
    Defect('a leg that times out ends the search', 'PR 81, the leg ahead that times out', ROWS,
           'row7', swap(EMERGENCY, '            self.failures += 1\n',
                        '            self.failures = self.cfg.failures\n')),
    Defect('a leg not flown is not remembered', 'PR 81, the remembered leg', ROWS, 'chain_4',
           swap(EMERGENCY, """            self.record = self.record.close_stretch(self."""
                """_on.start, self._on.end, self._pos)
            self._note('stretch', start=self._on.start, end=self._on.end)
""", '')),
    # What PR 82's review found.
    Defect('a way flown on with no check', 'PR 82, map-stale routes', ROWS, 'row8',
           swap(EMERGENCY, '        if not self._checked_within():                         '
                '                     # row 8\n', '        if False:\n')),
    Defect('a leg may climb', 'PR 82, the level escape', ROWS, 'choice_of_a_way',
           swap(EMERGENCY, 'if any(abs(p[2] - h) > 0.01 for p in w.legs):', 'if False:')),
    Defect('the first leg nearer to things', 'PR 82, the level escape', WORLDS,
           'away_from_a_wall or away_from_one_thing',
           swap(SEARCH, '        return ok & self._voxels_no_nearer(pts)\n',
                '        return ok\n')),
    Defect('the column not checked again', 'PR 82, the landing column', WORLDS,
           'keeper_forgets or keeper_answers',
           swap(SEARCH, '        if not self.column(np.array([way.place[:2]]), height)[0]:\n',
                '        if False:\n')),
    Defect('a finding in the column passed over', 'PR 82, the landing column', ROWS, 'row12',
           swap(EMERGENCY, '        if self._closed is not None:                           '
                '                     # row 12\n', '        if False:\n')),
    Defect('ways without end', 'PR 82, bounded confirmations', ROWS, 'chain_5',
           swap(EMERGENCY, '            if self.failures < self.cfg.failures:\n',
                '            if True:\n')),
    Defect('a second wait for the keeper', 'PR 82, bounded confirmations', ROWS, 'row8',
           swap(EMERGENCY, '            if self.waited:\n                self._leave_way()\n',
                '            if False:\n                self._leave_way()\n')),
    # What the first flights under Gazebo showed (20261224-031402).
    Defect('a stop goes on with the turn', '4.4, the stop', ROWS, 'holds_the_heading',
           swap(MISSION, 'return Setpoint(s.x, s.y, s.z, self._carrot.yaw)',
                'return Setpoint(s.x, s.y, s.z, self._target.yaw)')),
    Defect('turned along a leg at once', '4.4, a leg', ROWS, 'looked_along',
           swap(MISSION, 'yaw = _wrap(c.yaw + max(-most, min(most, _wrap(t.yaw - c.yaw))))',
                'yaw = t.yaw')),
    # Nothing found is forgotten (the design's third review).
    Defect('the keeper memory taken out', 'third review; 4.3', FLIGHTS, 'forgotten',
           swap(SEARCH, '        if self.view.kept is not None:\n', '        if False:\n')),
    Defect('the record of columns taken out', 'third review; 4.3', FLIGHTS, 'forgotten',
           swap(RECORD, '        for c in self.columns:\n', '        for c in ():\n')),
    Defect('the record of places taken out', 'third review; 4.3', FLIGHTS, 'forgotten',
           swap(RECORD, '        for p in self.places:\n', '        for p in ():\n')),
    Defect('the record of stretches taken out', '4.3', ROWS, 'chain_4',
           swap(RECORD, '        for s in self.stretches:\n', '        for s in ():\n')),
    Defect('a stopped descent closes nothing', '4.3', FLIGHTS, 'forgotten',
           swap(EMERGENCY, '        self.record = self.record.close_column(place, self._pos[2])\n',
                '')),
    # What a list or a check may be used for.
    Defect('an old list taken', 'AC6', ROWS, 'choice_of_a_way',
           swap(EMERGENCY, 'if self._stands() and self._link - ways.at < self.cfg.fresh:',
                'if self._stands():')),
    Defect('a way begun while moving', '4.5, row 3', ROWS, 'choice_of_a_way or row3',
           swap(EMERGENCY, 'if self._stands() and self._link - ways.at < self.cfg.fresh:',
                'if self._link - ways.at < self.cfg.fresh:')),
    Defect('an empty list not whole ends the search', 'AC6', ROWS, 'choice_of_a_way',
           swap(EMERGENCY, '        if ways.complete and not ways.ways:\n',
                '        if not ways.ways:\n')),
    Defect('a list for another stop', 'AC6', ROWS, 'choice_of_a_way',
           ((EMERGENCY, 'if ways is None or ways.stop != self.stop or ways.start != self._hold:',
             'if ways is None:'),
            (EMERGENCY, '        if w.start != self._hold or w.stop != self.stop:\n',
             '        if w.start != self._hold:\n'))),
    Defect('not the soonest way', 'AC6', ROWS, 'choice_of_a_way',
           swap(EMERGENCY, 'for w in sorted(ways.ways, key=lambda x: x.seconds):',
                'for w in ways.ways:')),
    Defect('the check of another way counts', 'AC6', ROWS, 'choice_a_check',
           swap(EMERGENCY, """
                and (route.stop, route.way) == (self.way.stop, self.way.number)):""", '):')),
    Defect('a return check made elsewhere', 'AC6', ROWS, 'choice_a_return',
           swap(EMERGENCY, """
                and math.dist(back.position, self._hold) <= self.cfg.stand_within):""", '):')),
    Defect("the vehicle's clock for the keeper's checks", 'AC6, a lost state', ROWS,
           'choice_a_check_that_grew_old',
           swap(EMERGENCY, 'return self._link - self._checked < self.cfg.fresh',
                'return self._since - self._checked < self.cfg.fresh')),
    # What comes first on one tick.
    Defect('1.5 m before a finding', '6.4, simultaneous events', ROWS, 'tie_1_5_m',
           swap(EMERGENCY, '        if self._closed is not None:                           '
                '                     # row 12\n',
                '        if self._closed is not None and not low:\n')),
    Defect('a landing asked for is not taken back', '6.4, a lost landing command', ROWS,
           'tie_a_lost or row12',
           swap(EMERGENCY, """        why = ''
        if self._closed is not None:                                                # row 12
""", """        why = ''
        if self.asking:
            return
        if self._closed is not None:                                                # row 12
""")),
    Defect('a finding before a lost vehicle while a landing is asked for', 'PR 83, its review',
           ROWS, 'tie_the_vehicle_lost',
           swap(MISSION, '        if self.phase == Phase.LAND:\n'
                '            self._land(s, out, lost_for)\n',
                '        if (self.phase == Phase.LAND and self._landing_since is None\n'
                '                and not s.landing):\n'
                '            self._still_to_land(s, out)\n'
                '        if self.phase == Phase.LAND:\n'
                '            self._land(s, out, lost_for)\n')),
    Defect("a leg's end before a finding", '6.4, simultaneous events', ROWS, 'tie_a_legs_end',
           swap(EMERGENCY, '        if self._part_closed():                                '
                '                     # row 7\n',
                '        if not reached and self._part_closed():\n')),
    Defect('the takeoff column not asked about', '6.4; row 18', ROWS, 'row18 or tie_over',
           swap(EMERGENCY, '            if why:                                            '
                '                     # row 18\n', '            if False:\n')),
    Defect('the next leg back begun though seen occupied', '6.4; row 16', ROWS,
           'tie_a_return_point_and or row16',
           swap(EMERGENCY, """        why = self.record.forbids_return(a, b)
        if why:""", """        why = self.record.forbids(a, b)
        if why:""")),
    # How it ends.
    Defect('a second descent on the way back', 'AC4', ROWS, 'row14 or chain_7',
           swap(EMERGENCY, 'check.column and not self.back_tried  ', 'check.column')),
    Defect('commands while it waits for a takeover', '4.5, row 21', ROWS, 'row21 or row20',
           swap(EMERGENCY, """        self._stop_at(self._pos, self._now)
        self._enter(State.AWAIT_TAKEOVER, why)
""", """        self._stop_at(self._pos, self._now)
        self.asking = True
        self._enter(State.AWAIT_TAKEOVER, why)
""")),
    Defect('the way back forgets the way flown', '4.4; 6.3, the third case', ROWS,
           'interrupted_retrace_after',
           swap(EMERGENCY, '        self.back = self._way_from_here()\n        self.way = None\n',
                '        self.way = None\n')),
    # The interrupted returns (6.3).
    Defect('a retracing drone sent back to the last waypoint', 'design review; 6.3', ROWS,
           'interrupted_return',
           swap(MISSION, '            if along >= done:\n                return way[i:]\n', '')),
    Defect('an unflown leg taken for the way back', 'design review; 6.3', ROWS,
           'interrupted_return',
           swap(MISSION, '        if goal is None or math.dist(goal, last) < 1e-6:\n'
                '            return [last] + way\n',
                '        if isinstance(skill, ReturnHome):\n            return [goal]\n'
                '        if goal is None or math.dist(goal, last) < 1e-6:\n'
                '            return [last] + way\n')),
    Defect('a loop closed by a point only aimed at', 'design review; 6.3', ROWS,
           'interrupted_return',
           swap(MISSION, 'self._arrived(s) or self._over_since is not None)\n',
                'self._arrived(s) or self._flying_out == self.index)\n')),
    Defect("the plan's return is never taken for flown", 'PR 83, its second review', ROWS,
           'home_already', swap(MISSION, '        elif reached and isinstance(skill, ReturnHome):\n',
                                '        elif False:\n')),
    Defect('home only on the tick it gets there', 'PR 83, its second review', ROWS,
           'home_already', swap(MISSION, 'self._arrived(s) or self._over_since is not None)\n',
                                'self._arrived(s))\n')),
    Defect('round again from where it slid on to', 'PR 83, its second review', ROWS,
           'home_already', swap(MISSION, '            if isinstance(skill, TERMINAL):\n'
                                '                return [last]  ',
                                '            if False:\n                return [last]  ')),
    # The drop and the ordinary budget (6.3).
    Defect('the budget first on a tie', 'design review; 6.3', ROWS, 'priority_of_a_drop',
           swap(MISSION, """            elif dropped:
                self._sudden_drop(s, out)      # before the budget, though it be due too
""", """            elif dropped and not self._battery_short(s):
                self._sudden_drop(s, out)
""")),
    Defect('an ordinary return waits for the confirmation', 'design review; 6.3', ROWS,
           'priority_of_a_drop',
           swap(MISSION, '        charge = self.charge(s)\n        if math.isnan(charge) or not ',
                '        charge = self.charge(s)\n        if self.drop.suspect is not None:\n'
                '            return False\n        if math.isnan(charge) or not ')),
    Defect('no detection on a return', 'design review; 6.3', ROWS, 'priority_on_an_ordinary',
           swap(MISSION, 'dropped = ((flying or unheard) and self.emergency is None\n',
                'dropped = ((flying or unheard) and self.emergency is None\n'
                '                   and not self._backing_out and not self._homebound\n')),
    Defect('the budget active in the emergency', 'design review; AC15', ROWS,
           'no_ordinary_reason or long_wait',
           ((MISSION, '            elif self.phase == Phase.EMERGENCY:\n                pass   '
             "         # none of the plan's own reasons counts any more\n",
             '            elif self.phase == Phase.EMERGENCY and not (\n'
             '                    self.charge(s) < 0.15):\n                pass\n'),
            (MISSION, '        if not self.flown or self._backing_out or self.phase not in '
             '(Phase.RUNNING, Phase.HOLD):\n',
             '        if not self.flown or self._backing_out or self.phase not in (\n'
             '                Phase.RUNNING, Phase.HOLD, Phase.EMERGENCY):\n'))),
    Defect('a drop not told while PX4 is not heard', 'found in the build', PLANS,
           'told_on_time_while',
           swap(MISSION, 'dropped = ((flying or unheard) and', 'dropped = (flying and')),
    # The detector.
    Defect('told by one reading', '6.1, an outlier', READING, 'sudden',
           swap(BATTERY, '                self.suspect = (at, limit[0])\n',
                '                self.suspect = (at, limit[0])\n'
                '                self.confirmed = at\n')),
    Defect('a suspicion that never runs out', '6.1, readings that stop', READING, 'sudden',
           swap(BATTERY, '        if now < since + self.wait - 1e-9:\n', '        if True:\n')),
    Defect('held against one reading, not the middle of three', '6.1, an outlier before', READING,
           'sudden', swap(BATTERY, 'return sorted(three, key=lambda s: s[1])[1]',
                          'return three[-1]')),
    Defect('the line follows the next reading', '6.1, the line stays', READING, 'sudden',
           swap(BATTERY, '            if charge <= line + 1e-9:\n',
                '            if charge <= self.line(at)[0] + 1e-9:\n')),
    Defect('a fall of 15 % asked for', '6.1, the loss', READING, 'sudden',
           swap(BATTERY, 'loss: float = 0.10, before', 'loss: float = 0.15, before')),
    # The keeper.
    Defect('space only assumed free counts as seen', '4.1; the keeper', WORLDS,
           'takeoff_column_for_free',
           swap(SEARCH, '        if self.view.assumed is not None:\n', '        if False:\n')),
    Defect('the search cut short says it was whole', '4.2, complete', WORLDS, 'soonest_says',
           swap(SEARCH, '                whole = False\n                break\n',
                '                break\n')),
    Defect('the search gets its time whatever the round had used', 'AC10', WORLDS,
           'search_gets_only', swap(KEEPER, 'seconds=left)', 'seconds=self.search.seconds)')),
    Defect('the room on the grid ends at the edge of open space', 'AC17', WORLDS,
           'once_missed', swap(SEARCH, 'self.reach = int(math.ceil(cfg.clear / v.res)) + 2',
                               'self.reach = int(math.ceil(cfg.clear / v.res))')),
    Defect('a leg on the grid may cut a corner of what is closed', 'AC17', WORLDS,
           'once_missed', swap(SEARCH, ' - READ_EVERY / 2, out=room)', ', out=room)')),
    Defect('the shortest path taken for the soonest', 'AC17', WORLDS, 'once_missed',
           swap(SEARCH, '        if way is None or len(way) < 3:\n', '        if True:\n')),
    Defect('ways given before any decision made zones', 'AC11, 4.1', WORLDS, 'before_a_decision',
           swap(KEEPER, 'if self.site.zones_seen():', 'if True:')),
    Defect('a decision keeps the map at a drop', '4.2', WORLDS, 'leaves_the_frames',
           swap(KEEPER, '            self.site.give_up()\n', '            pass\n')),
]

BUDGET = [
    Defect('the wait counted twice', '6.2, the negative control', PLANS, 'comes_to_by_hand',
           swap(MISSION, 'seconds = max(0.0, cfg.handover_wait - self._elapsed(s)) + ',
                'seconds = cfg.handover_wait + max(\n'
                '                0.0, cfg.handover_wait - self._elapsed(s)) + ')),
    Defect('the wait left out', '6.2, the negative control', PLANS, 'comes_to_by_hand',
           swap(MISSION, 'seconds = max(0.0, cfg.handover_wait - self._elapsed(s)) + ',
                'seconds = ')),
    Defect('a turn takes no time in the budget', 'the review of 2026-12-24', PLANS,
           'covers_the_turns',
           swap(MISSION, 'abs(_wrap(to - yaw)) / cfg.turn_rate)', '0.0)')),
    Defect('a turn takes no time in the budget, by hand', 'the review of 2026-12-24', PLANS,
           'comes_to_by_hand',
           swap(MISSION, 'abs(_wrap(to - yaw)) / cfg.turn_rate)', '0.0)')),
    Defect('down as fast as up in the budget', '20261224-041422, 26.7 m down in 18 s', PLANS,
           'comes_to_by_hand',
           swap(MISSION, '(a[2] - b[2]) / cfg.descent_speed', '0.0')),
    Defect('off before the drain is measured', 'the second review of 2026-12-24', PLANS,
           'not_found_out_too_far or before_the_drain_is_measured',
           swap(MISSION, '        if self._unmeasured():\n', '        if False:\n')),
    Defect('off by small steps before the drain is measured', 'found while testing the wait',
           PLANS, 'before_the_drain_is_measured',
           swap(MISSION, 'leg.altitude), self.flown[0])', 'leg.altitude), self.flown[-1])')),
    Defect('a charge that has not fallen is no measure', 'a pack that tells whole percent',
           PLANS, 'before_the_drain_is_measured',
           swap(MISSION, 'not self._reading.timed()', 'not self._reading.measured()')),
    Defect('the wait left out while going on', '6.2', PLANS, 'comes_to_by_hand',
           swap(MISSION, "if k != 'back') + cfg.handover_wait\n", "if k != 'back')\n")),
    Defect('PR 68 at 41c76b5', 'ways home compared from different places', PLANS,
           'last_leg_away or random_plans_come_home_with', patch='pr68_41c76b5.patch'),
    Defect('PR 68 at 74942ca', 'a point over the takeoff taken for the way home', PLANS,
           'passing_over or random_plans_come_home_with', patch='pr68_74942ca.patch'),
    Defect('back along the trail always', 'PR 68, a loop closed', PLANS, 'closes_a_loop',
           swap(MISSION, '        way = min(ways, key=lambda k: ways[k] - first[k])\n',
                "        way = 'back'\n")),
    Defect('the work before the way home not left', 'PR 68', PLANS, 'work_before_a_planned',
           swap(MISSION, '            ways = self._ways_home(s)\n        if not isinstance',
                '            ways = self._ways_home(s)\n        if not isinstance(skill, GoTo):\n'
                "            ways.pop('plan', None)\n        if not isinstance")),
    Defect('off by the plan with no drain measured', 'the third review of 2026-12-24', PLANS,
           'before_the_drain_is_measured',
           swap(MISSION, 'if self.phase == Phase.RUNNING and self._reading.timed():',
                'if self.phase == Phase.RUNNING:')),
    Defect('a hold never cut short', 'PR 68', PLANS, 'hold_on_the_way_home',
           swap(MISSION, '        if self.phase == Phase.HOLD:\n            return True\n'
                '        return not', '        if self.phase == Phase.HOLD:\n'
                '            return False\n        return not')),
    Defect('a drone on its planned return turned back', 'PR 68', PLANS, 'returning_as_planned',
           swap(MISSION, 'return not self._homebound and not isinstance(self.plan[self.index], '
                '(ReturnHome, Land))', 'return not self._homebound')),
    Defect('a leg flown out that cannot be flown lands there', 'PR 68', PLANS,
           'leg_flown_out_for_the_battery',
           swap(MISSION, '        if self._backing_out and self.index == self._flying_out:\n',
                '        if False:\n')),
    Defect('no reserve', 'PR 68', PLANS, 'random_plans_come_home_with',
           swap(MISSION, 'return charge - self.battery_needed(s)[0] < cfg.battery_reserve + '
                'cfg.battery_margin', 'return charge - self.battery_needed(s)[0] < 0.0')),
    Defect('the last reading kept as it was', 'PR 70, a reading that stops', PLANS,
           'reading_that_stops_leaves or random_plans_come_home_with',
           swap(MISSION, 'return self._reading.charge(self._clock)', 'return self._reading.last')),
]

SETS = {'way_down': WAY_DOWN, 'battery': BUDGET}


def copy_to(place: Path) -> None:
    """Copy the packages' sources and tests, and nothing they were built into."""
    for p in PACKAGES:
        shutil.copytree(ROOT / 'src' / p, place / p, ignore=shutil.ignore_patterns(
            '__pycache__', '.pytest_cache', 'build', 'install', 'log'))


def put_in(defect: Defect, place: Path) -> str:
    """Put the defect into the copy; return why it could not be, '' if it is in."""
    if defect.patch:
        did = subprocess.run(['patch', '-p2', '--no-backup-if-mismatch', '-i',
                              str(PATCHES / defect.patch)], cwd=place, capture_output=True,
                             text=True)
        return '' if did.returncode == 0 else f'the patch does not fit: {did.stdout[-300:]}'
    for file, old, new in defect.edits:
        text = (place / file).read_text()
        if text.count(old) != 1:
            return f'{file} holds {text.count(old)} times: {old.strip()[:70]!r}'
        (place / file).write_text(text.replace(old, new))
    return ''


def run_test(place: Path, test: str, select: str, limit: float, stop: bool) -> Tuple[int, str]:
    """Run a test file's chosen tests in the copy; return pytest's code and what it said."""
    package, _, file = test.partition('/')
    path = os.pathsep.join([str(place / p) for p in PACKAGES]
                           + [os.environ.get('PYTHONPATH', '')])
    cmd = [sys.executable, '-m', 'pytest', '-q', '-p', 'no:cacheprovider', file, '-k', select]
    try:
        did = subprocess.run(cmd + (['-x'] if stop else []), cwd=place / package, text=True,
                             capture_output=True, timeout=limit,
                             env={**os.environ, 'PYTHONPATH': path, 'PYTHONDONTWRITEBYTECODE': '1',
                                  'COLUMNS': '200'})
    except subprocess.TimeoutExpired:
        return -1, f'not over after {limit:.0f} s'
    return did.returncode, did.stdout + did.stderr


def verdict(code: int, said: str) -> Tuple[bool, str]:
    """Return whether an assertion failed, and which; or what happened instead."""
    if code == 0:
        return False, 'NOT FOUND: the test passes'
    if code != 1:
        return False, f'the test did not run ({code}): {said.strip()[-200:]}'
    failed = re.search(r'^FAILED [^:]*::(.+?)(?: - |$)', said, re.M)
    lines = [x[4:].strip() for x in said.splitlines() if x.startswith('E  ') and x[4:].strip()]
    first = lines[0] if lines else ''
    if first.startswith(CRASHES):
        return False, f'the code only crashes: {first[:150]}'
    return True, f'{failed.group(1) if failed else "?"}: {first[:150]}'


def check(defects: Sequence[Defect], jobs: int, limit: float) -> int:
    """Run them all; print a line for each and return how many were not found."""
    with tempfile.TemporaryDirectory(prefix='mutation_') as top, \
            ThreadPoolExecutor(jobs) as pool:
        def one(k: int, d: Optional[Defect], test: str, select: str) -> Tuple[bool, str]:
            place = Path(top) / str(k)
            copy_to(place)
            why = put_in(d, place) if d is not None else ''
            code, said = (0, '') if why else run_test(place, test, select, limit, d is not None)
            shutil.rmtree(place, ignore_errors=True)
            if why:
                return False, f'NOT PUT IN: {why}'
            if d is None:
                return code == 0, '' if code == 0 else said[-1500:]
            return verdict(code, said)
        # Without a defect every one of the tests passes: per file, all that is asked of it.
        wanted: Dict[str, List[str]] = {}
        for d in defects:
            if d.select not in wanted.setdefault(d.test, []):
                wanted[d.test].append(d.select)
        plain = {pool.submit(one, -1 - k, None, t, ' or '.join(s)): t
                 for k, (t, s) in enumerate(wanted.items())}
        runs = [(d, pool.submit(one, k, d, d.test, d.select)) for k, d in enumerate(defects)]
        bad = 0
        for f, t in plain.items():
            ok, said = f.result()
            bad += not ok
            print(f'{"ok  " if ok else "FAIL"} without a defect, {t}{"" if ok else ": " + said}',
                  flush=True)
        of = {f: d for d, f in runs}
        for f in as_completed(of):
            (ok, said), d = f.result(), of[f]
            bad += not ok
            print(f'{"ok  " if ok else "FAIL"} {d.name} ({d.source})\n       {said}', flush=True)
        print(f'{len(runs)} defects, {bad} not found or not run')
        return bad


def main() -> int:
    """Run the command line."""
    p = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    p.add_argument('which', choices=sorted(SETS))
    p.add_argument('names', nargs='*', help='only the defects with one of these in the name')
    p.add_argument('--jobs', type=int, default=max(1, len(os.sched_getaffinity(0)) - 1))
    p.add_argument('--limit', type=float, default=240.0, help='s a test may take')
    a = p.parse_intermixed_args()
    defects = [d for d in SETS[a.which] if not a.names or any(n in d.name for n in a.names)]
    return 1 if not defects or check(defects, a.jobs, a.limit) else 0


if __name__ == '__main__':
    sys.exit(main())

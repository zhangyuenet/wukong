#!/usr/bin/env python3
# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
Run a keeper of a reading that stops over this skill's cases and score it.

    python3 scripts/evaluate.py                       # wukong's ChargeReading
    python3 scripts/evaluate.py --impl my_module:make
    python3 scripts/evaluate.py --check               # what scripts/check.sh runs

Built-in implementations: wukong (wukong_flight.battery.ChargeReading as it is now)
and four that must fail: trivial-last (the last sample is the charge, always),
trivial-stop (always stop), naive-read-time (a sample is as old as its last reading,
the default rate) and naive-default-rate (the right ages, the default rate, no stop
for a rate not measured).

An implementation is make(params) -> keeper. params: default_rate (of a full charge,
a second, to go by until a rate is measured), measure (s between two samples for a
rate to be measured), window (s a recent rate is measured over), fresh (s a sample is
the reading), silent (s after the last sample a reckoned charge is still budgeted
on). The keeper has:

  take(at, charge, flying)   a sample the link received at the time at (s): the charge
                             left, 0 to 1, and whether it was being spent as in
                             flight. The same sample is given again on every step
                             until the link has a newer one or it is fresh seconds old.
  ask(now) -> (charge, what) the charge to budget on at the time now, and what it is:
                             'reading', 'reckoned' or 'stop' (nothing to go on: do
                             not take off; in flight, go home). charge is not read
                             with 'stop'.

Each case is a small world (assets/cases.json): a battery that drains steadily once
the flight begins, a link that samples it every so often and repeats its last sample,
stretches in which the link receives nothing (lost), and stretches in which nothing
is given to the keeper (gap) while the link goes on receiving. The world is stepped
at 20 Hz, and on every step:

- what must be as the case expects, in each of its stretches (expect);
- unless it is 'stop', charge is never above the last sample given;
- unless it is 'stop', once the keeper has been given samples MEASURABLE apart in
  flight, by this script's own account of what it gave, charge is within OVER above
  and UNDER below the true charge.

A case passes with no step that breaks one of these. A case marked known_failure is
one wukong's implementation is known to fail: reported, not counted.

--check (for scripts/check.sh): wukong passes every case but its known failures, and
each of the four others fails at least one. Exit status 1 when a check fails.
"""

import argparse
import importlib
import json
import math
import os
import sys
from typing import Any, Callable, Dict, List, Tuple

HERE = os.path.dirname(os.path.abspath(__file__))
SKILL = os.path.dirname(HERE)
REPO = os.path.abspath(os.path.join(SKILL, '..', '..', '..'))

PARAMS = {'default_rate': 1.0 / 900.0, 'measure': 20.0, 'window': 60.0, 'fresh': 5.0,
          'silent': 30.0}
DT = 0.05              # s a step
REPEAT = 5.0           # s the link gives its last sample for
OVER = 0.002           # of a full charge: the most the charge kept may lie above the true
UNDER = 0.01           # and below it, on a steady drain

Make = Callable[[Dict[str, float]], Any]


class _Last:
    """The last sample is the charge, however old."""

    def __init__(self, params: Dict[str, float]) -> None:
        self.last = math.nan

    def take(self, at: float, charge: float, flying: bool) -> None:
        self.last = charge

    def ask(self, now: float) -> Tuple[float, str]:
        return self.last, 'stop' if math.isnan(self.last) else 'reading'


class _Stop:
    """Nothing is ever known."""

    def __init__(self, params: Dict[str, float]) -> None:
        pass

    def take(self, at: float, charge: float, flying: bool) -> None:
        pass

    def ask(self, now: float) -> Tuple[float, str]:
        return math.nan, 'stop'


class _Naive:
    """The default rate only; with read_time, a sample is as old as its last giving."""

    def __init__(self, params: Dict[str, float], read_time: bool) -> None:
        self.p, self.read_time = params, read_time
        self.last, self.at, self.now = math.nan, -math.inf, 0.0

    def take(self, at: float, charge: float, flying: bool) -> None:
        self.last, self.at = charge, (self.now if self.read_time else at)

    def ask(self, now: float) -> Tuple[float, str]:
        self.now = now
        age = now - self.at
        if age > self.p['silent']:
            return math.nan, 'stop'
        return (self.last - self.p['default_rate'] * age,
                'reading' if age <= self.p['fresh'] else 'reckoned')


def load(impl: str) -> Make:
    """Return the maker named on the command line."""
    if impl == 'wukong':
        sys.path.insert(0, os.path.join(REPO, 'src', 'wukong_flight'))
        from wukong_flight.battery import ChargeReading
        return lambda p: ChargeReading(p['default_rate'], p['measure'], p['window'],
                                       p['fresh'], p['silent'])
    builtin = {'trivial-last': _Last, 'trivial-stop': _Stop,
               'naive-read-time': lambda p: _Naive(p, True),
               'naive-default-rate': lambda p: _Naive(p, False)}
    if impl in builtin:
        return builtin[impl]
    module, _, name = impl.partition(':')
    sys.path.insert(0, os.getcwd())
    return getattr(importlib.import_module(module), name)


def cases() -> List[Dict]:
    """Return every case. All are generated worlds, so none is private."""
    return json.load(open(os.path.join(SKILL, 'assets', 'cases.json'), encoding='utf-8'))


def _within(t: float, spans: List[List[float]], closed: bool) -> bool:
    return any((a <= t < b) if closed else (a < t <= b) for a, b in spans)


def run(make: Make, case: Dict) -> str:
    """Step the case's world with a new keeper; return what it broke first, '' if nothing."""
    keeper = make(dict(PARAMS))
    every, begins = case.get('every', 1.0), case['flying_from']
    lost = [[a, math.inf if b is None else b] for a, b in case.get('lost', [])]
    gaps = case.get('gap', [])
    sample: List[float] = []
    given: List[float] = []        # the times of the samples given, taken in flight
    last = math.nan                # the last charge given
    for k in range(int(round(case['until'] / DT)) + 1):
        t = k * DT
        true = 1.0 - max(0.0, t - begins) / case['drain_s']
        if not _within(t, lost, False) and (not sample or t - sample[0] >= every - 1e-9):
            sample = [t, true]
        if sample and not _within(t, gaps, True) and t - sample[0] < REPEAT:
            keeper.take(sample[0], sample[1], sample[0] >= begins)
            last = sample[1]
            if sample[0] >= begins and sample[0] not in given[-1:]:
                given.append(sample[0])
        charge, what = keeper.ask(t)
        for a, b, want in case['expect']:
            if a <= t <= b and what != want:
                return f'at {t:.2f} s {what!r}, not {want!r}'
        if what == 'stop':
            continue
        if not charge <= last + 1e-9:
            return f'at {t:.2f} s the charge kept, {charge:.4f}, is above the last sample'
        measurable = given and given[-1] - given[0] >= PARAMS['measure'] + every
        if measurable and not true - UNDER <= charge <= true + OVER:
            return (f'at {t:.2f} s the charge kept is {charge:.4f} and the true one '
                    f'{true:.4f}')
    return ''


def score(make: Make, verbose: bool = True) -> Dict[str, bool]:
    """Return {case id: passed}, printing a line per case."""
    result = {}
    for c in cases():
        broke = run(make, c)
        result[c['id']] = not broke
        if verbose:
            tag = ' (known failure of wukong)' if c.get('known_failure') else ''
            print(f'{"FAIL" if broke else "pass"}  {c["id"]:34s} {c["split"]:8s}{broke}{tag}')
    return result


def check() -> int:
    """Run the checks of scripts/check.sh; return the exit status."""
    known = {c['id'] for c in cases() if c.get('known_failure')}
    wukong = score(load('wukong'), verbose=False)
    bad = sorted(k for k, ok in wukong.items() if not ok and k not in known)
    fixed = sorted(k for k, ok in wukong.items() if ok and k in known)
    counted = [k for k in wukong if k not in known]
    print(f'wukong passes {sum(wukong[k] for k in counted)}/{len(counted)} cases '
          f'(+{len(known)} known failure(s))')
    status = 0
    if bad:
        print('  FAIL: ' + ', '.join(bad))
        status = 1
    if fixed:
        print('  known failure(s) now pass, unmark them: ' + ', '.join(fixed))
    for name in ('trivial-last', 'trivial-stop', 'naive-read-time', 'naive-default-rate'):
        if all(score(load(name), verbose=False).values()):
            print(f'  FAIL: {name} passes every case: the cases cannot tell a method '
                  'from a guess')
            status = 1
    return status


def main(argv: List[str] = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--impl', default='wukong',
                    help='wukong, trivial-last, trivial-stop, naive-read-time, '
                         'naive-default-rate, or module:make')
    ap.add_argument('--check', action='store_true', help='the checks scripts/check.sh runs')
    args = ap.parse_args(argv)
    if args.check:
        return check()
    result = score(load(args.impl))
    print(f'{sum(result.values())}/{len(result)} cases pass')
    return 0 if all(result.values()) else 1


if __name__ == '__main__':
    sys.exit(main())

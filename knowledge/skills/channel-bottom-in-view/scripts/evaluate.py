#!/usr/bin/env python3
# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
Run a channel-bottom visibility function over this skill's cases and score it.

    python3 scripts/evaluate.py                       # wukong's channel_bottom_share
    python3 scripts/evaluate.py --impl my_module:share
    python3 scripts/evaluate.py --check               # what scripts/check.sh runs

Built-in implementations: wukong (geometry.channel_bottom_share as it is now) and two
trivial baselines: trivial-none (never anything in view) and trivial-all (always all).

A function is share(camera, start, end, outward, lip_top, depth, width) -> float:
  camera   (north, east, up) of the lens, metres
  start, end  (north, east) of the channel's centre line, the stretch asked about
  outward  (north, east) unit vector across the channel, towards its outer lip (away
           from the building); the camera is usually on this side
  lip_top  height of the outer lip's top, metres, in the camera's frame
  depth    how far the bottom lies below the lip's top, metres
  width    the bottom's width, from the lip's inner face to the other side, metres
  returns  the share (0..1) of that bottom with a clear line to the camera

A case passes when the share is within TOLERANCE of the truth (ray casting the
scene's geometry, scripts/extract_cases.py). A case marked known_failure is one
wukong's implementation is known to fail: reported, not counted.

--check (for scripts/check.sh): wukong passes every case but its known failures,
and each trivial baseline fails at least one case. A known failure that now passes
is reported, so the case can be unmarked. Exit status 1 when a check fails.
"""

import argparse
import importlib
import json
import os
import sys
from typing import Callable, Dict, List

HERE = os.path.dirname(os.path.abspath(__file__))
SKILL = os.path.dirname(HERE)
REPO = os.path.abspath(os.path.join(SKILL, '..', '..', '..'))

# A tenth of the bottom: the truth samples 41 points across and 21 along, and a
# photo's view of the bottom is reported partly inspected below a third.
TOLERANCE = 0.1

Share = Callable[..., float]


def load(impl: str) -> Share:
    """Return the function named on the command line."""
    if impl == 'wukong':
        sys.path.insert(0, os.path.join(REPO, 'src', 'wukong_perception'))
        from wukong_perception.geometry import channel_bottom_share
        return channel_bottom_share
    if impl == 'trivial-none':
        return lambda *a, **k: 0.0
    if impl == 'trivial-all':
        return lambda *a, **k: 1.0
    module, _, name = impl.partition(':')
    sys.path.insert(0, os.getcwd())
    return getattr(importlib.import_module(module), name)


def cases() -> List[Dict]:
    """Return every case. All are from simulation, so none is private."""
    return json.load(open(os.path.join(SKILL, 'assets', 'cases.json'), encoding='utf-8'))


def score(share: Share, verbose: bool = True) -> Dict[str, bool]:
    """Return {case id: passed}, printing a line per case."""
    result = {}
    for c in cases():
        got = float(share(c['camera'], c['start'], c['end'], c['outward'], c['lip_top'],
                          c['depth'], c['width']))
        ok = abs(got - c['truth']) <= TOLERANCE
        result[c['id']] = ok
        if verbose:
            tag = ' (known failure of wukong)' if c.get('known_failure') else ''
            print(f'{"pass" if ok else "FAIL"}  {c["id"]:62s} {c["view"]:5s} '
                  f'truth {c["truth"]:4.2f}  got {got:4.2f}{tag}')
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
    for name in ('trivial-none', 'trivial-all'):
        if all(score(load(name), verbose=False).values()):
            print(f'  FAIL: {name} passes every case: the cases cannot tell a method '
                  'from a guess')
            status = 1
    return status


def main(argv: List[str] = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--impl', default='wukong',
                    help='wukong, trivial-none, trivial-all, or module:function')
    ap.add_argument('--check', action='store_true', help='the checks scripts/check.sh runs')
    args = ap.parse_args(argv)
    if args.check:
        return check()
    result = score(load(args.impl))
    print(f'{sum(result.values())}/{len(result)} cases pass')
    return 0 if all(result.values()) else 1


if __name__ == '__main__':
    sys.exit(main())

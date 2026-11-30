#!/usr/bin/env python3
# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
Run a ground-height estimator over this skill's cases and score it.

    python3 scripts/evaluate.py                       # wukong's ground_height
    python3 scripts/evaluate.py --impl my_module:estimate_ground
    python3 scripts/evaluate.py --check               # what scripts/check.sh runs

Built-in implementations: wukong (ground_height as it is now), wukong-spike-only
(the rule before commit 09ee837), and two trivial baselines: trivial-zero (always
the takeoff level) and trivial-none (never in view).

An estimator is a function (points, context) -> Optional[float]:
  points   (N, 3) float array of (north, east, up) in metres, up relative to the
           takeoff point as the vehicle's own estimate has it, roll and pitch removed
  context  dict: 'scan' (N,) index of the scan each point came from; 'poses'
           (S, 6) the vehicle pose of each scan (north, east, up, heading, roll,
           pitch; radians); 'labels' (S,) what each scan was for; 'depth_range' in
           metres, along the optical axis; 'camera' {'width', 'height', 'hfov'} of
           the depth image (pixels, radians), points kept from every 4th pixel
  returns  the ground's height, or None for "the ground is not in view"

A case passes when the estimate is within TOLERANCE of the truth; where the ground
was not in view, None passes too. A case marked known_failure is one wukong's
implementation is known to fail: it is reported, not counted.

--check (for scripts/check.sh): wukong passes every case but its known failures,
and each trivial baseline fails at least one case (else the cases cannot tell a
method from a guess). A known failure that now passes is reported, so the case
can be unmarked. Exit status 1 when a check fails.
"""

import argparse
import importlib
import json
import os
import sys
from typing import Callable, Dict, List, Optional, Tuple

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SKILL = os.path.dirname(HERE)
REPO = os.path.abspath(os.path.join(SKILL, '..', '..', '..'))

# The estimates move with the vehicle's own altitude error (0.1-0.2 m in these
# runs). Downstream, 0.4 m still puts the gutter inside the photo's crop.
TOLERANCE = 0.4
# The depth camera of the PX4 x500_depth model in Gazebo.
CAMERA = {'width': 640, 'height': 480, 'hfov': 1.274}

Estimator = Callable[[np.ndarray, Dict], Optional[float]]


def _wukong(min_points: Optional[int] = None) -> Estimator:
    sys.path.insert(0, os.path.join(REPO, 'src', 'wukong_perception'))
    from wukong_perception.heightmap import ground_height
    kw = {} if min_points is None else {'min_points': min_points}
    # In flight wukong falls back to the takeoff level (default 0.0); asked here
    # whether it saw the ground at all.
    return lambda points, context: ground_height(points[:, 2], default=None, **kw)


def load(impl: str) -> Estimator:
    """Return the estimator named on the command line."""
    if impl == 'wukong':
        return _wukong()
    if impl == 'wukong-spike-only':
        return _wukong(min_points=0)
    if impl == 'trivial-zero':
        return lambda points, context: 0.0
    if impl == 'trivial-none':
        return lambda points, context: None
    module, _, name = impl.partition(':')
    sys.path.insert(0, os.getcwd())
    return getattr(importlib.import_module(module), name)


def cases() -> List[Tuple[Dict, Optional[str]]]:
    """Return (case, data path or None when a private case is absent) for every case."""
    out = []
    for c in json.load(open(os.path.join(SKILL, 'assets', 'cases.json'))):
        base = c.get('derived_from', c['id'])
        # Real-world cases stay out of the repository (docs/KNOWLEDGE.md section 3).
        where = (os.path.join(REPO, 'private', 'knowledge', os.path.basename(SKILL))
                 if c.get('private') else os.path.join(SKILL, 'assets', 'cases'))
        path = os.path.join(where, base + '.npz')
        out.append((c, path if os.path.exists(path) or not c.get('private') else None))
    return out


def score(estimate: Estimator, verbose: bool = True) -> Dict[str, bool]:
    """Return {case id: passed} over every case present, printing a line per case."""
    result = {}
    for c, path in cases():
        if path is None:
            if verbose:
                print(f'skip  {c["id"]:36s} private case, not on this machine')
            continue
        z = np.load(path)
        shift = c.get('shift', 0.0)
        points = z['points'].astype(np.float64)
        points[:, 2] += shift
        poses = z['poses'].astype(np.float64)
        poses[:, 2] += shift
        context = {'scan': z['scan'], 'poses': poses, 'labels': [str(s) for s in z['labels']],
                   'depth_range': c['depth_range'], 'camera': dict(CAMERA)}
        got = estimate(points, context)
        ok = (not c['ground_visible']) if got is None else abs(got - c['truth']) <= TOLERANCE
        result[c['id']] = ok
        if verbose:
            shown = 'None' if got is None else f'{got:6.2f}'
            seen = 'in view' if c['ground_visible'] else 'not in view'
            tag = ' (known failure of wukong)' if c.get('known_failure') else ''
            print(f'{"pass" if ok else "FAIL"}  {c["id"]:36s} ground {seen:11s} '
                  f'truth {c["truth"]:5.2f}  estimate {shown}{tag}')
    return result


def check() -> int:
    """Run the checks of scripts/check.sh; return the exit status."""
    known = {c['id'] for c, _ in cases() if c.get('known_failure')}
    wukong = score(load('wukong'), verbose=False)
    bad = sorted(k for k, ok in wukong.items() if not ok and k not in known)
    fixed = sorted(k for k, ok in wukong.items() if ok and k in known)
    status = 0
    counted = [k for k in wukong if k not in known]
    print(f'wukong passes {sum(wukong[k] for k in counted)}/{len(counted)} cases '
          f'(+{len(known)} known failure(s))')
    if bad:
        print('  FAIL: ' + ', '.join(bad))
        status = 1
    if fixed:
        print('  known failure(s) now pass, unmark them: ' + ', '.join(fixed))
    for name in ('trivial-zero', 'trivial-none'):
        if all(score(load(name), verbose=False).values()):
            print(f'  FAIL: {name} passes every case: the cases cannot tell a method '
                  'from a guess')
            status = 1
    return status


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    p.add_argument('--impl', default='wukong',
                   help='wukong, wukong-spike-only, trivial-zero, trivial-none, '
                        'or module:function')
    p.add_argument('--check', action='store_true', help='the checks scripts/check.sh runs')
    args = p.parse_args()
    if args.check:
        return check()
    result = score(load(args.impl))
    print(f'{sum(result.values())}/{len(result)} cases pass ({args.impl})')
    return 0 if all(result.values()) else 1


if __name__ == '__main__':
    sys.exit(main())

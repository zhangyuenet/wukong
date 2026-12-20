#!/usr/bin/env python3
# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
Cut the evaluation cases of this skill out of saved Gazebo runs (maintainers only).

    python3 knowledge/skills/ground-height-from-histogram/scripts/extract_cases.py

Needs the local evaluation runs listed in CASES (log/eval_m2/..., kept with a KEEP
file, not in the repository). Each case is what a ground estimator would have been
given at one moment of a flight: the points of the first `upto` + 1 scans, as they
were converted with the pose at the time. Writes assets/cases/<id>.npz and
assets/cases.json.

DERIVED cases reuse a case's data with every height shifted (points and poses):
taking off from a spot `shift` metres off the surrounding ground. All the Gazebo
ground is at the takeoff level, so without them an estimator that always answers
"the takeoff level" would pass every case.
"""

import json
import os
from typing import Dict, List

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SKILL = os.path.dirname(HERE)
REPO = os.path.abspath(os.path.join(SKILL, '..', '..', '..'))

# Points within this distance of the true ground, and how many of them, for the
# ground to count as in view.
NEAR = 0.15
VISIBLE = 300

CASES: List[Dict] = [
    {'id': '10m-clean-first-scan', 'run': 'log/eval_m2/20261129-212155/clean', 'upto': 0,
     'note': 'First look-around scan after takeoff at 6 m with a 10 m depth range: '
             'no ground in view, only the lowest parts of walls.'},
    {'id': '10m-clean-wall-band', 'run': 'log/eval_m2/20261129-212155/clean', 'upto': 22,
     'note': 'The trap: no ground in view; the bottom image rows on walls 9-11 m away '
             'fill the top bin of the -1.5..1.5 m window (73 points, 4x the mean bin is '
             '67). A spike-only rule returns 1.48 m.'},
    {'id': '10m-basic-low-ring', 'run': 'log/eval_m2/20261129-214334/basic', 'upto': 30,
     'note': '10 m depth range, after the descent to the low ring (4.5 m): the ground '
             'is in view for the first time.'},
    {'id': '18m-basic-look-around', 'run': 'log/eval_m2/20261129-194712/basic', 'upto': 7,
     'note': '18.5 m depth range, the full look-around from 6 m: ground in view.'},
    {'id': '18m-two-storey-survey', 'run': 'log/eval_m2/20261129-194712/two_storey',
     'upto': 20,
     'note': '18.5 m depth range, two-storey house mid-survey: many wall points near '
             'the ground.'},
]

# Taking off from a deck or porch 0.8 m above the yard: the yard is at -0.8 m.
RAISED = -0.8
DERIVED: List[Dict] = [
    {'id': base + '-raised-takeoff', 'derived_from': base, 'shift': RAISED,
     'note': 'As ' + base + ', taken off from 0.8 m above the surrounding ground.'}
    for base in ('10m-clean-first-scan', '10m-clean-wall-band', '10m-basic-low-ring',
                 '18m-basic-look-around', '18m-two-storey-survey')]

# Cases wukong's implementation is known to fail: reported, not required to pass.
KNOWN_FAILURES = {
    '10m-basic-low-ring-raised-takeoff':
        'with the window moved 0.8 m up the walls, the ground peak is under 4x the mean bin '
        '(episode 2026-11-30-ground-raised-takeoff)',
}


def main() -> None:
    out = os.path.join(SKILL, 'assets', 'cases')
    os.makedirs(out, exist_ok=True)
    index = []
    for c in CASES:
        z = np.load(os.path.join(REPO, c['run'], 'mission', 'scans.npz'))
        names = sorted((k for k in z.files if k.startswith('scan')),
                       key=lambda k: int(k[4:]))[:c['upto'] + 1]
        clouds = [z[k].astype(np.float32) for k in names]
        points = np.concatenate(clouds)
        scan = np.concatenate([np.full(len(p), i, np.uint16) for i, p in enumerate(clouds)])
        poses = np.asarray(z['poses'][:len(names)], dtype=np.float64)
        labels = np.array([str(s) for s in z['labels'][:len(names)]])
        np.savez_compressed(os.path.join(out, c['id'] + '.npz'), points=points, scan=scan,
                            poses=poses, labels=labels)
        near = int((np.abs(points[:, 2]) < NEAR).sum())
        index.append({
            'id': c['id'], 'truth': 0.0, 'ground_visible': near >= VISIBLE,
            'points': len(points), 'scans': len(names),
            'camera_height': round(float(poses[-1][2]), 2),
            'depth_range': 10.0 if c['id'].startswith('10m') else 18.5,
            'source': c['run'] + f' (scans 0-{c["upto"]})', 'note': c['note'],
            'split': 'dev', 'added_in': '1.0'})
        print(f'{c["id"]:24s} {len(points):6d} points, {near:4d} within {NEAR} m of the ground')
    for d in DERIVED:
        base = next(c for c in index if c['id'] == d['derived_from'])
        index.append({**base, 'id': d['id'], 'truth': base['truth'] + d['shift'],
                      'camera_height': round(base['camera_height'] + d['shift'], 2),
                      'derived_from': d['derived_from'], 'shift': d['shift'],
                      'source': base['source'] + f', heights shifted by {d["shift"]} m',
                      'note': d['note']})
    for c in index:
        if c['id'] in KNOWN_FAILURES:
            c['known_failure'] = KNOWN_FAILURES[c['id']]
    with open(os.path.join(SKILL, 'assets', 'cases.json'), 'w') as f:
        json.dump(index, f, indent=2)
        f.write('\n')


if __name__ == '__main__':
    main()

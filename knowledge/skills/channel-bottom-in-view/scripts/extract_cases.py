#!/usr/bin/env python3
# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
Cut this skill's cases from wukong's Gazebo runs (for maintainers).

    python3 scripts/extract_cases.py log/eval_m2/<run>/<scene> ... > cases.json

For every gutter photo of a run: where the lens truly was (the vehicle's true pose,
sim/truth_pose.py, and the camera's mount: the fixed forward camera, or the gimbal
at its measured pitch), the stretch of gutter the judged part of the photo truly
showed (sim/evaluate.py), and the truth: the share of that stretch's bottom with a
clear line to the lens, by ray casting the scene's own geometry (sim/raycast.py, the
lip and every other static part, debris left out). The closed form this skill
describes is not used here, so the cases can test it. Also kept, as evidence but not
scored: what the judge said and whether debris lay below the lip there.
"""

import json
import math
import os
import sys
from typing import Dict, List, Optional, Sequence

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, '..', '..', '..', '..'))
sys.path.insert(0, os.path.join(REPO, 'sim'))
sys.path.insert(0, os.path.join(REPO, 'src', 'wukong_perception'))
import evaluate  # noqa: E402
import numpy as np  # noqa: E402
import raycast  # noqa: E402
from wukong_perception.geometry import photo_lens  # noqa: E402

LIP = 0.13            # m, the lip's top above the bottom (sim/buildings.py)
# The bottom between the inner faces of the back and the lip, which stand on the
# edges of a plate 0.16 m wide, each 0.02 m thick (sim/buildings.py, add_gutter).
# 槽底在后壁和外沿两个内表面之间：两者立在 0.16 米宽底板的两边，各厚 0.02 米。
WIDTH = 0.14
ALONG, ACROSS = 21, 41  # bottom points sampled: finer than a method needs


def lens(pose: Sequence[float]) -> np.ndarray:
    """Return the lens position (north, east, up) for a 6-value or 8-value pose."""
    return np.array(photo_lens(pose))


def outward(g: Dict) -> np.ndarray:
    b = math.radians(g['side_bearing_deg'])
    return np.array([math.cos(b), math.sin(b)])


def bottom_points(g: Dict, lo: float, hi: float) -> np.ndarray:
    """Points on the bottom of g between lo and hi m along it, from the house side to the lip."""
    a, b = np.array(g['from'], float), np.array(g['to'], float)
    u = (b - a) / np.linalg.norm(b - a)
    out = outward(g)
    pts = []
    for s in np.linspace(lo, hi, ALONG):
        for c in np.linspace(-WIDTH / 2 + 0.005, WIDTH / 2 - 0.005, ACROSS):
            p = a + u * s + out * c
            pts.append((p[0], p[1], g['height']))
    return np.array(pts)


def visible_share(cam: np.ndarray, pts: np.ndarray, tris: np.ndarray) -> float:
    """Share of pts with nothing of tris between them and cam (in ENU for the ray caster)."""
    o = np.array([cam[1], cam[0], cam[2]])
    ends = np.column_stack([pts[:, 1], pts[:, 0], pts[:, 2]])
    d = ends - o
    dist = np.linalg.norm(d, axis=1)
    hit = raycast.hit_triangles(o, d / dist[:, None], tris)
    return float(np.mean(hit >= dist - 0.005))


def cases_of(run: str) -> List[Dict]:
    scene = os.path.basename(os.path.normpath(run))
    truth = json.load(open(os.path.join(run, 'truth.json')))
    report = json.load(open(os.path.join(run, 'mission', 'report.json')))
    poses = evaluate.TruePoses(os.path.join(run, 'truth_poses.jsonl'))
    world = os.path.join(REPO, 'sim', 'generated', scene, f'wukong_{scene}.sdf')
    tris = raycast.load_triangles(world, skip_debris=True)
    out = []
    for p in report['photos']:
        x = p.get('extra', {})
        if not x.get('columns') or p['needs_attention'] in evaluate.NOT_INSPECTED:
            continue
        pose = poses.at(x.get('t'))
        if pose is None:
            continue
        rec = x.get('pose') or []
        if len(rec) >= 8:
            pose = (*pose[:6], rec[6], rec[7])
        parts = [q for q in evaluate.seen(x, truth['gutters'], pose) if q[2] - q[1] > 0.3]
        if not parts:
            continue
        g, lo, hi = max(parts, key=lambda q: q[2] - q[1])
        cam = lens(pose)
        a, b = np.array(g['from'], float), np.array(g['to'], float)
        u = (b - a) / np.linalg.norm(b - a)
        below = False
        for d in g.get('debris', []):
            ends = [evaluate._param(d[k], g['from'], g['to'])[0] for k in ('from', 'to')]
            if d.get('top', 1.0) < LIP and min(ends) < hi and max(ends) > lo:
                below = True
        # Named after the photo (the drone's gutter and segment), unique in a run.
        name = ''.join(ch if ch.isalnum() else '-' for ch in x['gutter']).strip('-')
        out.append({
            'id': (f'{os.path.basename(os.path.dirname(os.path.normpath(run)))}-{scene}-{name}'
                   f'-{x["segment"]}'),
            'camera': [round(float(v), 3) for v in cam],
            'start': [round(float(v), 3) for v in a + u * lo],
            'end': [round(float(v), 3) for v in a + u * hi],
            'outward': [round(float(v), 4) for v in outward(g)],
            'lip_top': round(g['height'] + LIP, 3),
            'depth': LIP,
            'width': WIDTH,
            'truth': round(visible_share(cam, bottom_points(g, lo, hi), tris), 3),
            'view': 'above' if len(rec) >= 8 else 'level',
            'judged': p['needs_attention'],
            'debris_below_lip': bool(below),
            'source': f'{os.path.relpath(run, REPO)} (photo {x["gutter"]} segment {x["segment"]})',
            'inline': True,
        })
    return out


def main(argv: Optional[List[str]] = None) -> int:
    runs = sys.argv[1:] if argv is None else argv
    cases = [c for r in runs for c in cases_of(r)]
    json.dump(cases, sys.stdout, indent=1)
    print(file=sys.stderr)
    for c in cases:
        print(f"{c['id']:60s} {c['view']:5s} truth {c['truth']:.2f} judged {c['judged']}"
              f"{' (debris below the lip)' if c['debris_below_lip'] else ''}", file=sys.stderr)
    return 0


if __name__ == '__main__':
    sys.exit(main())

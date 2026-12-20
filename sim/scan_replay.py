#!/usr/bin/env python3
# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
Find the eaves again from the scans of a Gazebo run, and compare them with the truth.

    python3 sim/scan_replay.py log/eval_m2/20261127-105603/two_storey
    python3 sim/scan_replay.py --align none,heading,truth log/eval_m2/*/two_storey

Reads what run_task saved after the survey (mission/scans.npz: every scan's
points, the pose it was converted with, its label) and the run's truth.json,
then measures the eaves as HouseTask does after the survey: a height map of
the survey scans (the ground from all of them), the building nearest the
truth's target, edge cells, eave lines; in a row, only the target unit and
2 m either side. Each --align way of lining the scans up is tried in turn:
  none        as converted, with the pose at the time
  heading     register.align_scans, as HouseTask does: a heading correction
              (and a small shift) per scan, onto all the others
  truth       each scan fitted to the true world (the scenario's mesh): what
              lining up could at best give, and each scan's pose error
用 Gazebo 运行保存的扫描重新提取屋檐并与真值比较；可选不同的扫描对齐方式，
truth 表示按真实几何对齐（对齐所能达到的上限，同时给出每次扫描的位姿误差）。
"""

import argparse
import json
import math
import os
import sys
from typing import Dict, List, Optional, Sequence, Tuple

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import numpy as np  # noqa: E402
from perception_check import compare  # noqa: E402
import raycast  # noqa: E402

from wukong_perception.geometry import Eave  # noqa: E402
from wukong_perception.heightmap import (buildings, eave_lines, edge_cells,  # noqa: E402
                                         ground_height, HeightMap, Rectangle)
from wukong_perception.register import align_scans  # noqa: E402

# Scans along the way look past the house, a roof look sees only roof
# (HouseTask._survey_scans). 沿途的扫描不对着房屋；从屋顶上方看只看到屋面。
NOT_SURVEY = ('look around', 'look ahead', 'way check', 'roof look')


def load_run(run: str) -> Tuple[List[np.ndarray], np.ndarray, List[str], dict, str]:
    """Return (clouds, poses, labels, truth, scenario) of an eval run's scenario directory."""
    z = np.load(os.path.join(run, 'mission', 'scans.npz'))
    # By number: as text, scan100 comes before scan11, and every scan after it would
    # take another's pose and label.
    names = sorted((k for k in z.files if k.startswith('scan')), key=lambda k: int(k[4:]))
    clouds = [z[k].astype(np.float64) for k in names]
    truth = json.load(open(os.path.join(run, 'truth.json')))
    return clouds, z['poses'], [str(s) for s in z['labels']], truth, os.path.basename(run)


def _mesh(scenario: str) -> np.ndarray:
    """Return the scenario's triangles in (north, east, up), trees included, with the ground."""
    world = os.path.join(HERE, 'generated', scenario, f'wukong_{scenario}.sdf')
    tris = np.concatenate([raycast.load_triangles(world),
                           raycast.box_triangles(raycast.load_boxes(world))])[:, :, [1, 0, 2]]
    g = np.array([[[-300, -300, 0], [300, -300, 0], [300, 300, 0]],
                  [[-300, -300, 0], [300, 300, 0], [-300, 300, 0]]], float)
    return np.concatenate([tris, g])


def _nearest_planes(points: np.ndarray, tris: np.ndarray):
    """Per point: distance to the nearest triangle, and that triangle's plane (normal, offset)."""
    a, b, c = tris[:, 0], tris[:, 1], tris[:, 2]
    n = np.cross(b - a, c - a)
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    best_d = np.full(len(points), np.inf)
    best_j = np.zeros(len(points), int)
    for i0 in range(0, len(points), 1000):
        p = points[i0:i0 + 1000]
        rel = p[:, None, :] - a[None]
        h = np.einsum('ptk,tk->pt', rel, n)
        q = p[:, None, :] - h[..., None] * n[None]
        inside = np.ones(h.shape, bool)
        for u, v in ((a, b), (b, c), (c, a)):
            inside &= np.einsum('ptk,tk->pt', np.cross(v - u, q - u[None]), n) >= -1e-9
        d = np.where(inside, np.abs(h), np.inf)
        for u, v in ((a, b), (b, c), (c, a)):
            ab = v - u
            t = np.clip(np.einsum('ptk,tk->pt', p[:, None, :] - u[None], ab)
                        / np.maximum(np.einsum('tk,tk->t', ab, ab), 1e-12), 0, 1)
            d = np.minimum(d, np.linalg.norm(p[:, None, :] - (u[None] + t[..., None] * ab[None]),
                                             axis=2))
        j = d.argmin(1)
        best_d[i0:i0 + 1000] = d[np.arange(len(p)), j]
        best_j[i0:i0 + 1000] = j
    return best_d, n[best_j], np.einsum('pk,pk->p', n[best_j], a[best_j])


def fit_to_truth(cloud: np.ndarray, centre: Sequence[float], tris: np.ndarray,
                 iterations: int = 8) -> Tuple[float, np.ndarray, float, float]:
    """
    Fit a heading correction about centre and a shift that put cloud on the true world.

    Returns (heading correction in degrees, shift (north, east, up), median
    distance before, after). The correction is minus the scan's pose error.
    """
    rng = np.random.default_rng(0)
    p = cloud[rng.choice(len(cloud), min(len(cloud), 1500), replace=False)]
    c = np.array([centre[0], centre[1]])
    yaw, t = 0.0, np.zeros(3)

    def moved(yaw, t):
        cs, sn = math.cos(yaw), math.sin(yaw)
        rel = p[:, :2] - c
        q = np.column_stack([c[0] + cs * rel[:, 0] - sn * rel[:, 1],
                             c[1] + sn * rel[:, 0] + cs * rel[:, 1], p[:, 2]])
        return q + t

    d0, _, _ = _nearest_planes(p, tris)
    for _ in range(iterations):
        q = moved(yaw, t)
        d, n, off = _nearest_planes(q, tris)
        ok = d < 1.5
        if ok.sum() < 50:
            break
        r = np.einsum('pk,pk->p', n[ok], q[ok]) - off[ok]
        rel = q[ok, :2] - c
        jy = n[ok, 0] * -rel[:, 1] + n[ok, 1] * rel[:, 0]
        J = np.column_stack([jy, n[ok]])
        step = -np.linalg.solve(J.T @ J + np.diag([1e-2, 1e-3, 1e-3, 1e-3]), J.T @ r)
        yaw += step[0]
        t += step[1:]
        if abs(step[0]) < 1e-4 and np.linalg.norm(step[1:]) < 0.005:
            break
    d1, _, _ = _nearest_planes(moved(yaw, t), tris)
    return math.degrees(yaw), t, float(np.median(d0)), float(np.median(d1))


def apply(cloud: np.ndarray, centre: Sequence[float], yaw_deg: float,
          shift: Sequence[float]) -> np.ndarray:
    """Turn cloud by yaw_deg about centre (north, east), then shift it."""
    y = math.radians(yaw_deg)
    cs, sn = math.cos(y), math.sin(y)
    rel = cloud[:, :2] - np.asarray(centre[:2])
    out = cloud.copy()
    out[:, 0] = centre[0] + cs * rel[:, 0] - sn * rel[:, 1]
    out[:, 1] = centre[1] + sn * rel[:, 0] + cs * rel[:, 1]
    return out + np.asarray(shift)


def target_gutters(truth: dict) -> List[dict]:
    return [g for g in truth['gutters'] if g.get('target', True)]


def _row_window(truth: dict, margin: float = 2.0) -> Optional[Rectangle]:
    """Return the target unit of a row and margin m either side as a rectangle (None: detached)."""
    rows = [b for b in truth.get('buildings', []) if b['kind'] == 'row' and b['target']]
    if not rows:
        return None
    pts = np.array([c for f in rows[0]['footprints'] for c in f['corners']], float)
    g = [g for g in target_gutters(truth) if 'north' in g['name'] or 'south' in g['name']][0]
    a, b = np.array(g['from'], float), np.array(g['to'], float)
    d = (b - a) / np.linalg.norm(b - a)
    centre = pts.mean(0)
    across = np.array([-d[1], d[0]])
    lo, hi = sorted(((a - centre) @ d, (b - centre) @ d))
    width = float(np.ptp((pts - centre) @ across)) + 4.0
    mid = centre + d * (lo + hi) / 2
    return Rectangle((float(mid[0]), float(mid[1])), hi - lo + 2 * margin, width,
                     math.degrees(math.atan2(d[1], d[0])))


def measure(clouds: Sequence[np.ndarray], labels: Sequence[str], truth: dict) -> List[Eave]:
    """Measure the eaves as HouseTask does after the survey."""
    from wukong_mission.house_task import clip_to_window
    kept = [c for c, lab in zip(clouds, labels) if not lab.startswith(NOT_SURVEY)]
    ground = ground_height(np.vstack(clouds)[:, 2])
    hm = HeightMap.from_points(np.vstack(kept), res=0.2, ground_level=ground)
    g = target_gutters(truth)
    aim = np.mean([np.add(x['from'], x['to']) / 2 for x in g], axis=0)
    found = buildings(hm, (0.0, 0.0), min_height=2.5, min_area=20.0)
    if not found:
        return []

    def dist(b):
        n, e = np.nonzero(b.cells)
        ne = np.column_stack([hm.origin[0] + (n + 0.5) * hm.res,
                              hm.origin[1] + (e + 0.5) * hm.res])
        return float(np.min(np.hypot(*(ne - aim).T)))
    target = min(found, key=dist)
    eaves = eave_lines(hm, edge_cells(hm, target.cells), building=target.cells)
    window = _row_window(truth)
    if window is not None:
        eaves = clip_to_window(eaves, window, margin=1.0)
    return eaves


def score(eaves: Sequence[Eave], truth: dict, verbose: bool) -> Tuple[int, int, float]:
    """Return (missed, extra, worst offset from the line in m), printing the details if verbose."""
    rows, extra = compare(eaves, target_gutters(truth))
    worst = 0.0
    for name, status, detail in rows:
        if status == 'found':
            worst = max(worst, float(detail.split(' m from the line')[0].split(', ')[-1]))
        if verbose:
            print(f'      {name:<26} {status:<7} {detail}')
    if verbose:
        for e in extra:
            print(f'      EXTRA {e.name}: {e.start} -> {e.end} at {e.height:.2f} m')
    return sum(s == 'MISSED' for _, s, _ in rows), len(extra), worst


def aligned(how: str, clouds: Sequence[np.ndarray], poses: np.ndarray, labels: Sequence[str],
            scenario: str, cache: Dict[str, list]) -> List[np.ndarray]:
    """Return the clouds lined up the given way."""
    if how == 'none':
        return list(clouds)
    if how == 'heading':
        out, _ = align_scans(clouds, [p[:2] for p in poses],
                             survey=[not lab.startswith(NOT_SURVEY) for lab in labels])
        return out
    if how == 'truth':
        if 'truth' not in cache:
            tris = _mesh(scenario)
            cache['truth'] = [fit_to_truth(c, p[:2], tris) for c, p in zip(clouds, poses)]
        return [apply(c, p[:2], f[0], f[1]) for c, p, f in zip(clouds, poses, cache['truth'])]
    raise ValueError(how)


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('runs', nargs='+', help='eval run scenario directories')
    ap.add_argument('--align', default='none,heading',
                    help='comma-separated: none, heading, truth')
    ap.add_argument('--errors', action='store_true',
                    help="print each scan's pose error (fitted to the true world)")
    ap.add_argument('-v', '--verbose', action='store_true')
    args = ap.parse_args(argv)
    ways = args.align.split(',')
    total = {w: [0, 0] for w in ways}
    for run in args.runs:
        # Older runs kept no truth.json, and their scenario may have changed since.
        # 较早的运行没有保存真值，场景之后可能改过。
        if not all(os.path.exists(os.path.join(run, f))
                   for f in ('mission/scans.npz', 'truth.json')):
            continue
        clouds, poses, labels, truth, scenario = load_run(run)
        cache: Dict[str, list] = {}
        print(f'== {run}: {len(clouds)} scans')
        if args.errors:
            aligned('truth', clouds, poses, labels, scenario, cache)
            for k, (lab, f) in enumerate(zip(labels, cache['truth'])):
                print(f'   {k:2d} {lab[:28]:28s} heading error {-f[0]:+5.2f} deg, shift '
                      f'{-f[1][0]:+.2f} {-f[1][1]:+.2f} {-f[1][2]:+.2f} m; '
                      f'median {f[2]:.3f} -> {f[3]:.3f} m')
        for w in ways:
            eaves = measure(aligned(w, clouds, poses, labels, scenario, cache), labels, truth)
            missed, extra, worst = score(eaves, truth, args.verbose)
            total[w][0] += missed
            total[w][1] += extra
            print(f'   {w:6s} {len(eaves):2d} eaves: {missed} missed, {extra} extra, '
                  f'worst {worst:.2f} m off the line')
    print('total: ' + '; '.join(f'{w} {m} missed, {e} extra' for w, (m, e) in total.items()))
    return 0


if __name__ == '__main__':
    sys.exit(main())

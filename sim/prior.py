#!/usr/bin/env python3
# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
Make a site prior for a generated scene, as open airborne lidar would give it, with errors.

    python3 sim/prior.py sim/generated/close_neighbours --offset 1.2,-1.6 --grown 2 \
        --missing house/addition,tree_3_spruce

sim/scenario.py calls write() for a scenario with a `prior:` section:

    prior:
      offset: [1.2, -1.6]      # m (north, east): where the prior shows things, less where
                               # they are; the whole prior is off by this
      trees_grown: 2.0         # m the trees grew since the data was taken: the prior shows
                               # them this much lower, and a quarter of it narrower
      missing: [house/addition, tree_3_spruce]   # not in the prior: built or planted since
                               # (a building, a block "building/block", or a tree)
      parked: [[0.3, 0.2, 0]]  # in the prior only: a car parked there when the data was
                               # taken, gone since; (north, east, heading deg) of its middle
      position_error: 2.5      # m: what the prior says of its own positions
      date: '2023-05-20'       # when the data was taken
      snow: true               # today's weather: snow lies on the site
      heights: false           # no height grids, only the weather

Heights are the world's own surfaces, seen straight down (the highest surface over each
cell), as a lidar's first returns are: the buildings' in one layer, the trees' and the
poles' branches and boxes in the other. The prior is written beside the map
(prior.npz) and the map's `prior` section points at it
(wukong_mission.prior.load_prior); the errors put in go into the truth only. The drone
is not told them.
"""

import argparse
import json
import math
import os
import sys
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import raycast  # noqa: E402
import trees  # noqa: E402

RES = 0.5                   # m, as the open lidar's tiles are rasterised (PR 6)
PAD = 6.0                   # m round everything in the scene
# Where the grid's lines fall, past whole metres. A lidar tile's grid lies anywhere
# relative to a house; the scenes' edges lie on round numbers, and on a grid line an
# edge's cell holds the roof or not by a rounding error (knowledge episode 2026-12-06,
# "a prior pulled towards the end seen").
PHASE = (0.17, 0.29)        # m (north, east)
FILE = 'prior.npz'
CAR = (4.7, 1.9, 1.6)       # m: length, width, height of a parked car (errors: parked)


def _in_polygon(n: np.ndarray, e: np.ndarray, poly: Sequence[Sequence[float]]) -> np.ndarray:
    inside = np.zeros(n.shape, dtype=bool)
    k = len(poly)
    for i in range(k):
        (n1, e1), (n2, e2) = poly[i], poly[(i + 1) % k]
        crosses = (e1 > e) != (e2 > e)
        with np.errstate(divide='ignore', invalid='ignore'):
            at = n1 + (e - e1) * (n2 - n1) / (e2 - e1)
        inside ^= crosses & (n < at)
    return inside


def footprints(truth: dict) -> Dict[str, List[Sequence[Sequence[float]]]]:
    """Return each building's and block's footprint corners (north, east), by name."""
    out: Dict[str, list] = {}
    for b in truth.get('buildings', []):
        for f in b.get('footprints', []):
            block = f.get('block') or b['name']
            out.setdefault(b['name'], []).append(f['corners'])
            if block != b['name']:
                out.setdefault(block, []).append(f['corners'])
    if 'house' in truth and 'footprint_with_overhang' in truth['house']:      # M2 scenes
        out.setdefault('house', []).append(truth['house']['footprint_with_overhang'])
    return out


def _extent(truth: dict, envelopes) -> Tuple[float, float, float, float]:
    pts = [(0.0, 0.0)]
    for polys in footprints(truth).values():
        for poly in polys:
            pts += [tuple(p) for p in poly]
    for n, e, r, _ in envelopes:
        pts += [(n - r, e - r), (n + r, e + r)]
    a = np.array(pts) - np.array(PHASE)
    lo = np.floor((a.min(0) - PAD) / RES) * RES + np.array(PHASE)
    hi = np.ceil((a.max(0) + PAD) / RES) * RES + np.array(PHASE)
    return float(lo[0]), float(hi[0]), float(lo[1]), float(hi[1])


def surface_heights(tris: np.ndarray, origin: Tuple[float, float], shape: Tuple[int, int],
                    res: float = RES, sub: int = 5) -> np.ndarray:
    """
    Return the highest surface over each cell, seen straight down; nan if none.

    Sampled sub x sub times in each cell, the highest kept: as a lidar's surface keeps
    the highest return in a cell, so that a cell the roof only partly covers is roof
    (wukong_mission.prior.place bins what the drone measures the same way). tris are
    ENU (x east, y north), as raycast.load_triangles gives them.
    """
    rows, cols = shape
    fine = res / sub
    top = np.full((rows * sub, cols * sub), -np.inf)
    cn = origin[0] + (np.arange(rows * sub) + 0.5) * fine
    ce = origin[1] + (np.arange(cols * sub) + 0.5) * fine
    for t in tris:
        e, n, z = t[:, 0], t[:, 1], t[:, 2]
        det = (n[1] - n[2]) * (e[0] - e[2]) + (e[2] - e[1]) * (n[0] - n[2])
        if abs(det) < 1e-9:
            continue                    # a wall, seen edge on from above
        i0 = max(0, int(np.floor((n.min() - origin[0]) / fine - 0.5)))
        i1 = min(rows * sub - 1, int(np.ceil((n.max() - origin[0]) / fine - 0.5)))
        j0 = max(0, int(np.floor((e.min() - origin[1]) / fine - 0.5)))
        j1 = min(cols * sub - 1, int(np.ceil((e.max() - origin[1]) / fine - 0.5)))
        if i0 > i1 or j0 > j1:
            continue
        gn, ge = np.meshgrid(cn[i0:i1 + 1], ce[j0:j1 + 1], indexing='ij')
        a = ((n[1] - n[2]) * (ge - e[2]) + (e[2] - e[1]) * (gn - n[2])) / det
        b = ((n[2] - n[0]) * (ge - e[2]) + (e[0] - e[2]) * (gn - n[2])) / det
        c = 1.0 - a - b
        hit = (a >= -1e-9) & (b >= -1e-9) & (c >= -1e-9)
        if not hit.any():
            continue
        h = np.where(hit, a * z[0] + b * z[1] + c * z[2], -np.inf)
        part = top[i0:i1 + 1, j0:j1 + 1]
        np.maximum(part, h, out=part)
    top = top.reshape(rows, sub, cols, sub).max(axis=(1, 3))
    top[top < 0.05] = -np.inf
    return np.where(np.isfinite(top), top, np.nan)


def _narrower(h: np.ndarray, by: float) -> np.ndarray:
    """Return h with every cell within by metres of its edge left out."""
    k = int(round(by / RES))
    keep = np.isfinite(h)
    out = keep.copy()
    rows, cols = h.shape
    for di in range(-k, k + 1):
        for dj in range(-k, k + 1):
            if di * di + dj * dj > k * k:
                continue
            shifted = np.zeros_like(keep)
            shifted[max(0, di):rows + min(0, di), max(0, dj):cols + min(0, dj)] = \
                keep[max(0, -di):rows + min(0, -di), max(0, -dj):cols + min(0, -dj)]
            out &= shifted
    return np.where(out, h, np.nan)


def make(world_sdf: str, truth: dict, errors: Optional[dict] = None
         ) -> Tuple[Tuple[float, float], float, np.ndarray, np.ndarray]:
    """Return the prior's (origin, res, buildings, other) for a scene, errors put in."""
    errors = errors or {}
    missing = set(errors.get('missing', []))
    known = footprints(truth)
    names = {o['name'] for o in truth.get('obstacles', [])}
    unknown = missing - set(known) - names
    if unknown:
        raise ValueError(f'prior: nothing called {sorted(unknown)} in the scene '
                         f'(have {sorted(set(known) | names)})')
    obstacles = [o for o in truth.get('obstacles', []) if o['name'] not in missing]
    envelopes = [trees.envelope(o) for o in truth.get('obstacles', [])]
    n0, n1, e0, e1 = _extent(truth, envelopes)
    shape = (int(round((n1 - n0) / RES)), int(round((e1 - e0) / RES)))
    built = surface_heights(raycast.load_triangles(world_sdf, skip_debris=True), (n0, e0), shape)
    cn, ce = np.meshgrid(n0 + (np.arange(shape[0]) + 0.5) * RES,
                         e0 + (np.arange(shape[1]) + 0.5) * RES, indexing='ij')
    # Built since: its cells go, but not where another footprint stands (an overhang
    # of the block it joins).
    gone = np.zeros(shape, dtype=bool)
    for name in missing & set(known):
        for poly in known[name]:
            gone |= _in_polygon(cn, ce, poly)
    for name, polys in known.items():
        if name in missing or any(m.startswith(name + '/') for m in missing) or any(
                name.startswith(m + '/') for m in missing):
            continue
        for poly in polys:
            gone &= ~_in_polygon(cn, ce, poly)
    built[gone] = np.nan
    grown = float(errors.get('trees_grown', 0.0))
    other = np.full(shape, np.nan)
    for o in obstacles:
        # Its branches seen from above, as for the buildings: a spruce comes out a cone,
        # not the upright cylinder round it (trees.envelope) that the scoring keeps clear
        # of. Grown since: the prior shows it that much lower, and a quarter of it
        # narrower.
        dsm = surface_heights(raycast.box_triangles(raycast.boxes_from(o['boxes'])),
                              (n0, e0), shape)
        if grown > 0:
            dsm = _narrower(dsm - grown, grown / 4)
        other = np.fmax(other, np.where(dsm >= 0.05, dsm, np.nan))
    for n, e, heading in errors.get('parked', []):
        # Its roof seen from above, in the other layer, as the lidar's unclassified
        # returns put a car. 从上方看到的车顶，和激光雷达的未分类点一样放在其他层。
        h = math.radians(float(heading))
        along = (cn - n) * math.cos(h) + (ce - e) * math.sin(h)
        across = -(cn - n) * math.sin(h) + (ce - e) * math.cos(h)
        car = (np.abs(along) <= CAR[0] / 2) & (np.abs(across) <= CAR[1] / 2)
        other = np.where(car, np.fmax(other, CAR[2]), other)
    dn, de = (float(v) for v in errors.get('offset', (0.0, 0.0)))
    return (round(n0 + dn, 3), round(e0 + de, 3)), RES, built, other


def save(path: str, origin: Sequence[float], res: float, built: np.ndarray,
         other: np.ndarray) -> None:
    """Write the height grids as wukong_mission.prior.load_prior reads them (no ROS here)."""
    np.savez_compressed(path, origin=np.asarray(origin, dtype=float), res=float(res),
                        buildings=built.astype(np.float32), other=other.astype(np.float32))


def write(out_dir: str, world_sdf: str, truth: dict, rough: dict, errors: dict) -> None:
    """Write prior.npz beside the map, and the map's `prior` section; the errors to the truth."""
    errors = dict(errors or {})
    spec = {'source': f'scene {truth.get("name", "")}, generated (sim/prior.py)',
            'date': str(errors.get('date', '2023-05-20')),
            'position_error': float(errors.get('position_error', 2.5))}
    if errors.get('heights', True):
        origin, res, built, other = make(world_sdf, truth, errors)
        save(os.path.join(out_dir, FILE), origin, res, built, other)
        spec = {'heights': FILE, **spec}
    elif os.path.exists(os.path.join(out_dir, FILE)):
        os.remove(os.path.join(out_dir, FILE))
    if 'snow' in errors:
        spec['weather'] = {'date': str(errors.get('weather_date', '2026-12-06')),
                           'snow': bool(errors['snow'])}
    rough['prior'] = spec
    truth['prior'] = errors


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('scene', help='a generated scene directory (sim/generated/NAME)')
    ap.add_argument('--offset', default='0,0', help='north,east in metres')
    ap.add_argument('--grown', type=float, default=0.0, help='metres the trees grew since')
    ap.add_argument('--missing', default='', help='comma-separated names left out')
    ap.add_argument('--out', help='output .npz (default: print a summary only)')
    args = ap.parse_args(argv)
    name = os.path.basename(os.path.normpath(args.scene))
    truth = json.load(open(os.path.join(args.scene, 'truth.json'), encoding='utf-8'))
    errors = {'offset': [float(v) for v in args.offset.split(',')], 'trees_grown': args.grown,
              'missing': [m for m in args.missing.split(',') if m]}
    origin, res, built, other = make(os.path.join(args.scene, f'wukong_{name}.sdf'), truth, errors)
    print(f'{name}: {built.shape[0]} x {built.shape[1]} cells of {res} m from {origin}; '
          f'buildings {np.isfinite(built).sum() * res * res:.0f} m^2 up to '
          f'{np.nanmax(built):.1f} m, '
          f'the rest {np.isfinite(other).sum() * res * res:.0f} m^2')
    if args.out:
        save(args.out, origin, res, built, other)
    return 0


if __name__ == '__main__':
    sys.exit(main())

#!/usr/bin/env python3
# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
Check a scene modelled after a real site against the site's prior, its lidar from above.

    python3 sim/scene_check.py sim/generated/NAME             # the prior beside its map
    python3 sim/scene_check.py sim/generated/NAME --prior DIR/prior.npz

A scene drawn by hand from a site's lidar can put a wall or a crown where the lidar sees
nothing: in flight the drone meets something the site does not have, and what it does
about it (a bare crown's margin, a way refused) is not what it would do there. In the
owner's scene (2026-12-10) a neighbour's back, drawn as one box, stood 2 to 3 m past the
lidar's building points at both its back corners, and a back-yard crown 3.5 m nearer the
house than any of it: at the house's back corner, ways were refused and a flight held
till it landed where it was. Both were found only after flights failed there.

The scene is seen from above as sim/prior.py sees it, and the prior placed where its
buildings agree best with the scene's, within the prior's position error. Then each
building block and tree of the scene is measured by how much of it lies more than REACH
from anything the lidar sees standing: over PAST_AREA, it is not the site's, and the
check fails. The lidar's building points stop short of a roof's very edge, so a roof
drawn to its edge stands past them by half a metre, and its corners by more: a few
cells, under PAST_AREA. So do trees grown since the lidar was flown. In the owner's
scene the neighbour's back had 7.2 m^2 more than a metre past, the crown 4.8 m^2, the
pavilion, drawn 0.5 to 0.75 m too large each way, 3.2 m^2; no block or tree drawn to
the lidar had more than 1.2 m^2.
Then what the lidar sees standing that no part of the scene comes near (a fence, a shed
not drawn) is listed, nearest the target first, for the modeller to judge: cars and
bushes need not be drawn.
"""

import argparse
from dataclasses import dataclass
import json
import math
import os
import sys
from typing import List, Optional, Sequence, Tuple

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import numpy as np  # noqa: E402
import prior as scene_prior  # noqa: E402
import raycast  # noqa: E402
import yaml  # noqa: E402

Object = Tuple[str, str, np.ndarray]     # name, kind, its cells

STANDING = 1.0      # m: something stands in a cell of the lidar this high or higher
REACH = 1.0         # m from anything the lidar sees standing
PAST_AREA = 2.0     # m^2 of an object further than REACH: more is not the site's
MISSING_AREA = 1.0  # m^2: what the lidar sees that no part of the scene comes near, listed


@dataclass
class Reach:
    """How far one of the scene's objects reaches past what the lidar sees."""

    name: str
    kind: str               # 'building', or the tree's kind
    area: float             # m^2 seen from above
    beyond: float           # m^2 of it further than REACH from anything the lidar sees
    past: float             # m: its furthest part from anything the lidar sees
    outside: bool = False   # beyond the prior's edge: not measured

    @property
    def site_s(self) -> bool:
        """Whether it stands where the site has something (or was not measured)."""
        return self.outside or self.beyond <= PAST_AREA


@dataclass
class Missing:
    """Something the lidar sees standing that no part of the scene comes near."""

    layer: str              # 'building' or 'other'
    area: float             # m^2
    height: float           # m, its highest cell
    north: float            # its middle, in the scene's frame
    east: float
    nearest: str            # the scene's object nearest it
    distance: float         # m to that object
    from_target: float      # m to the building inspected


def _dilate(mask: np.ndarray, cells: int) -> np.ndarray:
    """Return mask grown by cells each way (a square of them)."""
    out = mask.copy()
    rows, cols = mask.shape
    for dr in range(-cells, cells + 1):
        for dc in range(-cells, cells + 1):
            src = mask[max(0, -dr):rows - max(0, dr), max(0, -dc):cols - max(0, dc)]
            out[max(0, dr):rows - max(0, -dr), max(0, dc):cols - max(0, -dc)] |= src
    return out


def _blobs(mask: np.ndarray) -> List[np.ndarray]:
    """Return the cells of each 8-connected piece of mask, as (row, col) arrays."""
    seen = np.zeros(mask.shape, dtype=bool)
    out = []
    for start in zip(*np.nonzero(mask)):
        if seen[start]:
            continue
        seen[start] = True
        stack, cells = [start], []
        while stack:
            r, c = stack.pop()
            cells.append((r, c))
            for dr in (-1, 0, 1):
                for dc in (-1, 0, 1):
                    q = (r + dr, c + dc)
                    if (0 <= q[0] < mask.shape[0] and 0 <= q[1] < mask.shape[1]
                            and mask[q] and not seen[q]):
                        seen[q] = True
                        stack.append(q)
        out.append(np.array(cells))
    return out


def _distances(cells: np.ndarray, near: np.ndarray, res: float) -> np.ndarray:
    """Return each of cells' distance to the nearest of near (both (row, col)), in metres."""
    if not len(near):
        return np.full(len(cells), np.inf)
    best = np.full(len(cells), np.inf)
    for k in range(0, len(near), 4096):
        d = np.hypot(*(cells[:, None, :] - near[None, k:k + 4096, :]).transpose(2, 0, 1))
        best = np.minimum(best, d.min(axis=1))
    return best * res


def scene_objects(scene_dir: str
                  ) -> Tuple[Tuple[float, float], float, List[Object], np.ndarray]:
    """
    Return the scene seen from above: (origin, res, objects, heights).

    objects are (name, kind, cells): each building block's roof (its footprint grown by
    its overhang) and each tree's crown, on the grid of sim/prior.py; heights the
    highest surface over each cell. The M2 scenes keep their one house apart from the
    buildings, as 'house' with its overhang drawn in (as sim/prior.py reads them).
    """
    name = os.path.basename(os.path.normpath(scene_dir))
    with open(os.path.join(scene_dir, 'truth.json'), encoding='utf-8') as f:
        truth = json.load(f)
    origin, res, built, other = scene_prior.make(
        os.path.join(scene_dir, f'wukong_{name}.sdf'), truth, {})
    rows, cols = built.shape
    cn, ce = np.meshgrid(origin[0] + (np.arange(rows) + 0.5) * res,
                         origin[1] + (np.arange(cols) + 0.5) * res, indexing='ij')
    roofs = np.isfinite(built) & (built >= STANDING)
    blocks = [(fp.get('block') or b['name'], fp['corners'])
              for b in truth.get('buildings', []) for fp in b.get('footprints', [])]
    if 'footprint_with_overhang' in truth.get('house', {}):
        blocks.append(('house', truth['house']['footprint_with_overhang']))
    objects = []
    for block, corners in blocks:
        inside = scene_prior._in_polygon(cn, ce, corners)
        # A roof stands past its walls by its overhang: a metre covers every scene's.
        objects.append((block, 'building', _dilate(inside, 2) & roofs))
    for o in truth.get('obstacles', []):
        dsm = scene_prior.surface_heights(raycast.box_triangles(raycast.boxes_from(o['boxes'])),
                                          origin, built.shape)
        objects.append((o['name'], o.get('kind', 'tree'), np.isfinite(dsm) & (dsm >= STANDING)))
    heights = np.fmax(np.nan_to_num(built, nan=0.0), np.nan_to_num(other, nan=0.0))
    return origin, res, objects, heights


def _sample(grid: np.ndarray, g_origin: Sequence[float], res: float,
            origin: Sequence[float], shape: Tuple[int, int], dn: float, de: float
            ) -> np.ndarray:
    """Return grid's cells at a grid of shape from origin, moved (dn, de); nan outside it."""
    n = origin[0] + (np.arange(shape[0]) + 0.5) * res + dn
    e = origin[1] + (np.arange(shape[1]) + 0.5) * res + de
    r = np.floor((n - g_origin[0]) / res).astype(int)
    c = np.floor((e - g_origin[1]) / res).astype(int)
    out = np.full(shape, np.nan)
    rok, cok = (r >= 0) & (r < grid.shape[0]), (c >= 0) & (c < grid.shape[1])
    out[np.ix_(rok, cok)] = grid[np.ix_(r[rok], c[cok])]
    return out


def place(built_scene: np.ndarray, prior_built: np.ndarray, p_origin: Sequence[float],
          res: float, origin: Sequence[float], error: float) -> Tuple[float, float, float]:
    """
    Return (dn, de, agreement): where the prior's buildings agree best with the scene's.

    Only shifts within error of where the prior was given are tried, as in flight
    (wukong_mission/prior.py): no further each way, nor diagonally.
    """
    best = (0.0, 0.0, -1.0)
    steps = int(math.floor(error / res))
    for i in range(-steps, steps + 1):
        for j in range(-steps, steps + 1):
            dn, de = i * res, j * res
            if math.hypot(dn, de) > error + 1e-9:
                continue
            p = _sample(prior_built, p_origin, res, origin, built_scene.shape, dn, de)
            lidar = np.nan_to_num(p, nan=0.0) >= STANDING
            union = (lidar | built_scene).sum()
            agree = float((lidar & built_scene).sum() / union) if union else 0.0
            if agree > best[2] + 1e-9 or (abs(agree - best[2]) < 1e-9
                                          and math.hypot(dn, de) < math.hypot(*best[:2])):
                best = (dn, de, agree)
    return best


def _target(truth: dict) -> str:
    """
    Return the name of the building inspected, as the scene's objects are named.

    A townhouse unit ('row:3') is in its row's footprint; the M2 scenes name no target,
    their one house being it.
    """
    target = truth.get('target') or ('house' if 'house' in truth else '')
    return target.split(':')[0]


def check(scene_dir: str, prior_path: Optional[str] = None, error: Optional[float] = None
          ) -> Tuple[Tuple[float, float, float], List[Reach], List[Missing]]:
    """Return where the prior was placed (dn, de, agreement), each object's reach, the missing."""
    origin, res, objects, _ = scene_objects(scene_dir)
    with open(os.path.join(scene_dir, 'truth.json'), encoding='utf-8') as f:
        target = _target(json.load(f))
    with open(os.path.join(scene_dir, 'map.yaml'), encoding='utf-8') as f:
        spec = (yaml.safe_load(f) or {}).get('prior') or {}
    prior_path = prior_path or os.path.join(scene_dir, spec.get('heights', scene_prior.FILE))
    error = float(spec.get('position_error', 2.5)) if error is None else error
    z = np.load(prior_path)
    if abs(float(z['res']) - res) > 1e-6:
        raise ValueError(f'the prior\'s cells are {float(z["res"])} m, the check\'s {res} m')
    p_origin = (float(z['origin'][0]), float(z['origin'][1]))
    built = [c for _, k, c in objects if k == 'building' and c.any()]
    if not built:
        raise ValueError(f'{scene_dir} has no building to place the prior by: nothing checked')
    shape = built[0].shape
    buildings_scene = np.any(built, axis=0)
    dn, de, agree = place(buildings_scene, z['buildings'], p_origin, res, origin, error)
    lb = _sample(z['buildings'], p_origin, res, origin, shape, dn, de)
    lo = _sample(z['other'], p_origin, res, origin, shape, dn, de)
    covered = np.isfinite(_sample(np.zeros(z['buildings'].shape), p_origin, res, origin, shape,
                                  dn, de))
    standing = (np.nan_to_num(lb, nan=0.0) >= STANDING) | (np.nan_to_num(lo, nan=0.0) >= STANDING)
    near = np.argwhere(standing)
    reaches = []
    for name, kind, cells in objects:
        idx = np.argwhere(cells)
        area = len(idx) * res * res
        if not len(idx):
            continue
        if not covered[cells].all():
            reaches.append(Reach(name, kind, area, 0.0, 0.0, outside=True))
            continue
        d = _distances(idx, near, res)
        reaches.append(Reach(name, kind, area, float((d > REACH).sum() * res * res),
                             float(d.max())))
    reaches.sort(key=lambda r: (r.outside, -r.beyond, -r.past))
    any_scene = np.any([c for _, _, c in objects], axis=0)
    reach_cells = int(math.ceil(REACH / res))
    missing = []
    for layer, grid in (('building', lb), ('other', lo)):
        mine = any_scene if layer == 'other' else buildings_scene
        lone = (np.nan_to_num(grid, nan=0.0) >= 2.0) & ~_dilate(mine, reach_cells) & covered
        for blob in _blobs(lone):
            area = len(blob) * res * res
            if area < MISSING_AREA:
                continue
            mid = blob.mean(axis=0)
            dist, nearest, to_target = math.inf, '', math.inf
            for name, _, cells in objects:
                idx = np.argwhere(cells)
                if len(idx):
                    d = float(_distances(blob, idx, res).min())
                    if d < dist:
                        dist, nearest = d, name
                    if name == target or name.startswith(target + '/'):
                        to_target = min(to_target, d)
            missing.append(Missing(layer, area, float(grid[tuple(blob.T)].max()),
                                   round(origin[0] + (mid[0] + 0.5) * res, 1),
                                   round(origin[1] + (mid[1] + 0.5) * res, 1), nearest,
                                   round(dist, 1), round(to_target, 1)))
    missing.sort(key=lambda m: (m.from_target, -m.area))
    return (dn, de, agree), reaches, missing


def report(name: str, placed: Tuple[float, float, float], reaches: Sequence[Reach],
           missing: Sequence[Missing], limit: int = 12) -> List[str]:
    """Return the check's lines, the verdict last."""
    dn, de, agree = placed
    lines = [f'{name}: the prior placed {dn:+.1f} m north, {de:+.1f} m east of the scene '
             f'(buildings agree {agree:.0%} of their union)',
             f"The scene's objects, by how much of them lies more than {REACH:g} m from "
             f"anything the lidar sees standing (over {PAST_AREA:g} m^2 is not the site's):"]
    for r in reaches:
        if r.outside:
            lines.append(f"  {r.name:<22} {r.kind:<9} past the prior's edge: not measured")
        else:
            flag = '' if r.site_s else "   NOT THE SITE'S"
            lines.append(f'  {r.name:<22} {r.kind:<9} {r.beyond:5.1f} of {r.area:5.1f} m^2, '
                         f'{r.past:3.1f} m past at most{flag}')
    if missing:
        # With no target in the scene, the list is sorted by area alone.
        aimed = math.isfinite(missing[0].from_target)
        lines.append(f'In the lidar, standing 2 m or more, and no part of the scene within '
                     f'{REACH:g} m ({len(missing)}; the {min(limit, len(missing))} '
                     f'{"nearest the target" if aimed else "largest: no target in the scene"}):')
        for m in list(missing)[:limit]:
            to_target = f'{m.from_target:.1f} m from the target, ' if aimed else ''
            lines.append(f'  {m.layer:<9} {m.area:5.1f} m^2, {m.height:4.1f} m high, at N '
                         f'{m.north:+.1f} E {m.east:+.1f}: {to_target}'
                         f'{m.distance:.1f} m from {m.nearest}')
    bad = [r.name for r in reaches if not r.site_s]
    lines.append(f'FAIL: not the site\'s: {", ".join(bad)}' if bad else
                 'PASS: every object of the scene stands where the lidar sees something')
    return lines


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('scene', help='a generated scene directory (sim/generated/NAME)')
    ap.add_argument('--prior', default=None, help="the site's prior.npz (default: the map's)")
    ap.add_argument('--error', type=float, default=None,
                    help="metres to search for the prior's place (default: its position error)")
    a = ap.parse_args(argv)
    try:
        placed, reaches, missing = check(a.scene, a.prior, a.error)
    except ValueError as e:
        print(f'ERROR: {e}')
        return 2
    lines = report(os.path.basename(os.path.normpath(a.scene)), placed, reaches, missing)
    print('\n'.join(lines))
    return 0 if lines[-1].startswith('PASS') else 1


if __name__ == '__main__':
    sys.exit(main())

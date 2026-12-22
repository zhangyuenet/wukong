# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
Sim only: the outline a faultless model would mark on a photo from above, from the truth.

What stands in for the model's answer to outline.ask where no model is asked: in an
offline flight (classify.TruthClassifier), in the all-offline check
(sim/mission_check.py), and as the measure a model's answer is scored against
(sim/outline_check.py). Each roof of the scene's truth at the height of its eave,
drawn into the picture by the photo's pose and traced.
"""

from dataclasses import dataclass
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np

from .outline import PIC_H, PIC_W

Point = Tuple[float, float]        # (north, east)
Roof = Tuple[List[Point], float]   # a roof's outline and the height of its eave

WHOLE = 0.99                       # the share of the target in a picture that shows it whole
PAD = 1500                         # px drawn round the picture, to measure what it cuts off


@dataclass
class Truth:
    """What a scene's truth says about its buildings and trees."""

    target: List[Roof]
    others: List[Roof]
    top: float                     # the target's highest point (m)
    trees: List[Point]
    whole: Optional[List[Roof]] = None   # the row the target is one home of


def _unit_roof(building: dict) -> Tuple[Roof, List[Roof]]:
    """Return the target unit's part of a row's roof, and the other units' parts."""
    corners = np.array(building['footprints'][0]['corners'], float)
    eave = float(building['footprints'][0]['eave_height'])
    units = building['units']
    origin = np.array(units[0]['from'], float)
    ends = np.array([u[k] for u in units for k in ('from', 'to')], float)
    axis = ends[-1] - origin
    axis /= np.linalg.norm(axis)
    perp = np.array([-axis[1], axis[0]])
    along, across = (corners - origin) @ axis, (corners - origin) @ perp
    cuts = (ends - origin) @ axis

    def part(unit: dict) -> Roof:
        a = sorted(float((np.array(unit[k], float) - origin) @ axis) for k in ('from', 'to'))
        lo = along.min() if a[0] <= cuts.min() + 1e-6 else a[0]
        hi = along.max() if a[1] >= cuts.max() - 1e-6 else a[1]
        rect = [(lo, across.min()), (hi, across.min()), (hi, across.max()), (lo, across.max())]
        return [tuple(origin + axis * p + perp * q) for p, q in rect], eave

    mine = [part(u) for u in units if u.get('target')]
    return mine[0], [part(u) for u in units if not u.get('target')]


def read_truth(truth: dict) -> Truth:
    """Read a scene's truth (truth.json): the target's roofs, the others', the trees."""
    if 'buildings' not in truth:           # a scene of one plain house
        house = truth['house']
        roof = ([tuple(c) for c in house['footprint_with_overhang']],
                float(house['eave_height']))
        return Truth([roof], [], float(house['ridge_height']), [])
    target: List[Roof] = []
    others: List[Roof] = []
    whole = None
    top = 0.0
    for b in truth['buildings']:
        roofs = [([tuple(c) for c in f['corners']], float(f['eave_height']))
                 for f in b['footprints']]
        if not b.get('target'):
            others += roofs
        elif b.get('kind') == 'row':
            mine, rest = _unit_roof(b)
            target.append(mine)
            others += rest
            whole = roofs
            top = float(b['height'])
        else:
            target += roofs
            top = float(b['height'])
    trees = [tuple(o['at']) for o in truth.get('obstacles', []) if 'at' in o]
    return Truth(target, others, top, trees, whole)


def raster(polygons: Sequence[np.ndarray], values: Optional[Sequence[float]] = None,
           base: Optional[np.ndarray] = None) -> np.ndarray:
    """Return the padded picture with each polygon filled with its value (1 if none given)."""
    from PIL import Image, ImageDraw
    img = (Image.new('F', (PIC_W + 2 * PAD, PIC_H + 2 * PAD), 0.0) if base is None
           else Image.fromarray(base.astype(np.float32), 'F'))
    draw = ImageDraw.Draw(img)
    for k, poly in enumerate(polygons):
        if len(poly) >= 3:
            draw.polygon([(float(x) + PAD, float(y) + PAD) for x, y in poly],
                         fill=1.0 if values is None else float(values[k]))
    return np.asarray(img)


def crop(padded: np.ndarray) -> np.ndarray:
    """Return the picture out of a padded one."""
    return padded[PAD:PAD + PIC_H, PAD:PAD + PIC_W]


def trace(mask: np.ndarray, tol: float = 2.0) -> List[Point]:
    """
    Return the outline of a mask's largest piece, as the picture's (x, y), without a close.

    Along the pixels' edges, then with the corners left out that lie within tol pixels of
    the line between those kept (Douglas and Peucker). Empty for an empty mask.
    """
    m = np.pad(np.asarray(mask, bool), 1)
    step = {}
    for (dy, dx), (a, b) in {(-1, 0): ((0, 0), (1, 0)), (0, 1): ((1, 0), (1, 1)),
                             (1, 0): ((1, 1), (0, 1)), (0, -1): ((0, 1), (0, 0))}.items():
        for y, x in np.argwhere(m & ~np.roll(m, (-dy, -dx), axis=(0, 1))).tolist():
            step.setdefault((x + a[0], y + a[1]), []).append((x + b[0], y + b[1]))
    best: List[Point] = []
    while step:
        at = first = next(iter(step))
        loop = [at]
        while at in step:
            nexts = step[at]
            at = nexts.pop()
            if not nexts:
                del step[loop[-1]]
            if at == first:
                break
            loop.append(at)
        best = max(best, loop, key=len)
    if not best:
        return []

    def kept(p: np.ndarray) -> List[np.ndarray]:
        if len(p) < 3:
            return [p[0]]
        along = (p[-1] - p[0]) / max(float(np.linalg.norm(p[-1] - p[0])), 1e-9)
        off = np.abs((p - p[0]) @ np.array([-along[1], along[0]]))
        k = int(off.argmax())
        return [p[0]] if off[k] <= tol else kept(p[:k + 1]) + kept(p[k:])
    loop = np.array(best, float) - 1.0             # the padding
    far = int(np.hypot(*(loop - loop[0]).T).argmax())
    closed = np.vstack([loop, loop[:1]])
    return [(float(x), float(y)) for x, y in kept(closed[:far + 1]) + kept(closed[far:])]


def perfect_answer(truth: Truth, pose: Sequence[float]) -> Dict[str, Any]:
    """
    Return what a faultless model would answer (outline.Overview) about a photo at pose.

    pose: where the photo was really taken, as a gimbal photo's. Each roof at the height
    of its eave; the crowns are left out (the truth has the trees' places, not their
    outlines as seen).
    """
    from wukong_perception.geometry import photo_project, RGB_GIMBAL
    scale = PIC_W / (2 * RGB_GIMBAL.cx)

    def pixels(roof: Roof) -> np.ndarray:
        pts = np.array([(n, e, roof[1]) for n, e in roof[0]], float)
        return photo_project(pts, pose)[:, :2] * scale

    def shape(poly: np.ndarray) -> List[Dict[str, float]]:
        return [{'x': x, 'y': y} for x, y in trace(crop(raster([poly])) > 0)]
    mine = [pixels(r) for r in truth.target]
    whole = raster(mine) > 0
    inside = crop(whole)
    return {'target': [{'x': x, 'y': y} for x, y in trace(inside)],
            'cut_by_picture': bool(inside.sum() < WHOLE * whole.sum()), 'hidden': [],
            'others': [s for s in (shape(pixels(r)) for r in truth.others) if s], 'trees': [],
            'top_height_m': truth.top, 'kind': 'row' if truth.whole else 'detached',
            'note': 'from the truth', 'seconds': 0.0}

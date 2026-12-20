# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
Trees and poles for the simulation scenarios (M4): things to see, keep clear of and look past.

A tree is a trunk and a crown of many branches with gaps between them, not a
solid cone: the depth camera sees sparse points, rays pass through the gaps
(where "fly only through space seen free" could be fooled), and a photo can see
part of a gutter through it (docs/OBSTACLE_AVOIDANCE.md, section 5). Kinds:

  spruce      a tall conifer: whorls of drooping branches, wide at the bottom,
              often down to the ground
  columnar    a narrow conifer (arborvitae, cedar): dense, close to a wall
  deciduous   bare branches, forking down to twigs a few centimetres thick
  pole        a street light: a thin post with an arm

Every part is a box, which Gazebo and sim/raycast.py both draw; a tree is a
model of its own named raycast.TREE_PREFIX..., with its boxes in world
coordinates. Branches can be trimmed where they would enter a building (its
outline with the overhang), as a pruned tree's are. The truth keeps every box
(truth.json "obstacles"), to measure how near the drone really came.
树由树干和许多带空隙的枝条组成，不是实心锥体：深度相机看到稀疏的点，射线从空隙中穿过
（"只飞已确认为空的空间"可能被骗过），照片也能透过空隙看到部分水槽。所有部件都是方块；
枝条可按建筑外轮廓（含屋檐挑出）修剪。真值保存每个方块，用来计算无人机实际离它多近。

Scenario YAML (a list under trees:; north, east as everywhere):

    trees:
      - kind: spruce
        at: [10.0, -7.75]         # the trunk
        height: 16.0
        crown_base: 0.4           # m above the ground where the branches start
        crown_radius: 3.5         # at the crown base
        trimmed_by: [house, neighbour]   # buildings whose outline cuts its branches
      - kind: pole
        at: [0.5, -6.5]
        height: 8.5
        arm_bearing: 180          # the lamp arm points this way
"""

import math
import random
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
import raycast

Point = Tuple[float, float]
Row = List[float]          # x, y, z, roll, pitch, yaw, size x, y, z (SDF, ENU)

# Margins of docs/OBSTACLE_AVOIDANCE.md, decision 2 (provisional).
# 设计文档第 7 节第 2 条的余量（暂定）。
TREE_MARGIN = 3.0
HOUSE_MARGIN = 2.0

KINDS = ('spruce', 'columnar', 'deciduous', 'pole')
COLORS = {'spruce': (0.22, 0.36, 0.33), 'columnar': (0.27, 0.42, 0.18),
          'deciduous': (0.36, 0.31, 0.26), 'pole': (0.62, 0.62, 0.58)}
TRUNK = (0.33, 0.25, 0.18)


def _inside(p: Point, poly: Sequence[Point]) -> bool:
    """Whether p (north, east) lies inside the polygon (even-odd rule)."""
    n, e = p
    inside = False
    for (n0, e0), (n1, e1) in zip(poly, list(poly[1:]) + [poly[0]]):
        if (e0 > e) != (e1 > e) and n < n0 + (n1 - n0) * (e - e0) / (e1 - e0):
            inside = not inside
    return inside


def _reach(start: Tuple[float, float, float], az: float, down: float, length: float,
           keep_out: Sequence[Sequence[Point]], step: float = 0.05) -> float:
    """How far a branch from start, at bearing az, can go before it enters a building."""
    k = math.cos(down)
    s = 0.0
    while s + step <= length:
        p = (start[0] + (s + step) * k * math.cos(az), start[1] + (s + step) * k * math.sin(az))
        if any(_inside(p, poly) for poly in keep_out):
            return s
        s += step
    return length


def _limb(rows: List[Row], start: Tuple[float, float, float], az: float, down: float,
          length: float, width: float, thick: float) -> Tuple[float, float, float]:
    """Add a box from start along bearing az, down radians below level; return its end."""
    k = math.cos(down)
    end = (start[0] + length * k * math.cos(az), start[1] + length * k * math.sin(az),
           start[2] - length * math.sin(down))
    mid = [(a + b) / 2 for a, b in zip(start, end)]
    yaw = math.pi / 2 - az                       # ENU yaw of the box's x axis
    rows.append([mid[1], mid[0], mid[2], 0.0, down, yaw, length, width, thick])
    return end


def _trunk(rows: List[Row], at: Point, height: float, width: float) -> None:
    rows.append([at[1], at[0], height / 2, 0.0, 0.0, 0.0, width, width, height])


def spruce(rng: random.Random, at: Point, height: float, crown_base: float,
           crown_radius: float, keep_out: Sequence[Sequence[Point]]) -> List[Row]:
    """Return a tall conifer: a whorl of drooping branches every ~0.45 m, narrowing upwards."""
    rows: List[Row] = []
    _trunk(rows, at, height, 0.35)
    z = crown_base
    while z < height - 0.6:
        r = crown_radius * (height - z) / (height - crown_base) * rng.uniform(0.85, 1.1)
        n = max(4, min(9, round(2 * math.pi * r / 1.1)))
        phase = rng.uniform(0.0, 2 * math.pi)
        for k in range(n):
            az = phase + 2 * math.pi * k / n + rng.uniform(-0.25, 0.25)
            down = math.radians(rng.uniform(8.0, 22.0))
            start = (at[0] + 0.18 * math.cos(az), at[1] + 0.18 * math.sin(az), z)
            length = _reach(start, az, down, r, keep_out)
            if length >= 0.3:
                _limb(rows, start, az, down, length, 0.45, 0.12)
        z += rng.uniform(0.4, 0.55)
    return rows


def columnar(rng: random.Random, at: Point, height: float, crown_base: float,
             crown_radius: float, keep_out: Sequence[Sequence[Point]]) -> List[Row]:
    """Return a narrow, dense conifer: short rising sprays in tight rings, almost solid."""
    rows: List[Row] = []
    _trunk(rows, at, height, 0.2)
    z = crown_base
    while z < height - 0.3:
        f = (z - crown_base) / (height - crown_base)
        r = crown_radius * (1.0 - f ** 1.6) * rng.uniform(0.9, 1.05)
        n = 7
        phase = rng.uniform(0.0, 2 * math.pi)
        for k in range(n):
            az = phase + 2 * math.pi * k / n
            down = math.radians(-35.0)                    # rising
            start = (at[0], at[1], z)
            length = _reach(start, az, down, r / math.cos(down), keep_out)
            if length >= 0.15:
                _limb(rows, start, az, down, length, 0.4, 0.3)
        z += 0.35
    return rows


def deciduous(rng: random.Random, at: Point, height: float, crown_base: float,
              crown_radius: float, keep_out: Sequence[Sequence[Point]]) -> List[Row]:
    """Return a bare tree: limbs forking five times, down to twigs about 3 cm thick."""
    rows: List[Row] = []
    _trunk(rows, at, crown_base, 0.35)
    first = (height - crown_base) / 2.6

    def grow(start, az, rise, length, thick, depth):
        down = -rise
        # Keep within the crown's radius. 不超出树冠半径。
        k = math.cos(down)
        out = math.dist((start[0] + length * k * math.cos(az),
                         start[1] + length * k * math.sin(az)), at)
        if out > crown_radius:
            length *= max(0.3, 1.0 - (out - crown_radius) / max(length, 1e-6))
        length = _reach(start, az, down, length, keep_out)
        if length < 0.2:
            return
        end = _limb(rows, start, az, down, length, thick, thick)
        if depth == 0:
            return
        for _ in range(3 if depth >= 3 and rng.random() < 0.3 else 2):
            heading = az + rng.uniform(-0.9, 0.9)        # drawn in this order
            turn = rise + rng.uniform(-0.45, 0.3)
            grow(end, heading, min(1.4, max(0.1, turn)), length * rng.uniform(0.66, 0.78),
                 thick * 0.62, depth - 1)

    phase = rng.uniform(0.0, 2 * math.pi)
    for k in range(3):
        grow((at[0], at[1], crown_base), phase + 2 * math.pi * k / 3 + rng.uniform(-0.3, 0.3),
             math.radians(rng.uniform(50.0, 65.0)), first, 0.22, 5)
    return rows


def pole(at: Point, height: float, arm_bearing: float) -> List[Row]:
    """Return a street light: a post, an arm 1.2 m long and the lamp at its end."""
    rows: List[Row] = []
    _trunk(rows, at, height, 0.18)
    az = math.radians(arm_bearing)
    end = _limb(rows, (at[0], at[1], height - 0.1), az, 0.0, 1.2, 0.1, 0.1)
    rows.append([end[1], end[0], end[2] - 0.1, 0.0, 0.0, math.pi / 2 - az, 0.5, 0.25, 0.15])
    return rows


def build(cfg: Sequence[dict], footprints: Dict[str, List[Sequence[Point]]],
          rng: random.Random) -> Tuple[str, List[dict]]:
    """
    Return (SDF models, truth) for the trees of a scenario.

    footprints: each building's block outlines (north, east, with the overhang),
    by building name, for trimming. 各建筑的外轮廓（含屋檐挑出），用于修剪枝条。
    """
    models, truth = [], []
    for i, tc in enumerate(cfg):
        kind = tc.get('kind')
        if kind not in KINDS:
            raise ValueError(f'tree {i + 1}: kind {kind!r} not one of {KINDS}')
        at = (float(tc['at'][0]), float(tc['at'][1]))
        height = float(tc['height'])
        keep_out = [poly for name in tc.get('trimmed_by', []) for poly in footprints[name]]
        if kind == 'pole':
            rows = pole(at, height, float(tc.get('arm_bearing', 0.0)))
        else:
            make = {'spruce': spruce, 'columnar': columnar, 'deciduous': deciduous}[kind]
            rows = make(rng, at, height, float(tc.get('crown_base', 0.5)),
                        float(tc['crown_radius']), keep_out)
        name = f'tree_{i + 1}_{kind}'
        models.append(_model(name, rows, COLORS[kind]))
        truth.append({'name': name, 'kind': kind, 'at': list(at), 'height': height,
                      'trimmed_by': list(tc.get('trimmed_by', [])),
                      'boxes': [[round(v, 4) for v in r] for r in rows]})
    return ''.join(models), truth


def _model(name: str, rows: Sequence[Row], rgb) -> str:
    c = ' '.join(f'{v:.3f}' for v in rgb) + ' 1'
    t = ' '.join(f'{v:.3f}' for v in TRUNK) + ' 1'
    parts = []
    for k, r in enumerate(rows):
        col = t if k == 0 else c
        pose = f'<pose>{" ".join(f"{v:.4f}" for v in r[:6])}</pose>'
        geo = f'<geometry><box><size>{r[6]:.4f} {r[7]:.4f} {r[8]:.4f}</size></box></geometry>'
        mat = f'<material><ambient>{col}</ambient><diffuse>{col}</diffuse></material>'
        parts.append(f'      <visual name="p{k}">{pose}{geo}{mat}</visual>\n'
                     f'      <collision name="p{k}_c">{pose}{geo}</collision>\n')
    return (f'  <model name="{name}">\n    <static>true</static>\n'
            f'    <link name="link">\n{"".join(parts)}    </link>\n  </model>\n')


# -- what can be photographed: the expectation each scenario states in advance -------------

# Viewpoints tried for a gutter segment: as the drone's (pathplan.ViewConfig), and
# shifted further along the eave, as a look from the side would be.
# 为一段水槽尝试的视点：与无人机的规则相同，沿屋檐再多偏移一些，相当于从侧面看。
STANDOFFS = (3.5, 4.5, 5.5, 6.5, 8.0)     # m out from the eave
ABOVES = (0.9, 1.2, 1.6, 2.0)             # m above the gutter lip
SHIFTS = (0.0, 1.0, -1.0, 2.0, -2.0, 3.0, -3.0)
MAX_DOWN_DEG = 16.0                       # below the level camera's centre
# From above with the gimbal camera (class A+D), as the drone's (pathplan.AboveConfig).
# 用云台相机从上方拍（A+D 级），与无人机的规则相同。
ABOVE_OUTS = (0.7, 1.0, 1.4, 2.0)         # m out from the gutter
ABOVE_ABOVES = (2.7, 3.2, 3.7, 4.2, 4.7)  # m above the lip
ABOVE_MIN_DOWN_DEG = 60.0
# From beside a segment too, as pathplan.beside_viewpoints: up to AboveConfig.farther's
# highest above the lip, as far along as 0.9 of the picture's half width (hfov 1.204 rad).
BESIDE_OUTS = (0.2, 0.7, 1.4)
BESIDE_ABOVES = tuple(2.7 + 0.5 * k for k in range(16))
BESIDE_IN_PICTURE = 0.9 * math.tan(1.204 / 2)
GIMBAL_UP = 0.07                          # m, the gimbal camera's lens above the vehicle
CAMERA_UP = 0.26                          # m above the vehicle's position
LIP = 0.13                                # m: the lip above the gutter's bottom
SAMPLES = 7                               # points along a segment
SEEN = 0.8                                # share of them that must be in view


def envelope(tree: dict) -> Tuple[float, float, float, float]:
    """
    Return a tree's (north, east, radius, top): the upright cylinder round its trunk.

    It holds every box corner. The space below a crown counts as crown: branches
    droop and sway, and under them the drone cannot see above it
    (docs/OBSTACLE_AVOIDANCE.md, L1). 包住所有方块角点、以树干为轴的竖直圆柱：树冠下方
    也算树冠，枝条会下垂、摆动，飞机在下面看不到上方。
    """
    c, h, r = raycast.boxes_from(tree['boxes'])
    signs = np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)])
    corners = c[:, None, :] + np.einsum('bkj,bsj->bsk', r, signs[None] * h[:, None, :])
    n, e = tree['at']
    radius = float(np.hypot(corners[..., 0] - e, corners[..., 1] - n).max())
    return n, e, radius, float(corners[..., 2].max())


# Conifers whose crowns hide what is behind them: a spruce's whorls and an arborvitae
# are dense, needles to the branch tips, so a camera does not see a gutter through them
# (the owner, 2026-12-14). The scene's boxes leave gaps between the whorls: through
# them, the expectation saw 86 % of tree_corner's west gutter's south end from 8 m
# beyond the spruce, a view the drone never takes. A bare deciduous crown still shows
# what lies behind its branches.
DENSE = ('spruce', 'columnar')
CROWN_BAND = 0.5                          # m: the crown's reach is taken per band of height
SIGHT_STEP = 0.1                          # m between the points tested along a sight line


class Crown:
    """
    A dense crown as a solid: within its branches' reach of the trunk, band by band.

    The reach of a band is the furthest any branch box in it reaches from the
    trunk; the outlines the tree was trimmed by (with their overhang) are cut out,
    as its branches were.
    """

    def __init__(self, tree: dict, keep_out: Sequence[Sequence[Point]] = ()) -> None:
        c, h, r = raycast.boxes_from(tree['boxes'])
        signs = np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)])
        corners = c[:, None, :] + np.einsum('bkj,bsj->bsk', r, signs[None] * h[:, None, :])
        self.n, self.e = (float(v) for v in tree['at'])
        reach = np.hypot(corners[..., 0] - self.e, corners[..., 1] - self.n).max(axis=1)
        low, high = corners[..., 2].min(axis=1), corners[..., 2].max(axis=1)
        bands = int(math.ceil(float(high.max()) / CROWN_BAND))
        self.reach = np.zeros(bands)
        for k in range(bands):
            on = (low < (k + 1) * CROWN_BAND) & (high > k * CROWN_BAND)
            self.reach[k] = reach[on].max() if on.any() else 0.0
        self.keep_out = [list(p) for p in keep_out]

    def holds(self, enu: np.ndarray) -> np.ndarray:
        """Return which of the points (east, north, up) lie inside the crown."""
        k = np.floor(enu[:, 2] / CROWN_BAND).astype(int)
        ok = (k >= 0) & (k < len(self.reach))
        r = np.where(ok, self.reach[np.clip(k, 0, len(self.reach) - 1)], 0.0)
        inside = ok & (np.hypot(enu[:, 0] - self.e, enu[:, 1] - self.n) <= r)
        for i in np.flatnonzero(inside):
            if any(_inside((enu[i, 1], enu[i, 0]), poly) for poly in self.keep_out):
                inside[i] = False
        return inside

    def hides(self, cam: np.ndarray, target: np.ndarray, short: float) -> bool:
        """Whether the crown lies on the sight line from cam to target, short of it by short m."""
        d = target - cam
        length = float(np.linalg.norm(d)) - short
        if length <= 0:
            return False
        # Nowhere near: no point of the line within the widest reach of the trunk.
        a, b = cam[:2], cam[:2] + d[:2] * length / float(np.linalg.norm(d))
        t0 = np.array([self.e, self.n])
        ab = b - a
        f = 0.0 if not ab.any() else float(np.clip(np.dot(t0 - a, ab) / np.dot(ab, ab), 0, 1))
        if np.linalg.norm(a + f * ab - t0) > self.reach.max():
            return False
        s = np.arange(0.0, length, SIGHT_STEP)
        pts = cam + np.outer(s / float(np.linalg.norm(d)), d)
        return bool(self.holds(pts).any())


def dense_crowns(obstacles: Sequence[dict], buildings: Sequence[dict]) -> List[Crown]:
    """Return the crowns of the truth's conifers (DENSE), cut where they were trimmed."""
    outlines = {b['name']: [f['corners'] for f in b.get('footprints', [])] for b in buildings}
    return [Crown(o, [p for name in o.get('trimmed_by', []) for p in outlines.get(name, [])])
            for o in obstacles if o.get('kind') in DENSE]


def expectation(start: Point, end: Point, height: float, outward_bearing: float,
                tris: np.ndarray, boxes: raycast.Boxes, limits: dict,
                home: Point = (0.0, 0.0),
                envelopes: Sequence[Tuple[float, float, float, float]] = (),
                lot: Sequence[Point] = (), above: bool = False,
                crowns: Sequence[Crown] = ()) -> Tuple[bool, str]:
    """
    Whether a gutter segment can be photographed from a viewpoint clear of everything.

    Clear: HOUSE_MARGIN from every building (any triangle of the world but the
    trees), TREE_MARGIN from every tree's envelope (envelope(): under a crown
    is crown), within the altitude limits and the distance from home, and over
    the owner's lot if there is one. Whether
    it is hidden is asked of the boxes themselves: through the gaps between
    branches a gutter can be seen, but not through crowns (dense ones, DENSE: Crown).
    Photographed from the side: from there SEEN of the
    segment's points on its lip are in view, unhidden, and no more than MAX_DOWN_DEG
    below the camera. above: or else from above with the gimbal camera (sensor class
    A+D), as the drone's viewpoints from above are (pathplan.AboveConfig): straight
    out from the segment's middle, at least ABOVE_MIN_DOWN_DEG down to it, SEEN of the
    points unhidden; or from beside it and higher, the whole segment in the picture
    (pathplan.beside_viewpoints). Returns (True, "side" or "above"), or (False, why not). Whether
    the drone can get there, seeing its way, is not asked: missing a segment this says
    can be photographed counts as over-cautious. 能否从一个与一切保持余量的视点拍到这段
    水槽：离建筑 HOUSE_MARGIN、离树 TREE_MARGIN、在高度和距离限制以内，有地块时在地块上方；
    从侧面看，水槽外沿上至少 SEEN 的点没被挡住，且不低于相机中心 MAX_DOWN_DEG。above 为真时，
    侧面不行还可以用云台相机从上方拍（与无人机从上方的视点相同）。不问无人机能否飞到那里。
    """
    a, b = np.array(start, float), np.array(end, float)
    along = (b - a) / max(float(np.linalg.norm(b - a)), 1e-9)
    az = math.radians(outward_bearing)
    out = np.array([math.cos(az), math.sin(az)])
    mid = (a + b) / 2
    lip = height + LIP
    k = np.linspace(0.0, 1.0, SAMPLES)[:, None]
    targets = a + k * (b - a)
    tgt = np.column_stack([targets[:, 1], targets[:, 0], np.full(SAMPLES, lip)])

    def clear(pts):
        xy = np.array([p for p, _ in pts]).reshape(-1, 2)
        z = np.array([h for _, h in pts])
        ok = (z >= limits['min_altitude']) & (z <= limits['max_altitude'])
        ok &= np.hypot(xy[:, 0] - home[0], xy[:, 1] - home[1]) <= limits['max_distance']
        if lot:
            ok &= np.array([_inside(tuple(p), lot) for p in xy], dtype=bool)
        enu = np.column_stack([xy[:, 1], xy[:, 0], z])
        if len(tris):
            ok &= raycast.mesh_distance(enu, tris) >= HOUSE_MARGIN
        ok &= raycast.box_distance(enu, boxes) >= TREE_MARGIN
        for n, e, radius, top in envelopes:
            ok &= (np.hypot(xy[:, 0] - n, xy[:, 1] - e) >= radius + TREE_MARGIN) | \
                (z >= top + TREE_MARGIN)
        return enu[ok]

    def seen(cam, max_down: Optional[float]) -> Optional[float]:
        """Return the share of the lip's points cam sees; None if too many are too far down."""
        d = tgt - cam
        dist = np.linalg.norm(d, axis=1)
        steep = (np.degrees(np.arcsin(-d[:, 2] / dist)) > max_down if max_down is not None
                 else np.zeros(len(d), dtype=bool))
        if steep.mean() > 1.0 - SEEN:
            return None
        # Hits short of the lip by more than 0.3 m hide it (the gutter itself
        # does not). 在外沿前 0.3 米以外的遮挡才算（水槽本身不算）。
        t = np.minimum(raycast.hit_triangles(cam, d, tris) if len(tris) else np.inf,
                       raycast.hit_boxes(cam, d, boxes))
        shown = (t * dist >= dist - 0.3) & ~steep
        for i in np.flatnonzero(shown):
            if any(c.hides(cam, tgt[i], 0.3) for c in crowns):
                shown[i] = False
        return float(shown.mean())

    side = clear([(mid + s * along + d * out, lip + up) for d in STANDOFFS for up in ABOVES
                  for s in SHIFTS])
    down_ok = 0
    for cam in side:
        share = seen(cam + np.array([0.0, 0.0, CAMERA_UP]), MAX_DOWN_DEG)
        if share is None:
            continue
        down_ok += 1
        if share >= SEEN:
            return True, 'side'
    if above:
        steep = math.tan(math.radians(ABOVE_MIN_DOWN_DEG))
        for cam in clear([(mid + d * out, lip + up) for d in ABOVE_OUTS for up in ABOVE_ABOVES
                          if up + GIMBAL_UP >= steep * d]):
            if seen(cam + np.array([0.0, 0.0, GIMBAL_UP]), None) >= SEEN:
                return True, 'above'
        # From beside it, the whole segment in the picture, still facing it squarely.
        half = float(np.linalg.norm(b - a)) / 2
        for up in BESIDE_ABOVES:
            reach = BESIDE_IN_PICTURE * (up + GIMBAL_UP) - half
            if reach < 0:
                continue
            for cam in clear([(mid + s * along + d * out, lip + up) for d in BESIDE_OUTS
                              for s in np.arange(-reach, reach + 1e-6, 0.5)
                              if up + GIMBAL_UP >= steep * d]):
                if seen(cam + np.array([0.0, 0.0, GIMBAL_UP]), None) >= SEEN:
                    return True, 'above'
    nor = ', nor from above' if above else ''
    if not len(side):
        return False, (f'no viewpoint {HOUSE_MARGIN:g} m from the buildings and '
                       f'{TREE_MARGIN:g} m from the trees' + (' over the lot' if lot else '')
                       + nor)
    if not down_ok:
        return False, 'the clear viewpoints all look down on it too steeply' + nor
    return False, 'from every clear viewpoint, branches or the house hide it' + nor

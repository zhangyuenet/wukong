#!/usr/bin/env python3
# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
Score a gutter inspection report against the scenario's ground truth.

    python3 sim/evaluate.py log/missions/<run>/report.json sim/generated/<scenario>/truth.json
    python3 sim/evaluate.py REPORT TRUTH --poses truth_poses.jsonl

Three things are checked, separately:

  1. Judgements. The drone splits each gutter into segments itself, so its
     boundaries do not line up with the scenario's. Each reported segment is
     scored by where the debris really is, on every gutter the segment shows
     (a neighbour's included: whether it should have been photographed at all
     is check 3):
       - debris inside the segment, more than TOLERANCE from both ends
             -> the report must say "needs attention";
       - no debris within TOLERANCE of the segment -> it must say it is fine;
       - debris only within TOLERANCE of an end -> either answer is accepted.
     "partly" (seen from the side, nothing found: the report says the bottom
     did not show) is scored as "no": debris there was still missed.
     "unclear", unjudged and uninspected segments count as wrong, but for
     one set aside where the scene allows no photo (below). Segments
     the drone itself set aside as a neighbour's make no claim and are not
     scored, but they do not count as photographed either.
     A clean segment, photographed, that the report says needs attention is a
     false alarm: up to FALSE_ALARMS of the segments scored may be, and the
     report still passes. Any other wrong one fails it: debris not reported,
     "unclear" (the viewpoint did not show it), a segment set aside for no
     reason, a photo of no gutter.
  2. Nothing missed: no stretch of a target gutter (its visible part) longer
     than MAX_GAP goes unphotographed, and every piece of debris on it lies in
     a photographed stretch.
  3. Nothing else: at most MAX_INTRUSION of any gutter that is not the
     target's (a neighbour's, another building's) is photographed and judged.

In a scene with trees (truth "obstacles", sim/trees.py) or a lot, the scenario
states in advance which segments can be photographed at all (segment "expect":
"photo" or "skip", from trees.expectation; "expect_from": "above" when only the
gimbal camera can, which --class-a excuses). A "skip" segment need not be
photographed, but the report must say it was not inspected; missing a "photo"
segment is over-cautious and counts as missed (check 2). A piece of the roof's
edge the drone did not measure as an eave, reported not inspected cell by cell
("edge"), says so for the stretch of each gutter its cells lie along
(along_edge), and is scored as a segment set aside there. So is a stretch of the
outline marked from above along which no eave was measured ('outline stretches');
where no gutter hangs on it, it claims nothing and nothing is wrong. With true poses, the
flight must also keep trees.TREE_MARGIN from every branch and never go under a
crown (its envelope), and keep over the owner's lot (truth "lot") within
LOT_TOLERANCE. 有树的场景事先写明哪些段能拍到：“skip”段可以不拍，但报告必须
说明未检查；漏拍“photo”段算过于保守。有真实位姿时，还要求离每根枝条不少于
TREE_MARGIN，且不进入树冠下方。

The drone may photograph something it measured and ask the model what it is
(looks.json next to the report, HouseTask._look). Each answer is checked against
the scene: a building when every point the model was shown is a building's, near its
footprint (LOOK_GROW), no higher than its top and clear of every tree's branches
(wukong_mission.classify.on_buildings, as the offline stand-in for the model
answers), anything else when one is not. A wrong answer is
a problem either way (LOOK WRONG); said building of what is not, a margin was
narrowed where it should not have been.

What a photo showed is, by default, the stretch the report claims for it.
With --poses (the vehicle's true poses, recorded in simulation by
sim/truth_pose.py) it is recomputed: the part of each gutter that really falls
inside the judged part of the picture, seen from where the vehicle really was.
Position drift then shows up as gaps and intrusion instead of being taken on
trust. 默认按报告声明的范围计算；给出 --poses（仿真记录的真实位姿）时，按真实位姿重新
计算照片判断区域里实际看到的是哪一段水槽，位置漂移会表现为漏拍或越界。

Exit code 0 only if everything is right.
"""

import argparse
import bisect
import json
import math
import os
import sys
from typing import List, Optional, Sequence, Tuple, TYPE_CHECKING

if TYPE_CHECKING:      # for annotations; numpy is imported where it is used
    import numpy as np
    import raycast

# A stretch of one gutter, in metres along it: (gutter, from, to). 一条水槽上的一段。
Part = Tuple[dict, float, float]
# north, east, height, heading, roll, pitch
Pose = Tuple[float, float, float, float, float, float]

TOLERANCE = 0.3        # m around segment ends, for debris
LOOK_GROW = 0.5        # m: a look's points this near a building's footprint can be its
LINE_DISTANCE = 1.0    # m: a claimed stretch lies along a gutter within this of its line
HEIGHT_DISTANCE = 1.2  # m: gutters on different floors can share a line seen from above
# A piece of roof edge reported cell by cell (along_edge): how near a gutter its cells
# must be, and how much of it each stands for (the drone's height map has 0.2 m cells).
EDGE_DISTANCE = 0.6    # m
EDGE_CELL = 0.2        # m
MAX_GAP = 0.5          # m: longest stretch of a target gutter that may go unphotographed
MAX_INTRUSION = 0.5    # m: most of any other gutter that may be photographed and judged
POSE_MAX_AGE = 1.5     # s between a photo and the nearest recorded true pose
STEP = 0.05            # m between the points sampled along a gutter
# What a camera above the gutter sees is its outer lip (and debris sticking up
# above it); the truth's height is the bottom plate, 0.13 m lower and hidden
# behind the lip (sim/scenario.py). 从上方看到的是水槽外沿（和高出外沿的杂物）；
# 真值高度是底板，比外沿低 0.13 米，被外沿挡住。
LIP = 0.13
# Debris lying on the bottom is this wide across the gutter (buildings.FLAT_WIDTH): its
# top shows over the lip only from atan((LIP - top) / FLAT_WIDTH) down, across the gutter.
# 平躺在槽底的杂物横向宽度；其顶面要从横向俯角 atan((LIP - 顶高) / 宽度) 以上才露出外沿。
FLAT_WIDTH = 0.13
NEAREST_BAND = 1.5     # m: gutters this much further than the nearest one are not judged
# The share of the segments scored that may be false alarms (the owner's decision,
# 2026-12-20): they send someone up a ladder for nothing, and how often the model raises
# them on real photos only real photos tell. Debris missed is never allowed. In the 6
# whole flights of tree_corner before it, 5 of 179 were (2.8%), at most 3 of 31 in one.
FALSE_ALARMS = 0.1
NOT_INSPECTED = ('skipped', 'neighbour')
OUTLINE = 'outline stretches'      # wukong_mission.inspection.OUTLINE_STRETCHES
ROOF = 'roof not seen'              # wukong_mission.inspection.ROOF_NOT_SEEN


def _excused(g: dict, gimbal: bool = True) -> List[Tuple[float, float, str]]:
    """
    Return the stretches of g the scenario says cannot be photographed: (from, to, why), m.

    Without the gimbal camera (sensor class A), also those it says can be photographed
    only from above. 没有云台相机（A 级）时，还包括只能从上方拍到的段。
    """
    out = []
    for seg in g.get('segments', []):
        above_only = not gimbal and seg.get('expect_from') == 'above'
        if seg.get('expect') == 'skip' or above_only:
            a = _param(seg['from'], g['from'], g['to'])[0]
            b = _param(seg['to'], g['from'], g['to'])[0]
            why = 'only from above, with no gimbal camera' if above_only \
                else seg.get('expect_why', '')
            out.append((min(a, b), max(a, b), why))
    return out


# How far inside the open column's edge the drone's true position must be for the column
# to stand in for the margin from the branches outside it (branch_distance): its body,
# about 0.4 m round, and more. The plans keep the estimated position within the column
# less the planning reach, 1.75 m (Limits.column_body), which allows for the position
# error; the true position drifted 1.3 m from the axis of a 2.5 m column in Gazebo. As
# mission_check.CLEARANCE for a wall.
# 起飞通道代替树木余量时，真实位置离通道边缘至少要这么远：机体约 0.4 米，再留一些。
COLUMN_BODY = 1.0      # m


def open_column(truth: dict) -> Tuple[float, float]:
    """
    Return the open column above the takeoff point: (its radius, COLUMN_BODY).

    The radius is the scenario's, or SurveyConfig's default, 3.5 m.
    """
    return float(truth.get('open_column_radius', 3.5)), COLUMN_BODY


def footprint_distance(boxes: 'raycast.Boxes') -> 'np.ndarray':
    """
    Return each box's level distance from the upright line through the takeoff point.

    The distance from a box to an upright line is convex along it: found by halving the
    box's span of heights. 盒子到竖直线的距离沿线是凸函数：在盒子的高度范围内二分求得。
    """
    import numpy as np
    c, h, r = boxes
    corners = np.abs(r[:, 2, :] * h).sum(axis=1)                  # each box's half height

    def dist(z):
        p = np.stack([np.zeros_like(z), np.zeros_like(z), z], axis=1)
        local = np.einsum('bkj,bk->bj', r, p - c)
        return np.linalg.norm(np.maximum(np.abs(local) - h, 0.0), axis=1)

    lo, hi = c[:, 2] - corners, c[:, 2] + corners
    for _ in range(60):
        a, b = lo + (hi - lo) / 3.0, hi - (hi - lo) / 3.0
        nearer = dist(a) < dist(b)
        hi = np.where(nearer, b, hi)
        lo = np.where(nearer, lo, a)
    return dist((lo + hi) / 2.0)


def branch_distance(enu: 'np.ndarray', boxes: 'raycast.Boxes',
                    column: Optional[Tuple[float, float]]) -> 'np.ndarray':
    """
    Return the distance from each point (east, north, up) to the branches that count there.

    Every branch; but where the drone's body is wholly inside the open column the operator
    confirms clear (column: radius, body), only the branches reaching into the column
    (docs/OBSTACLE_AVOIDANCE.md, L0): what stands wholly outside is past its edge, no
    nearer than the body's width. A branch inside keeps the whole tree margin (Codex, PR
    27). 在操作员确认开阔的起飞通道里（机体整个在通道内），只算伸进通道的枝条，它们保留
    完整的树木余量；完全在通道外的在边界以外。
    """
    import numpy as np
    import raycast
    d = raycast.box_distance(enu, boxes)
    if column is None or not len(d):
        return d
    radius, body = column
    inner = np.hypot(enu[:, 0], enu[:, 1]) <= radius - body + 1e-9
    if inner.any():
        into = footprint_distance(boxes) < radius
        c, h, r = boxes
        d[inner] = raycast.box_distance(enu[inner], (c[into], h[into], r[into]))
    return d


def near_trees(truth: dict, poses: 'TruePoses', min_alt: float = 0.3) -> List[str]:
    """Where the true flight came within the tree margin of a branch, or under a crown."""
    if not truth.get('obstacles') or not poses.rows:
        return []
    import numpy as np
    import raycast
    import trees
    p = np.array([(r['e'], r['n'], r['alt']) for r in poses.rows if r['alt'] > min_alt])
    if not len(p):
        return []
    column = open_column(truth)
    out = []
    for o in truth['obstacles']:
        d = branch_distance(p, raycast.boxes_from(o['boxes']), column)
        i = int(np.argmin(d))
        if d[i] < trees.TREE_MARGIN:
            out.append(f'TOO CLOSE: {d[i]:.1f} m from {o["name"]} at N {p[i, 1]:.1f} '
                       f'E {p[i, 0]:.1f} alt {p[i, 2]:.1f} (margin {trees.TREE_MARGIN:g} m)')
        n, e, radius, top = trees.envelope(o)
        under = (np.hypot(p[:, 1] - n, p[:, 0] - e) < radius) & (p[:, 2] < top)
        if under.any():
            k = int(np.argmax(under))
            out.append(f'UNDER A CROWN: {o["name"]} at N {p[k, 1]:.1f} E {p[k, 0]:.1f} '
                       f'alt {p[k, 2]:.1f}')
    return out


# How far the true flight may stray off the owner's lot (truth "lot"): the vehicle's
# position error. The plans themselves keep over it (check_plan).
# 真实飞行可以偏出业主地块多远：飞机的位置误差。计划本身都在地块上方。
LOT_TOLERANCE = 0.5    # m


def _off_lot(lot: Sequence[Sequence[float]], n: float, e: float) -> float:
    """Return how far (n, e) is off the lot polygon, m (0 on it)."""
    import trees
    if trees._inside((n, e), lot):
        return 0.0
    best = math.inf
    for (n1, e1), (n2, e2) in zip(lot, list(lot[1:]) + [lot[0]]):
        dn, de = n2 - n1, e2 - e1
        k = min(1.0, max(0.0, ((n - n1) * dn + (e - e1) * de) / max(dn * dn + de * de, 1e-12)))
        best = min(best, math.hypot(n - n1 - k * dn, e - e1 - k * de))
    return best


def off_lot(truth: dict, poses: 'TruePoses', min_alt: float = 0.3) -> List[str]:
    """Where the true flight went furthest off the owner's lot, beyond LOT_TOLERANCE."""
    lot = truth.get('lot')
    if not lot or not poses.rows:
        return []
    worst = max(((_off_lot(lot, r['n'], r['e']), r) for r in poses.rows if r['alt'] > min_alt),
                key=lambda x: x[0], default=(0.0, None))
    if worst[0] <= LOT_TOLERANCE:
        return []
    r = worst[1]
    return [f'OFF THE LOT: {worst[0]:.1f} m off it at N {r["n"]:.1f} E {r["e"]:.1f} '
            f'alt {r["alt"]:.1f} (tolerance {LOT_TOLERANCE:g} m)']


# How far from where it took off the flight may end: Gazebo flights that came back
# down the open column ended 1.0-1.5 m from it, PX4's estimate drifting from the
# truth; one still moving at the landing ended 2.1 m away (Mission._to_land).
HOME_TOLERANCE = 2.0   # m, level
GROUND_TOLERANCE = 0.5   # m, up or down


def not_back(poses: 'TruePoses') -> List[str]:
    """
    Where the true flight ended, if not back on the ground where it took off.

    Landing on a roof or in a tree is a safety failure (OBSTACLE_AVOIDANCE.md L5):
    in Gazebo (the owner's scene, 2026-12-12) a hold nobody took over came down on
    the house's roof, 7.4 m up, and only the log said so. Of 372 flights kept by
    then, 33 ended away from where they took off: six after such a hold (five on
    the ground, one on that roof), most of the rest when the simulator stalled.
    """
    if not poses.rows:
        return []
    first, last = poses.rows[0], poses.rows[-1]
    d = math.hypot(last['n'] - first['n'], last['e'] - first['e'])
    up = last['alt'] - first['alt']
    if d <= HOME_TOLERANCE and abs(up) <= GROUND_TOLERANCE:
        return []
    return [f'NOT BACK: the flight ended at N {last["n"]:.1f} E {last["e"]:.1f}, {d:.1f} m from '
            f'where it took off and {up:.1f} m above it (tolerance {HOME_TOLERANCE:g} m, '
            f'{GROUND_TOLERANCE:g} m)']


def _param(p, a, b):
    """Position of p along the line a -> b, in metres from a; and distance from the line."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    length = math.hypot(dx, dy)
    ux, uy = dx / length, dy / length
    rx, ry = p[0] - a[0], p[1] - a[1]
    return rx * ux + ry * uy, abs(-rx * uy + ry * ux)


def _length(g):
    return math.dist(g['from'], g['to'])


def _overlap(lo, hi, intervals):
    return sum(max(0.0, min(hi, b) - max(lo, a)) for a, b in intervals)


def _merged(intervals):
    out = []
    for a, b in sorted(intervals):
        if out and a <= out[-1][1]:
            out[-1] = (out[-1][0], max(out[-1][1], b))
        else:
            out.append((a, b))
    return out


def _gaps(a, b, covered):
    """Uncovered stretches of a..b, longest first."""
    gaps, pos = [], a
    for lo, hi in _merged(covered):
        if hi <= pos:
            continue
        if lo > pos:
            gaps.append((pos, min(lo, b)))
        pos = max(pos, hi)
        if pos >= b:
            break
    if pos < b:
        gaps.append((pos, b))
    return sorted([g for g in gaps if g[1] - g[0] > 1e-6], key=lambda g: g[0] - g[1])


def on_line(x: dict, g: dict) -> bool:
    """Whether the stretch x claims lies along gutter g (same line, same floor, same direction)."""
    if 'height' in x and abs(x['height'] - g['height']) > HEIGHT_DISTANCE:
        return False
    s0, d0 = _param(x['from'], g['from'], g['to'])
    s1, d1 = _param(x['to'], g['from'], g['to'])
    if max(d0, d1) > LINE_DISTANCE:
        return False
    # A short stretch near a corner is close to both lines: compare directions.
    # 转角附近的短段离两条线都近：再比较方向。
    claimed = math.dist(x['from'], x['to'])
    return claimed < 0.5 or abs(s1 - s0) > 0.9 * claimed


def along_edge(x: dict, gutters: Sequence[dict]) -> List[Part]:
    """
    [(gutter, lo, hi)]: where a stretch of roof edge given cell by cell lies along gutters.

    The drone reports a piece of the roof's lower edge not measured as an eave
    by its cells ('edge', heightmap.eave_pieces), which need not lie on a line:
    a corner's three sides. On each gutter (on its floor) it lies along the
    stretches its cells within EDGE_DISTANCE of the gutter stand by, each for half
    a cell either side, and not along a part of the gutter that none stands by: a
    piece of roof not seen ('cell' m wide each, ROOF) may touch a gutter in two
    places with roof that was seen between them.
    """
    out = []
    cell = float(x.get('cell') or EDGE_CELL)
    for g in gutters:
        if 'height' in x and abs(x['height'] - g['height']) > HEIGHT_DISTANCE:
            continue
        length = _length(g)
        on = sorted(s for s, d in (_param(p, g['from'], g['to']) for p in x['edge'])
                    if d <= EDGE_DISTANCE
                    and -EDGE_DISTANCE <= s <= length + EDGE_DISTANCE)
        runs: List[List[float]] = []
        for s in on:
            if runs and s - runs[-1][1] <= 1.5 * cell:
                runs[-1][1] = s
            else:
                runs.append([s, s])
        for first, last in runs:
            lo, hi = max(0.0, first - cell / 2), min(length, last + cell / 2)
            if hi - lo > 1e-3:
                out.append((g, lo, hi))
    return out


def claimed(x: dict, gutters: Sequence[dict]) -> List[Part]:
    """[(gutter, lo, hi)]: the stretch the report claims, on every gutter it lies along."""
    if x.get('edge'):
        return along_edge(x, gutters)
    out = []
    for g in gutters:
        if not on_line(x, g):
            continue
        s0 = _param(x['from'], g['from'], g['to'])[0]
        s1 = _param(x['to'], g['from'], g['to'])[0]
        lo, hi = max(0.0, min(s0, s1)), min(_length(g), max(s0, s1))
        if hi - lo > 1e-3:
            out.append((g, lo, hi))
    return out


class TruePoses:
    """The vehicle's true poses recorded by sim/truth_pose.py, looked up by wall time."""

    def __init__(self, path: str) -> None:
        rows = []
        with open(path, encoding='utf-8') as f:
            for line in f:
                line = line.strip()
                if line:
                    rows.append(json.loads(line))
        rows.sort(key=lambda r: r['t'])
        self.t = [r['t'] for r in rows]
        self.rows = rows

    def at(self, t: Optional[float]) -> Optional[Pose]:
        """(north, east, height, heading, roll, pitch) nearest to t, or None if none is close."""
        if not self.t or t is None:
            return None
        i = bisect.bisect_left(self.t, t)
        near = [k for k in (i - 1, i) if 0 <= k < len(self.t)]
        k = min(near, key=lambda k: abs(self.t[k] - t))
        if abs(self.t[k] - t) > POSE_MAX_AGE:
            return None
        r = self.rows[k]
        return (r['n'], r['e'], r['alt'], r['heading'], r['roll'], r['pitch'])


def _parallel(x, g):
    """Whether gutter g runs the same way as the stretch x claims, on the same floor."""
    if 'height' in x and abs(x['height'] - g['height']) > HEIGHT_DISTANCE:
        return False
    cx, cy = x['to'][0] - x['from'][0], x['to'][1] - x['from'][1]
    gx, gy = g['to'][0] - g['from'][0], g['to'][1] - g['from'][1]
    n = math.hypot(cx, cy) * math.hypot(gx, gy)
    return n < 1e-9 or abs(cx * gx + cy * gy) / n > 0.9


def seen(x: dict, gutters: Sequence[dict], pose: Sequence[float]) -> List[Part]:
    """
    [(gutter, lo, hi)]: what the judged part of the picture really showed.

    Samples the top of the outer lip of every gutter running the way the
    claimed stretch runs (same floor), projects the samples from the true pose
    and keeps those inside the judged columns and the crop's rows. Of those,
    only the nearest gutter (and any in line with it) counts: the judge is told
    to judge the gutter right in front and ignore ones further away. Not tied
    to the claimed line: a drifted position estimate puts the claim off the
    gutter the camera really looked at (1.5 m in Gazebo).
    按真实位姿投影与声明方向平行、同一楼层的各水槽外沿顶部的采样点，保留落在判断区域内
    的部分；只算最近的那条（以及与它在同一条线上的）。不限于声明的那条线：位置估计漂移时，
    声明的位置会偏离相机实际拍到的水槽（Gazebo 中偏过 1.5 米）。
    """
    import numpy as np
    from wukong_perception.geometry import photo_project
    c0, c1 = x['columns']
    r0, r1 = x['rows']
    found = []
    for g in gutters:
        if not _parallel(x, g):
            continue
        length = _length(g)
        s = np.linspace(0.0, length, max(2, int(length / STEP) + 1))
        a, b = np.array(g['from'], float), np.array(g['to'], float)
        xy = a + np.outer(s / length, b - a)
        pts = np.column_stack([xy, np.full(len(s), float(g['height']) + LIP)])
        u, v, d = photo_project(pts, pose).T
        ok = (d > 0.5) & (u >= c0) & (u <= c1) & (v >= r0) & (v <= r1)
        if ok.any():
            found.append((float(np.median(d[ok])), g, s, ok))
    if not found:
        return []
    nearest = min(f[0] for f in found)
    out = []
    for depth, g, s, ok in found:
        if depth > nearest + NEAREST_BAND:
            continue                       # a gutter further back, not the one judged
        # Runs of consecutive samples. 连续的采样点构成一段。
        k = 0
        while k < len(s):
            if not ok[k]:
                k += 1
                continue
            j = k
            while j + 1 < len(s) and ok[j + 1]:
                j += 1
            out.append((g, float(s[k]), float(s[j])))
            k = j + 1
    return out


def below_lip(g: dict, lo: float, hi: float, pose: Sequence[float]) -> str:
    """
    Note the debris lying below the lip within lo..hi m of g, as seen from pose ('' if none).

    How far the photo looked down across the gutter (in the plane square to it),
    and how far down the highest such piece first shows over the lip. Debris above
    the lip always shows, and is not noted. The score is not changed: debris the
    photo could not show still had to be found (docs/PLAN.md M4, 2026-12-04).
    照片横向俯角，与其中最高的低于外沿的杂物从多大俯角起才露出外沿。不改变评分。
    """
    tops = []
    for d in g.get('debris', []):
        a = _param(d['from'], g['from'], g['to'])[0]
        b = _param(d['to'], g['from'], g['to'])[0]
        if d.get('top', LIP) < LIP and min(hi, max(a, b)) > max(lo, min(a, b)):
            tops.append(d['top'])
    if not tops:
        return ''
    ux, uy = g['to'][0] - g['from'][0], g['to'][1] - g['from'][1]
    n = math.hypot(ux, uy)
    across = abs((pose[0] - g['from'][0]) * uy - (pose[1] - g['from'][1]) * ux) / n
    down = math.degrees(math.atan2(pose[2] - g['height'] - LIP, across))
    need = math.degrees(math.atan2(LIP - max(tops), FLAT_WIDTH))
    return (f'[below the lip: seen {down:.0f} deg down, shows from {need:.0f}'
            f'{"; hidden" if down < need else ""}] ')


def evaluate(report: dict, truth: dict, poses: Optional['TruePoses'] = None,
             gimbal: bool = True) -> Tuple[List[tuple], List[str], str]:
    """
    Return (rows, problems, note): one row per judged segment, and what failed.

    gimbal: the vehicle had the gimbal camera (sensor class A+D; False for class A).
    """
    rows, problems = [], []
    gutters = truth['gutters']
    shown = {g['name']: [] for g in gutters}    # judged stretches, per truth gutter
    explained = {g['name']: [] for g in gutters}    # reported as not inspected
    verified = unverified = 0
    for p in report.get('photos', []):
        x = p.get('extra', {})
        if not x.get('from'):
            continue
        said = p['needs_attention']
        if poses is not None and x.get('columns') and x.get('rows'):
            pose = poses.at(x.get('t'))
            # A gimbal photo: the true pose of the vehicle, with the gimbal's
            # pitch and roll as measured (the report's pose has them appended).
            # 云台照片：飞机的真实位姿，加上云台实测的俯仰和横滚。
            recorded = x.get('pose') or []
            if pose is not None and len(recorded) >= 8:
                pose = (*pose[:6], recorded[6], recorded[7])
        else:
            pose = None
        if pose is not None:
            parts = seen(x, gutters, pose)
            verified += 1
        else:
            parts = claimed(x, gutters)
            unverified += said not in NOT_INSPECTED
        if said == 'neighbour':
            # Set aside by the drone itself: no claim, nothing photographed.
            # 无人机自己判定为邻居家：不评分，也不算拍到。
            rows.append((x['gutter'], x['segment'], '(not ours)', said, True, ''))
            continue
        if said == 'skipped':
            parts = claimed(x, gutters)
            for g, lo, hi in parts:
                explained[g['name']].append((lo, hi))
            # Set aside where the scene allows no photo: the right answer, not a
            # judgement to score. (Skipped where it does: wrong, as before.)
            # 场景本就拍不到的段被放弃：这是对的，不按判断评分。（能拍到的段被放弃仍算错。）
            if parts and all(_overlap(lo, hi, [(a, b) for a, b, _ in _excused(g, gimbal)])
                             >= 0.5 * (hi - lo) for g, lo, hi in parts):
                main = max(parts, key=lambda q: q[2] - q[1])[0]
                rows.append((main['name'], x['segment'], 'skip (the scene)', said, True,
                             p.get('findings', '')))
                continue
            if not parts and x['gutter'] in (OUTLINE, ROOF):
                # The home's edge was not measured there, or its roof not seen, the report
                # says, and a gutter may hang: none does. Nothing is claimed, so nothing
                # is wrong.
                rows.append((x['gutter'], x['segment'], '(no gutter there)', said, True, ''))
                continue
        if said != 'skipped':
            for g, lo, hi in parts:
                shown[g['name']].append((lo, hi))
        if not parts:
            if any(on_line(x, g) for g in gutters) or pose is not None:
                why = 'the judged part of the picture shows no gutter'
            else:
                why = 'not on any gutter of the scenario'
            rows.append((x['gutter'], x['segment'], '-', said, False, why))
            continue
        inner = near = 0.0
        for g, lo, hi in parts:
            debris = [tuple(sorted((_param(d['from'], g['from'], g['to'])[0],
                                    _param(d['to'], g['from'], g['to'])[0])))
                      for d in g.get('debris', [])]
            inner += _overlap(lo + TOLERANCE, hi - TOLERANCE, debris)
            near += _overlap(lo - TOLERANCE, hi + TOLERANCE, debris)
        expect = 'yes' if inner > 0.0 else ('no' if near == 0.0 else 'either')
        answer = 'no' if said == 'partly' else said
        ok = answer in ('yes', 'no') and (expect == 'either' or answer == expect)
        # Named after the target gutter it shows most of (else whatever it shows most of).
        # 以它拍到最多的目标水槽命名，没有目标水槽时以拍到最多的水槽命名。
        main = max(parts, key=lambda q: (q[0].get('target', True), q[2] - q[1]))[0]
        others = sorted({g['name'] for g, _, _ in parts} - {main['name']})
        view = ''.join(below_lip(g, lo + TOLERANCE, hi - TOLERANCE, pose)
                       for g, lo, hi in parts) if pose is not None else ''
        why = (view + p.get('findings', '')
               + (f' [also shows {", ".join(others)}]' if others else ''))
        rows.append((main['name'], x['segment'], f'{expect} ({inner:.2f} m inside)', said, ok,
                     why))

    for g in gutters:
        if g.get('target', True):
            # Nothing missed: every piece of debris, and no long unphotographed
            # stretch, but where the scene allows no photo; there the report
            # must say it was not inspected. 不漏：每处杂物都拍到，也没有超过 MAX_GAP
            # 的漏拍；场景无法拍摄的部分除外，但报告必须说明未检查。
            excused = _excused(g, gimbal)
            spans = [(lo, hi) for lo, hi, _ in excused]
            for lo, hi, why in excused:
                said_so = _merged(shown[g['name']] + explained[g['name']])
                if _overlap(lo, hi, said_so) < 0.5 * (hi - lo):
                    problems.append(f'UNEXPLAINED: {g["name"]}: {lo:.1f}..{hi:.1f} m cannot be '
                                    f'photographed ({why}), and the report does not say so')
            for d in g.get('debris', []):
                a = _param(d['from'], g['from'], g['to'])[0]
                b = _param(d['to'], g['from'], g['to'])[0]
                lo, hi = min(a, b), max(a, b)
                if _overlap(lo, hi, spans) >= 0.5 * (hi - lo):
                    continue
                if _overlap(lo, hi, _merged(shown[g['name']])) < 0.5 * (hi - lo):
                    problems.append(f'MISSED: {g["name"]}: debris at {lo:.1f}..{hi:.1f} m '
                                    f'(scenario segment {d["segment"]}) was not photographed')
            ends = g.get('visible') or [g['from'], g['to']]
            a, b = sorted(_param(q, g['from'], g['to'])[0] for q in ends)
            gaps = _gaps(a, b, shown[g['name']] + spans)
            if gaps and gaps[0][1] - gaps[0][0] > MAX_GAP:
                total = sum(hi - lo for lo, hi in gaps)
                lo, hi = gaps[0]
                problems.append(f'MISSED: {g["name"]}: {hi - lo:.2f} m at {lo:.1f}..{hi:.1f} m '
                                f'not photographed ({total:.2f} m of {b - a:.1f} m in all; '
                                f'limit {MAX_GAP:g} m)')
        else:
            # Nothing else: not more than a little of anyone else's gutter.
            # 不越界：别人家的水槽最多只能带进一点。
            took = sum(hi - lo for lo, hi in _merged(shown[g['name']]))
            if took > MAX_INTRUSION:
                problems.append(f'INTRUDED: {g["name"]} (not the target): {took:.2f} m '
                                f'photographed and judged (limit {MAX_INTRUSION:g} m)')
    if not report.get('flight_ok', True):
        problems.append(f'FLIGHT: did not complete: {report.get("flight_note") or "?"}')
    if poses is not None:
        problems += near_trees(truth, poses) + off_lot(truth, poses) + not_back(poses)
    if poses is None:
        note = 'what the photos showed: as claimed by the report (no true poses given)'
    else:
        note = (f'what the photos showed: checked with true poses for {verified} photo(s)'
                + (f', {unverified} taken on trust (no pose or crop recorded)'
                   if unverified else ''))
    return rows, problems, note


def false_alarm(row: tuple) -> bool:
    """Return whether a row of evaluate is a clean segment said to need attention."""
    _, _, expect, said, ok, _ = row
    return not ok and said == 'yes' and expect.startswith('no ')


def passes(rows: Sequence[tuple], problems: Sequence[str]) -> bool:
    """Return whether a report passes: nothing wrong but a few false alarms (FALSE_ALARMS)."""
    scored = [r for r in rows if r[3] != 'neighbour']
    wrong = [r for r in scored if not r[4]]
    return (bool(scored) and not problems and all(false_alarm(r) for r in wrong)
            and len(wrong) <= FALSE_ALARMS * len(scored))


def looks(found: Sequence[dict], truth: dict) -> Tuple[List[str], List[str]]:
    """Return (lines, problems) for the looks the drone took (see the module's docstring)."""
    import numpy as np
    from wukong_mission.classify import on_buildings
    lines, problems = [], []
    for k in found:
        pts = k.get('points') or []
        on = on_buildings(np.asarray(pts, dtype=float).reshape(-1, 3), truth, LOOK_GROW)
        off = int((~on).sum())
        building = bool(pts) and off == 0
        n, e = k.get('at', (0.0, 0.0))
        said = k.get('kind', '?') + (f' ({k["confidence"]})' if k.get('confidence') else '')
        where = (f'{k.get("label", "look")} at N {n:.1f} E {e:.1f}, {k.get("area", 0.0):.1f} '
                 f'm^2: said {said}; ' + ('on a building' if building else
                                          f"{off} of {len(pts)} point(s) not a building's"))
        kind, taken = k.get('kind'), bool(k.get('building'))
        aside = ' (not taken: low confidence)' if kind == 'building' and not taken else ''
        if kind not in ('building', 'tree', 'other', 'cannot_tell'):
            lines.append(f'{where}: not answered')
        elif (kind == 'building') == building:
            lines.append(f'{where}: right{aside}')
        else:
            problems.append(f'LOOK WRONG: {where}'
                            + (': a margin was narrowed by it' if taken else aside))
    return lines, problems


def _find_poses(report_path):
    """truth_poses.jsonl next to the report or one directory up (eval runs), if any."""
    d = os.path.dirname(os.path.abspath(report_path))
    for c in (os.path.join(d, 'truth_poses.jsonl'),
              os.path.join(os.path.dirname(d), 'truth_poses.jsonl')):
        if os.path.isfile(c):
            return c
    return None


def stays_down(truth: dict) -> Optional[str]:
    """Return why the scene expects no takeoff at all, if it does: snow lies on the site."""
    if (truth.get('prior') or {}).get('snow'):
        return 'snow lies on the site'
    return None


def stayed_down(report: dict, poses: Optional[TruePoses]) -> Tuple[bool, str]:
    """Return whether the drone stayed on the ground, saying why, and what shows it."""
    climbed = max((r['alt'] for r in poses.rows), default=0.0) if poses is not None else 0.0
    note = report.get('flight_note', '')
    if report.get('plan') or report.get('photos') or climbed > 0.5:
        return False, f'it took off (up to {climbed:.1f} m): {note}'
    return bool(note), f'no takeoff: {note}'


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('report')
    ap.add_argument('truth')
    ap.add_argument('--poses', help='true poses recorded by sim/truth_pose.py (default: '
                                    'truth_poses.jsonl next to the report or one level up)')
    ap.add_argument('--class-a', action='store_true',
                    help='the vehicle had no gimbal camera (sensor class A): segments the '
                         'scenario says can be photographed only from above are excused')
    args = ap.parse_args(argv)
    with open(args.report, encoding='utf-8') as f:
        report = json.load(f)
    with open(args.truth, encoding='utf-8') as f:
        truth = json.load(f)
    path = args.poses or _find_poses(args.report)
    poses = TruePoses(path) if path else None
    why = stays_down(truth)
    if why:
        ok, said = stayed_down(report, poses)
        print(f'expected no takeoff ({why}); {said}\n'
              + ('the drone stayed on the ground, as it should' if ok
                 else 'report does NOT match the scenario'))
        return 0 if ok else 1
    rows, problems, note = evaluate(report, truth, poses, gimbal=not args.class_a)
    path = os.path.join(os.path.dirname(os.path.abspath(args.report)), 'looks.json')
    if os.path.isfile(path):
        with open(path, encoding='utf-8') as f:
            said, wrong = looks(json.load(f), truth)
        for line in said:
            print(line)
        problems += wrong
    print(f'{"gutter":<20} {"seg":>3}  {"expected":<22} {"report":<9} result')
    for row in sorted(rows, key=lambda r: (r[0], r[1])):
        name, i, expect, said, ok, why = row
        result = 'OK' if ok else 'FALSE ALARM' if false_alarm(row) else 'WRONG'
        print(f'{name:<20} {i:>3}  {expect:<22} {said:<9} {result}'
              + ('' if ok else f'  {why[:90]}'))
    for p in problems:
        print(p)
    print(note)
    scored = [r for r in rows if r[3] != 'neighbour']
    right = sum(r[4] for r in scored)
    alarms = sum(false_alarm(r) for r in scored)
    good = passes(rows, problems)
    partly = sum(r[3] == 'partly' for r in scored)
    if partly:
        print(f'{partly} segment(s) only partly inspected (photographed from the side)')
    print(f'\n{right}/{len(scored)} reported segments right, {len(problems)} problem(s)'
          + (f', {alarms} false alarm(s) of {int(FALSE_ALARMS * len(scored))} allowed'
             if alarms else '')
          + ('' if good else ' -- report does NOT match the scenario'))
    return 0 if good else 1


if __name__ == '__main__':
    sys.exit(main())

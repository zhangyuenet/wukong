# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
Line scans up with each other before merging them.

Each scan is converted with the vehicle's pose estimate at that moment. In
Gazebo the position is good to about 0.1 m, but the heading is off by up to
several degrees, differently from one scan to the next (fitted against the
true world: -6 deg just after takeoff, then within about 2.5 deg either way):
at 15 m, 3 deg moves a wall 0.8 m sideways. Merged, such scans widen every
roof edge, bend eaves and make false ones. So each scan is turned about where
the vehicle was and shifted only a little, onto the planes (walls, roofs,
ground) of all the others (point to plane). Turned scans of the same wall
from two places agree only when each is turned by its own error, so, with the
positions trusted, the errors themselves are found, not only how they differ.
每次扫描用当时的位姿估计转换。Gazebo 中位置估计误差约 0.1 米，但航向误差可达数度，
而且每次扫描都不一样（按真实几何拟合：刚起飞时 -6 度，之后在正负约 2.5 度以内）：
15 米外 3 度就把墙横向推开 0.8 米。这样的扫描合并后屋檐变宽、变弯，还会多出假屋檐。
所以每次扫描绕当时飞机的位置旋转，只允许很小的平移，对齐到其余所有扫描的平面上
（墙、屋顶、地面；点到平面）。从两个位置看同一面墙，只有各自按自己的误差旋转时才能
重合，所以在位置可信的前提下，求出的是误差本身，而不只是它们之间的差。

An earlier version only shifted each scan, taking the heading errors for
small next to the position errors; it was worse than not lining up at all.
早先的版本只平移、认为航向误差远小于位置误差，结果比不对齐还差。

Points far from their plane are weighted down (a Geman-McClure kernel, see
KERNEL). Without it, every point within the gate (up to 0.5 m from a plane)
pulled as hard as one on it; a scan with few walls in it, seen with a 10 m
depth range, could then be turned 5-8 deg the wrong way.
"""

from dataclasses import dataclass
import math
from typing import List, Optional, Sequence, Tuple

import numpy as np


@dataclass
class Alignment:
    """Per scan: the heading correction (deg) about its centre, the shift after it, the match."""

    headings: List[float]
    shifts: List[Tuple[float, float, float]]   # (north, east, up), m
    matched: List[float]                       # fraction of points on the others' planes


def _voxel_keys(p: np.ndarray, res: float) -> np.ndarray:
    v = np.floor(p / res).astype(np.int64) + (1 << 20)
    return (v[:, 0] << 42) | (v[:, 1] << 21) | v[:, 2]


def _downsample(p: np.ndarray, res: float) -> np.ndarray:
    """Keep one point (the mean) per voxel."""
    keys = _voxel_keys(p, res)
    order = np.argsort(keys)
    _, start = np.unique(keys[order], return_index=True)
    sums = np.add.reduceat(p[order], start, axis=0)
    counts = np.diff(np.append(start, len(order)))[:, None]
    return sums / counts


# The least spread of a voxel's points across a plane (standard deviation, m)
# for it to be one: a millimetre, far under any real plane's (a tenth of a
# voxel or more) and far over rounding's.
SPREAD = 1e-3


@dataclass
class _Sums:
    """Per voxel of a cloud, keys sorted: its points' count, sum and sum of outer products."""

    keys: np.ndarray        # (V,) int64
    count: np.ndarray       # (V,) int64
    total: np.ndarray       # (V, 3)
    outer: np.ndarray       # (V, 3, 3)


def _sums(p: np.ndarray, res: float) -> _Sums:
    if not len(p):
        return _Sums(np.zeros(0, np.int64), np.zeros(0, np.int64), np.zeros((0, 3)),
                     np.zeros((0, 3, 3)))
    keys = _voxel_keys(p, res)
    order = np.argsort(keys)
    k, start, counts = np.unique(keys[order], return_index=True, return_counts=True)
    ps = p[order]
    return _Sums(k, counts, np.add.reduceat(ps, start, axis=0),
                 np.add.reduceat(ps[:, :, None] * ps[:, None, :], start, axis=0))


def _planes(count: np.ndarray, total: np.ndarray, outer: np.ndarray, min_points: int
            ) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Per voxel, from its sums: whether its points lie on a plane, their mean, the normal."""
    n = len(count)
    flat, centre, normal = np.zeros(n, bool), np.zeros((n, 3)), np.zeros((n, 3))
    many = np.nonzero(count >= min_points)[0]
    if len(many):
        c = count[many]
        mean = total[many] / c[:, None]
        cov = outer[many] / c[:, None, None] - mean[:, :, None] * mean[:, None, :]
        w, v = np.linalg.eigh(cov)
        # Not a corner, nor clutter; nor a line, which has no normal. Points in
        # a row have both smaller spreads at rounding's size (1e-13 m^2 and
        # under), and which is the smaller, so the normal, was rounding's
        # choice: 17 of the 2595 planes at 1 m of two_storey's survey in Gazebo
        # (2026-12-06); the next least spread was 1.1 mm.
        flat[many] = (w[:, 0] <= 0.2 * w[:, 1]) & (w[:, 1] > SPREAD ** 2)
        centre[many] = mean
        normal[many] = v[:, :, 0]
    return flat, centre, normal


class PlaneModel:
    """Per voxel of a cloud: centre and plane normal, where the points there lie on a plane."""

    def __init__(self, p: np.ndarray, res: float, min_points: int = 6) -> None:
        s = _sums(np.asarray(p, dtype=np.float64), res)
        self._keep(res, s.keys, *_planes(s.count, s.total, s.outer, min_points))

    @classmethod
    def of(cls, res: float, keys: np.ndarray, flat: np.ndarray, centre: np.ndarray,
           normal: np.ndarray) -> 'PlaneModel':
        """Make one of every voxel's keys (sorted), and whether, where and how it is a plane."""
        m = cls.__new__(cls)
        m._keep(res, keys, flat, centre, normal)
        return m

    def _keep(self, res: float, keys: np.ndarray, flat: np.ndarray, centre: np.ndarray,
              normal: np.ndarray) -> None:
        self.res = res
        self.keys = keys[flat]
        self.centres = centre[flat]
        self.normals = normal[flat]

    def lookup(self, p: np.ndarray) -> np.ndarray:
        """Return the index of the plane in each point's voxel, or -1."""
        if not len(self.keys):
            return np.full(len(p), -1)
        keys = _voxel_keys(p, self.res)
        i = np.clip(np.searchsorted(self.keys, keys), 0, len(self.keys) - 1)
        return np.where(self.keys[i] == keys, i, -1)


class _Together:
    """
    The voxels of several scans together, at one resolution, as the scans move.

    Each scan is lined up with all the others, so the planes are wanted of
    every scan but one, in turn. Made afresh from the others' points each time,
    they took 9 of the 13 s a survey's last decision took offline with 46 scans
    (the cost grows with the square of their number), and over Mission's 30 s
    once in Gazebo (two_storey_below_lip, 2026-12-06). A voxel's plane comes
    from its points' count, sum and sum of outer products, which add up: so
    the sums of all the scans are kept, and those of one taken away where it
    has points; the planes elsewhere are the same as all the scans' together.
    """

    def __init__(self, sums: Sequence[_Sums], res: float, min_points: int = 6) -> None:
        self.res, self.min_points = res, min_points
        self.keys = np.unique(np.concatenate([s.keys for s in sums]))
        v = len(self.keys)
        self.count = np.zeros(v, np.int64)
        self.total, self.outer = np.zeros((v, 3)), np.zeros((v, 3, 3))
        for s in sums:
            self._add(s, 1)
        self.flat, self.centre, self.normal = _planes(self.count, self.total, self.outer,
                                                      min_points)

    def _add(self, s: _Sums, sign: int) -> np.ndarray:
        i = np.searchsorted(self.keys, s.keys)       # every key is there
        self.count[i] += sign * s.count
        self.total[i] += sign * s.total
        self.outer[i] += sign * s.outer
        return i

    def without(self, s: _Sums) -> PlaneModel:
        """Return the planes of all the scans but the one whose sums are s."""
        i = np.searchsorted(self.keys, s.keys)
        flat, centre, normal = self.flat.copy(), self.centre.copy(), self.normal.copy()
        flat[i], centre[i], normal[i] = _planes(self.count[i] - s.count, self.total[i] - s.total,
                                                self.outer[i] - s.outer, self.min_points)
        return PlaneModel.of(self.res, self.keys, flat, centre, normal)

    def move(self, old: _Sums, new: _Sums) -> None:
        """Take away a scan's sums where it was, and add them where it is now."""
        keys = np.union1d(self.keys, new.keys)
        if len(keys) > len(self.keys):
            at = np.searchsorted(keys, self.keys)
            for name in ('count', 'total', 'outer', 'flat', 'centre', 'normal'):
                a = getattr(self, name)
                grown = np.zeros((len(keys),) + a.shape[1:], a.dtype)
                grown[at] = a
                setattr(self, name, grown)
            self.keys = keys
        i = np.union1d(self._add(old, -1), self._add(new, 1))
        self.flat[i], self.centre[i], self.normal[i] = _planes(
            self.count[i], self.total[i], self.outer[i], self.min_points)


def _turn(p: np.ndarray, centre: np.ndarray, x: np.ndarray) -> np.ndarray:
    """Turn p by x[0] rad about centre (north, east), then shift by x[1:]."""
    cs, sn = np.cos(x[0]), np.sin(x[0])
    rel = p[:, :2] - centre
    return np.column_stack([centre[0] + cs * rel[:, 0] - sn * rel[:, 1] + x[1],
                            centre[1] + sn * rel[:, 0] + cs * rel[:, 1] + x[2],
                            p[:, 2] + x[3]])


def _residuals(q: np.ndarray, model: PlaneModel, gate: float):
    idx = model.lookup(q)
    ok = np.nonzero(idx >= 0)[0]
    n = model.normals[idx[ok]]
    r = np.einsum('ij,ij->i', n, q[ok] - model.centres[idx[ok]])
    good = np.abs(r) < gate
    return ok[good], n[good], r[good]


# Prior on each correction (heading rad, north, east, up), in the units of the
# mean squared residual: the heading is free to move several degrees, the
# position little. 每个修正量的先验（航向弧度、北、东、上）：航向可以变动数度，位置很少。
PRIOR = np.array([0.005, 0.05, 0.05, 0.005])
LIMITS = np.array([math.radians(10.0), 0.6, 0.6, 1.0])

# Scale of the robust kernel on the point-to-plane distance, m: a point this far
# from its plane counts a quarter, twice as far 1/25. Before (every point in the
# gate counted fully), with a 10 m depth range, scans that saw a porch, the
# ground and little wall were turned up to 7 deg the wrong way and made a false
# eave (two_storey in Gazebo). Replaying the scans of 13 runs at 10 m (6 sampling
# seeds) and 77 at 18.5 m (2 seeds), against each scan fitted to the true world
# (knowledge/episodes/2026-11-30-scan-alignment-robust-kernel.md): at 10 m the
# worst heading error of scans with walls fell from 7.2 to 1.0 deg (rms 0.44 ->
# 0.25); at 18.5 m it was unchanged (worst 1.9 -> 2.0, rms 0.25 -> 0.23). 0.1
# lost the far walls at 18.5 m (worst 9.5 deg); 0.25 was worse at 10 m; scaling
# it with each point's distance was no better than 0.15.
KERNEL = 0.15


def align_one(src: np.ndarray, centre: Sequence[float], model: PlaneModel,
              x: Optional[np.ndarray] = None, iterations: int = 10
              ) -> Tuple[np.ndarray, float]:
    """
    Find the heading correction and shift (point to plane) that put src on model's planes.

    x is (heading rad, north, east, up), turned about centre (north, east).
    Returns (x, fraction of points matched). Each point is weighted by how
    near it is to its plane (KERNEL); the fraction counts every point within
    the gate.
    求把 src 放到模型平面上的航向修正（绕 centre 旋转）和平移。
    """
    c = np.asarray(centre[:2], float)
    x = np.zeros(4) if x is None else np.array(x, float)
    gate = min(0.5, model.res)
    frac = 0.0
    for _ in range(iterations):
        q = _turn(src, c, x)
        i, n, r = _residuals(q, model, gate)
        if len(i) < 30:
            return x, 0.0
        rel = q[i, :2] - c
        j = np.column_stack([n[:, 0] * -rel[:, 1] + n[:, 1] * rel[:, 0], n])
        w = (KERNEL ** 2 / (KERNEL ** 2 + r ** 2)) ** 2
        jw = j * w[:, None]
        a = jw.T @ j / w.sum() + np.diag(PRIOR)
        b = jw.T @ r / w.sum() + PRIOR * x
        step = -np.linalg.solve(a, b)
        x = np.clip(x + step, -LIMITS, LIMITS)
        frac = len(i) / len(src)
        if abs(step[0]) < 2e-4 and np.linalg.norm(step[1:]) < 0.005:
            break
    return x, frac


def _search_heading(src: np.ndarray, centre: np.ndarray, model: PlaneModel, x: np.ndarray,
                    span_deg: float = 8.0, step_deg: float = 1.0, gate: float = 0.15
                    ) -> np.ndarray:
    """
    Return x with the heading (of span_deg either side) that puts most points on walls.

    Only points on planes that are not level count: the ground and flat roofs
    match whatever the heading. Ties go to the smaller change.
    只统计落在非水平面上的点：地面和平屋顶无论航向如何都能匹配。
    """
    best, best_n = x, -1.0
    for d in np.arange(-span_deg, span_deg + 1e-9, step_deg):
        y = x.copy()
        y[0] = x[0] + math.radians(d)
        _, n, _ = _residuals(_turn(src, centre, y), model, gate)
        score = np.count_nonzero(np.abs(n[:, 2]) < 0.7) - 1e-3 * len(src) * abs(d)
        if score > best_n:
            best, best_n = y, score
    return best


def align_scans(clouds: Sequence[np.ndarray], centres: Sequence[Sequence[float]],
                survey: Optional[Sequence[bool]] = None, sample: int = 2500,
                passes: int = 4, levels: Tuple[float, ...] = (1.0, 0.6, 0.3),
                min_match: float = 0.2, seed: int = 0
                ) -> Tuple[List[np.ndarray], Alignment]:
    """
    Turn and shift each scan onto all the others; return the scans so moved.

    centres are the vehicle's (north, east) at each scan, about which a
    heading error turns it. survey marks the scans that take part (default:
    all); the others, and scans with less than min_match of their points on
    the others' coarsest planes (they hardly overlap), stay as they are. A few
    passes over all scans in turn, each onto the others as they are by then,
    coarse planes to fine. The first pass leaves out the finest planes: until
    the others are lined up, few points meet them (in Gazebo, with headings
    4 deg off, none of row_end's scans did, and none was ever moved).
    把每次扫描旋转、平移到其余所有扫描上；centres 为每次扫描时飞机的位置（航向误差
    绕它旋转）。只有 survey 标记的扫描参与；落在其余扫描最粗一级平面上的点少于
    min_match 的（几乎不重叠）不动。依次对齐每次扫描，重复几轮，平面由粗到细。第一轮
    不用最细一级：其余扫描还没对齐时，能对上的点很少（Gazebo 中航向偏 4 度时，row_end
    没有一次扫描对上，于是一次也没动）。
    """
    clouds = [np.asarray(c, dtype=np.float64) for c in clouds]
    n = len(clouds)
    take = [True] * n if survey is None else list(survey)
    rng = np.random.default_rng(seed)
    dense, small = [], []          # what the others are matched to; what is moved
    for c, t in zip(clouds, take):
        if not t or len(c) < 50:
            dense.append(None)
            small.append(None)
            continue
        d = _downsample(c, levels[-1] / 2)
        dense.append(d)
        small.append(d[rng.choice(len(d), sample, replace=False)] if len(d) > sample else d)
    xs = [np.zeros(4) for _ in range(n)]
    frac = [0.0] * n
    active = [k for k in range(n) if small[k] is not None]
    cs = [np.asarray(centres[k][:2], float) for k in range(n)]
    # Each scan's voxel sums, as it is turned and shifted by then (_Together).
    sums = {res: {k: _sums(_turn(dense[k], cs[k], xs[k]), res) for k in active}
            for res in levels}
    for p in range(passes if len(active) > 1 else 0):
        use = levels[:-1] if p == 0 and len(levels) > 1 else levels
        # Made afresh each pass: what moving scans adds and takes away does not
        # build up rounding errors for long.
        together = {res: _Together([sums[res][k] for k in active], res) for res in use}
        for k in active:
            models = [together[res].without(sums[res][k]) for res in use]
            # The heading is searched for until the scan has been moved; then
            # only refined. 扫描移动过之前粗搜索航向，之后只细调。
            x = _search_heading(small[k], cs[k], models[-1], xs[k]) if not frac[k] else xs[k]
            first = None
            for model in models:
                x, f = align_one(small[k], cs[k], model, x)
                first = f if first is None else first
            if first >= min_match:
                if not np.array_equal(x, xs[k]):
                    moved = _turn(dense[k], cs[k], x)
                    for res in levels:
                        new = _sums(moved, res)
                        if res in together:
                            together[res].move(sums[res][k], new)
                        sums[res][k] = new
                xs[k], frac[k] = x, first
    out = [_turn(c, cs[k], xs[k]) if frac[k] else c for k, c in enumerate(clouds)]
    return out, Alignment([round(math.degrees(x[0]), 2) for x in xs],
                          [tuple(round(float(v), 3) for v in x[1:]) for x in xs],
                          [round(f, 3) for f in frac])

# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
Ways down from where the drone stopped, and checks of them, on the map as it is.

docs/designs/sudden-battery-drop.md, 4.1 (the six rules, the candidates) and 4.4 (the
return check). Space holds what one round knows round one height: the zones with their
margins, what was seen occupied, what was seen free, the record. Every way it gives was
checked leg by leg on that, exactly; the grid only proposes where to go round.

Distances: from a zone, the larger of the level distance and the height over its top, as
the plan check counts them (a zone stands on the ground, HeightField.within); from what
was seen occupied, the distance to the voxel, in three dimensions.

Pure numpy, no ROS.
"""

from dataclasses import dataclass
import math
import time
from typing import Callable, Dict, List, Optional, Sequence, Tuple

import numpy as np

from wukong_flight.skills import (Box, Cylinder, DEPTH_TOLERANCE, HeightField, Limits,
                                  MARGIN_BANDS, margin_of, on_lot, RotatedBox)
from wukong_flight.way_down import (CLOSED_SLACK, COLUMN, leg_seconds, LEG_SPEED, LEG_STOP,
                                    Point3, Record, seconds_down, Way)
from wukong_perception.voxels import OCCUPIED, VoxelMap


@dataclass(frozen=True)
class SearchConfig:
    """The figures of 4.1."""

    open_extra: float = 1.0        # m added to every margin
    clear: float = 3.0             # m from everything seen occupied
    floor: float = 0.5             # m above the ground: lower than this is ground
    radius: float = 1.5            # m round the body, seen free along a leg (explore.reach)
    half_height: float = 0.75      # m above and below it
    column_free: float = 1.0       # m round a column's line, seen free
    within: float = 12.0           # m, how far a candidate may be from the start
    spacing: float = 2.0           # m, the grid of candidates
    away_directions: int = 16
    away_most: float = 8.0         # m
    seconds: float = 0.3           # s of search
    keep: int = 6
    step: float = 0.25             # m between the samples of a leg
    detour: float = 4.0            # m past the candidates a way round may go
    return_clear: float = 0.5      # m round the way back's line


@dataclass
class View:
    """What a round searches on: the map, the last decision's zones and limits, the site."""

    voxels: VoxelMap
    limits: Limits
    home: Tuple[float, float]
    ground: float = 0.0
    flown: Sequence[Sequence[float]] = ()           # the points flown through
    # Per voxel: seen occupied since the drop (kept though the map cleared it), and
    # counted free without a camera having looked, which does not count here.
    kept: Optional[np.ndarray] = None
    assumed: Optional[np.ndarray] = None


class _Zone:
    """A no-fly zone as arrays: level distances to it from many points at once."""

    def __init__(self, zone: object, margin: float) -> None:
        self.zone, self.margin = zone, margin
        self.name = getattr(zone, 'name', '') or 'a zone'
        if isinstance(zone, HeightField):
            ij = np.array(list(zone.cells.keys()), np.int64).reshape(-1, 2)
            self.low = np.array(zone.origin) + ij * zone.res        # each cell's low corner
            self.tops = np.array(list(zone.cells.values()), np.float64)
            self.size = zone.res

    def gaps(self, pts: np.ndarray, height: float, reach: float) -> np.ndarray:
        """
        Return each point's (N, 2) distance from the zone at height; inf beyond reach.

        The least over the zone's parts of the larger of the level distance and the
        height over the part's top.
        """
        z = self.zone
        n, e = pts[:, 0], pts[:, 1]
        if not isinstance(z, HeightField):
            over = max(0.0, height - z.top)
            if isinstance(z, Box):
                g = np.maximum(np.maximum(z.north_min - n, n - z.north_max),
                               np.maximum(z.east_min - e, e - z.east_max))
            elif isinstance(z, RotatedBox):
                b = math.radians(z.bearing_deg)
                dn, de = n - z.center[0], e - z.center[1]
                g = np.maximum(np.abs(dn * math.cos(b) + de * math.sin(b)) - z.length / 2,
                               np.abs(-dn * math.sin(b) + de * math.cos(b)) - z.width / 2)
            elif isinstance(z, Cylinder):
                g = np.hypot(n - z.center[0], e - z.center[1]) - z.radius
            else:
                raise TypeError(f'no distance to a {type(z).__name__}')
            g = np.maximum(np.maximum(g, 0.0), over)
            return np.where(g <= reach, g, np.inf)
        out = np.full(len(pts), np.inf)
        lo, hi = pts.min(axis=0) - reach - self.size, pts.max(axis=0) + reach
        near = np.flatnonzero((self.tops >= height - reach)
                              & np.all((self.low >= lo) & (self.low <= hi), axis=1))
        if not len(near):
            return out
        low, over = self.low[near], np.maximum(0.0, height - self.tops[near])
        for k in range(0, len(pts), 256):
            p = pts[k:k + 256]
            dn = np.maximum(low[None, :, 0] - p[:, None, 0], p[:, None, 0] - low[None, :, 0]
                            - self.size)
            de = np.maximum(low[None, :, 1] - p[:, None, 1], p[:, None, 1] - low[None, :, 1]
                            - self.size)
            np.maximum(dn, 0.0, out=dn)
            np.maximum(de, 0.0, out=de)
            g = np.maximum(np.sqrt(dn * dn + de * de), over[None, :]).min(axis=1)
            out[k:k + 256] = np.where(g <= reach, g, np.inf)
        return out


class Zones:
    """The zones of one set of limits, each margin widened; kept from round to round."""

    def __init__(self, limits: Limits, extra: float) -> None:
        self.limits = limits
        self.all = [_Zone(z, margin_of(z, limits) + extra) for z in limits.no_fly]


def _gap2(offset: np.ndarray, res: float) -> np.ndarray:
    """Return the squared gap from a point at offset (cells from a cell's low edge)."""
    return (np.maximum(np.maximum(-offset, offset - 1.0), 0.0) * res) ** 2


def _spread(cells: np.ndarray, reach: int, res: float) -> np.ndarray:
    """
    Return, at every second corner of a square of cells, the least squared distance.

    cells: for each cell the squared distance already there (inf: nothing). The nodes are
    the cells' low corners (reach + 2 i): each is reach cells or more from the edge. Two
    passes, an axis each: exact out to reach cells, inf beyond.
    """
    out = cells
    for _ in range(2):
        n = (out.shape[0] - 2 * reach) // 2 + 1
        best = np.full((n, out.shape[1]), np.inf, np.float32)
        for d in range(-reach, reach):
            g = float((d if d >= 0 else -d - 1) * res) ** 2
            np.minimum(best, out[reach + d:reach + d + 2 * n - 1:2, :] + g, out=best)
        out = best.T
    return out


class Space:
    """What one round knows round start, at start's height."""

    def __init__(self, view: View, start: Sequence[float], record: Record = Record(),
                 cfg: SearchConfig = SearchConfig(), zones: Optional[Zones] = None) -> None:
        self.view, self.cfg, self.record = view, cfg, record
        self.start = tuple(float(v) for v in start[:3])
        self.h = self.start[2]
        self.zones = (zones if zones is not None and zones.limits is view.limits
                      else Zones(view.limits, cfg.open_extra))
        v = view.voxels
        self.res, self.origin = v.res, v.origin
        # The voxels round the start: as far as a way may go, and as far as it looks.
        self.nodes = int(math.ceil((cfg.within + cfg.detour) / (2 * v.res)))   # each way
        # A node's step past what is asked: the room about a way's edge is then no jump.
        self.reach = int(math.ceil(cfg.clear / v.res)) + 2
        mid = np.round((np.array(self.start[:2]) - v.origin[:2]) / (2 * v.res)).astype(int) * 2
        half = 2 * self.nodes + self.reach
        self.lo = mid - half                       # the window's low cell; may be off the map
        self.n = 2 * half
        self.floor = view.ground + cfg.floor
        # From the lowest voxel any part of which is above the floor.
        self.k0 = max(0, int(math.floor((self.floor - v.origin[2]) / v.res + 1e-6)))
        self.k1 = min(v.shape[2], int(math.floor((self.h + cfg.clear - v.origin[2]) / v.res)) + 1)
        self._read()
        self._near: Dict[tuple, tuple] = {}            # _columns, by height
        self._flat: Optional[np.ndarray] = None        # _flat_blocked

    # -- the map -------------------------------------------------------------------------

    def _read(self) -> None:
        """Take the window of the map: what is occupied, and what was seen free."""
        v = self.view.voxels
        shape = (self.n, self.n, max(0, self.k1 - self.k0))
        self.occ = np.zeros(shape, bool)
        self.free = np.zeros(shape, bool)
        a, b = np.maximum(self.lo, 0), np.minimum(self.lo + self.n, np.array(v.shape[:2]))
        if np.any(b <= a) or shape[2] == 0:
            return
        on_map = (slice(a[0], b[0]), slice(a[1], b[1]), slice(self.k0, self.k1))
        here = (slice(a[0] - self.lo[0], b[0] - self.lo[0]),
                slice(a[1] - self.lo[1], b[1] - self.lo[1]), slice(None))
        hits, frees = v.hits[on_map], v.frees[on_map]
        hit = hits > 0
        free = frees >= v.cfg.min_free
        if self.view.assumed is not None:
            free &= ~self.view.assumed[on_map] | (frees > v.cfg.min_free)
        at = np.nonzero(hit)
        cleared = (frees[at].astype(np.int32)
                   >= v.cfg.clear_ratio * hits[at].astype(np.int32))
        free[at] = cleared
        occ = np.zeros(hit.shape, bool)
        occ[at] = ~cleared
        if self.view.kept is not None:
            kept = self.view.kept[on_map]
            occ |= kept
            free &= ~kept
        self.occ[here], self.free[here] = occ, free

    def _z(self, k: np.ndarray) -> np.ndarray:
        """Return the low edge of the window's layer k, m."""
        return self.origin[2] + (self.k0 + k) * self.res

    def _over(self, height: float) -> np.ndarray:
        """Return each layer's squared gap from a point at height."""
        low = self._z(np.arange(self.occ.shape[2]))
        return np.maximum(np.maximum(low - height, height - low - self.res), 0.0) ** 2

    def _columns(self, height: float, below: bool) -> Tuple[np.ndarray, np.ndarray]:
        """
        Return the cells (M, 2) with something seen occupied near, and its squared gap up.

        Near a point at height, within clear above or below it; below: near any point
        from there down to the floor, as a column passes them all.
        """
        gap = self._over(height)
        if below:
            gap = np.where(self._z(np.arange(len(gap))) <= height, 0.0, gap)
        use = np.flatnonzero(gap < self.cfg.clear ** 2)
        if not len(use):
            return np.zeros((0, 2), np.int64), np.zeros(0)
        part = self.occ[:, :, use[0]:use[-1] + 1]
        ij = np.argwhere(part.any(axis=2))
        if not len(ij):
            return ij, np.zeros(0)
        g = np.where(part[ij[:, 0], ij[:, 1]], gap[use[0]:use[-1] + 1][None, :], np.inf)
        return ij, g.min(axis=1)

    def _cell_gaps(self, pts: np.ndarray, ij: np.ndarray) -> np.ndarray:
        """Return the squared level gaps (points, cells) from points to window cells."""
        p = (pts - self.origin[:2]) / self.res - self.lo
        dn = p[:, None, 0] - ij[None, :, 0]
        de = p[:, None, 1] - ij[None, :, 1]
        return _gap2(dn, self.res) + _gap2(de, self.res)

    def _from_occupied(self, pts: np.ndarray, height: float, below: bool = False) -> np.ndarray:
        """Return each point's (N, 2) distance to what was seen occupied; inf past clear."""
        key = (round(height, 3), below)
        if key not in self._near:
            self._near[key] = self._columns(height, below)
        ij, g2 = self._near[key]
        return self._least(pts, ij, g2, self.cfg.clear)

    def _least(self, pts: np.ndarray, ij: np.ndarray, g2: np.ndarray, reach: float
               ) -> np.ndarray:
        out = np.full(len(pts), np.inf)
        if not len(ij) or not len(pts):
            return out
        p = (pts - self.origin[:2]) / self.res - self.lo
        k = reach / self.res + 1
        near = np.all((ij >= p.min(axis=0) - k - 1) & (ij <= p.max(axis=0) + k), axis=1)
        ij, g2 = ij[near], g2[near]
        if not len(ij):
            return out
        for a in range(0, len(pts), 256):
            d = np.sqrt((self._cell_gaps(pts[a:a + 256], ij) + g2[None, :]).min(axis=1))
            out[a:a + 256] = np.where(d < reach, d, np.inf)
        return out

    # -- open space ----------------------------------------------------------------------

    def _in_limits(self, pts: np.ndarray, height: float) -> np.ndarray:
        lim, home = self.view.limits, self.view.home
        if not lim.min_altitude - 1e-6 <= height <= lim.max_altitude + 1e-6:
            return np.zeros(len(pts), bool)
        return np.hypot(pts[:, 0] - home[0], pts[:, 1] - home[1]) <= lim.max_distance

    def is_open(self, pts: np.ndarray, height: Optional[float] = None) -> np.ndarray:
        """Return which points (N, 2) at height are in open space (4.1)."""
        height = self.h if height is None else height
        ok = self._in_limits(pts, height)
        for z in self.zones.all:
            if ok.any():
                ok[ok] = z.gaps(pts[ok], height, z.margin) == np.inf
        if ok.any():
            ok[ok] = self._from_occupied(pts[ok], height) == np.inf
        return ok

    def column(self, pts: np.ndarray, height: Optional[float] = None) -> np.ndarray:
        """Return where (N, 2) the column from height down is good (rules 5 and 6)."""
        height = self.h if height is None else height
        lim = self.view.limits
        low = min(height, lim.min_altitude)
        ok = np.hypot(pts[:, 0] - self.view.home[0],
                      pts[:, 1] - self.view.home[1]) <= lim.max_distance
        for z in self.zones.all:
            if ok.any():
                ok[ok] = z.gaps(pts[ok], low, z.margin) == np.inf
        if ok.any():
            ok[ok] = self._from_occupied(pts[ok], height, True) == np.inf
        if ok.any():
            ok[ok] = self._column_free(pts[ok], height)
        if ok.any() and (self.record.columns or self.record.stretches):
            for i in np.flatnonzero(ok):
                p = (float(pts[i, 0]), float(pts[i, 1]))
                ok[i] = not self.record.forbids((*p, height), (*p, 0.0))
        return ok

    def _column_free(self, pts: np.ndarray, height: float) -> np.ndarray:
        """Return where all within column_free was seen free from height to the floor."""
        top = int(math.floor((height - self.origin[2]) / self.res + 1e-9)) - self.k0
        if top >= self.free.shape[2]:
            return np.zeros(len(pts), bool)
        if top < 0:                                     # lower than the floor already
            return np.ones(len(pts), bool)
        r = self.cfg.column_free
        k = int(math.ceil(r / self.res)) + 1
        p = (pts - self.origin[:2]) / self.res - self.lo
        base = np.floor(p).astype(np.int64)
        d = np.arange(-k, k + 1)
        off = np.stack(np.meshgrid(d, d, indexing='ij'), axis=-1).reshape(-1, 2)
        cells = base[:, None, :] + off[None, :, :]
        g = (_gap2(p[:, None, 0] - cells[..., 0], self.res)
             + _gap2(p[:, None, 1] - cells[..., 1], self.res))
        use = g < r * r - 1e-9
        inside = np.all((cells >= 0) & (cells < self.n), axis=2)
        c = np.clip(cells, 0, self.n - 1)
        # Each cell's own column, once.
        flat = np.unique((c[..., 0] * self.n + c[..., 1])[use & inside])
        whole = np.zeros(self.n * self.n, bool)
        whole[flat] = self.free[flat // self.n, flat % self.n, :top + 1].all(axis=1)
        good = whole[c[..., 0] * self.n + c[..., 1]] & inside
        return np.all(good | ~use, axis=1)

    # -- legs ----------------------------------------------------------------------------

    def samples(self, a: Sequence[float], b: Sequence[float]) -> np.ndarray:
        """Return points (N, 2) along a -> b, both ends with them, step apart at most."""
        n = max(1, int(math.ceil(math.dist(a[:2], b[:2]) / self.cfg.step)))
        t = np.linspace(0.0, 1.0, n + 1)[:, None]
        return np.asarray(a[:2]) * (1 - t) + np.asarray(b[:2]) * t

    def leg(self, a: Point3, b: Point3) -> bool:
        """Return whether the leg a -> b is good: open space, seen free, not closed."""
        return (bool(self.is_open(self.samples(a, b)).all()) and self.seen(a, b)
                and not self.record.forbids(a, b))

    def seen(self, a: Sequence[float], b: Sequence[float]) -> bool:
        """
        Return whether what the body sweeps along a -> b was seen free (rule 4).

        As VoxelMap.first_blocked tells it, the half of the body behind a left out, on
        this round's own map: what was seen occupied since the drop is not free, nor is
        what was only assumed so.
        """
        layers = self._flat_blocked()
        if layers is None:
            return False
        a2, b2 = np.asarray(a[:2], np.float64), np.asarray(b[:2], np.float64)
        length = float(np.linalg.norm(b2 - a2))
        r = self.cfg.radius
        lo = np.floor((np.minimum(a2, b2) - r - self.origin[:2]) / self.res).astype(int) - self.lo
        hi = np.floor((np.maximum(a2, b2) + r - self.origin[:2]) / self.res).astype(int) - self.lo
        if np.any(lo < 0) or np.any(hi >= self.n):
            return False                                # past what the round looked at
        ij = np.argwhere(layers[lo[0]:hi[0] + 1, lo[1]:hi[1] + 1]) + lo
        if not len(ij):
            return True
        if length > 0:
            u = (b2 - a2) / length
            mid = self.origin[:2] + (self.lo + ij + 0.5) * self.res
            ij = ij[(mid - a2) @ u >= -self.res / 2]
            if not len(ij):
                return True
        n = max(1, int(math.ceil(length / (self.res / 2))))
        t = np.linspace(0.0, 1.0, n + 1)[:, None]
        pts = a2 * (1 - t) + b2 * t
        for k in range(0, len(pts), 128):
            if (self._cell_gaps(pts[k:k + 128], ij) < r * r - 1e-9).any():
                return False
        return True

    def _flat_blocked(self) -> Optional[np.ndarray]:
        """Return the cells not seen free over the body's height at h; None off the map."""
        half, z0 = self.cfg.half_height, self.origin[2]
        lo = int(math.floor((self.h - half - z0) / self.res + 1e-9)) - self.k0
        hi = int(math.ceil((self.h + half - z0) / self.res - 1e-9)) - self.k0
        # Lower than the floor is ground: a leg so low would meet it.
        if lo < 0 or hi > self.free.shape[2]:
            return None
        if self._flat is None:
            self._flat = ~self.free[:, :, lo:hi].all(axis=2)
        return self._flat

    # -- the first leg, away from what is near -------------------------------------------

    def away(self) -> Optional[Point3]:
        """
        Return where the shortest leg out to open space ends (rule 2); None if none is.

        A zone within whose widened margin the start lies: no nearer it than the band of
        the margin the start is in (check_plan). Every other zone: outside its widened
        margin. Each voxel seen occupied: no nearer than the start is, or than clear, an
        eighth of clear allowed.
        """
        c = self.cfg
        lengths = np.arange(1, int(round(c.away_most / c.step)) + 1) * c.step
        turn = 2 * np.pi * np.arange(c.away_directions) / c.away_directions
        u = np.stack([np.cos(turn), np.sin(turn)], axis=1)
        pts = (np.array(self.start[:2]) + u[:, None, :] * lengths[None, :, None]).reshape(-1, 2)
        ok = self.no_nearer(pts).reshape(len(u), -1)
        ok = np.logical_and.accumulate(ok, axis=1)
        if not ok.any():
            return None
        ends = np.zeros(ok.size, bool)
        at = np.flatnonzero(ok.reshape(-1))
        ends[at] = self.is_open(pts[at])
        ends = ends.reshape(ok.shape)
        first = np.where(ends.any(axis=1), ends.argmax(axis=1), ends.shape[1])
        for i in np.argsort(first, kind='stable'):
            if first[i] == ends.shape[1]:
                return None
            p = pts.reshape(len(u), -1, 2)[i, first[i]]
            end = (float(p[0]), float(p[1]), self.h)
            if self.seen(self.start, end) and not self.record.forbids(self.start, end):
                return end
        return None

    def no_nearer(self, pts: np.ndarray) -> np.ndarray:
        """Return which points (N, 2) rule 2 lets the first leg pass, from the start."""
        ok = self._in_limits(pts, self.h)
        s = np.array([self.start[:2]])
        for z in self.zones.all:
            if not ok.any():
                return ok
            m = z.margin
            at_start = float(z.gaps(s, self.h, m)[0])
            if at_start == math.inf:
                ok[ok] = z.gaps(pts[ok], self.h, m) == np.inf
                continue
            band = math.ceil(at_start / m * MARGIN_BANDS - 1e-9)      # 0: in the zone itself
            if band > 0:
                ok[ok] = z.gaps(pts[ok], self.h, m) > m * (band - 1) / MARGIN_BANDS
            else:
                deep = z.zone.depth(*self.start, m) + DEPTH_TOLERANCE
                idx = np.flatnonzero(ok)
                ok[idx] = [z.zone.depth(float(p[0]), float(p[1]), self.h, m) <= deep
                           for p in pts[idx]]
        return ok & self._voxels_no_nearer(pts)

    def _voxels_no_nearer(self, pts: np.ndarray) -> np.ndarray:
        c = self.cfg
        slack = c.clear / MARGIN_BANDS
        gap = self._over(self.h)
        use = np.flatnonzero(gap < c.clear ** 2)
        ok = np.ones(len(pts), bool)
        if not len(use):
            return ok
        ijk = np.argwhere(self.occ[:, :, use[0]:use[-1] + 1])
        if not len(ijk):
            return ok
        g2 = gap[use[0]:use[-1] + 1][ijk[:, 2]]
        d0 = np.sqrt(self._cell_gaps(np.array([self.start[:2]]), ijk[:, :2])[0] + g2)
        near = d0 < c.clear
        if near.any():
            least = (d0[near] - slack) ** 2 * (d0[near] > slack)
            for k in range(0, len(pts), 128):
                d2 = self._cell_gaps(pts[k:k + 128], ijk[near, :2]) + g2[near]
                ok[k:k + 128] &= (d2 >= least - 1e-9).all(axis=1)
        far = ~near
        if far.any() and ok.any():
            # The rest are held to one distance, so of each cell the nearest counts.
            flat = ijk[far, 0] * self.n + ijk[far, 1]
            order = np.lexsort((g2[far], flat))
            cells, first = np.unique(flat[order], return_index=True)
            ij = np.stack([cells // self.n, cells % self.n], axis=1)
            ok[ok] = self._least(pts[ok], ij, g2[far][order][first], c.clear - slack) == np.inf
        return ok

    # -- the search ----------------------------------------------------------------------

    def ways(self, stop: int, at: float, number: Callable[[], int],
             clock: Callable[[], float] = time.perf_counter,
             seconds: Optional[float] = None) -> Tuple[Tuple[Way, ...], bool]:
        """Return the soonest ways down from the start, and whether the search was whole."""
        c = self.cfg
        until = clock() + (c.seconds if seconds is None else min(seconds, c.seconds))
        s, legs, spent = self.start, (), 0.0
        away = not bool(self.is_open(np.array([s[:2]]))[0])
        if away:
            end = self.away()
            if end is None:
                return (), True
            legs, spent, s = (end,), leg_seconds(s, end), end
        cands = self._candidates(s)
        d = np.hypot(cands[:, 0] - s[0], cands[:, 1] - s[1])
        found: List[Tuple[float, Tuple[Point3, ...]]] = []
        later: List[int] = []                    # good columns no one leg reaches
        best, whole = math.inf, True
        good = np.zeros(len(cands), bool)
        told = 0
        for i in range(len(cands)):
            least = spent + (d[i] / LEG_SPEED + LEG_STOP if d[i] > 1e-6 else 0.0)
            if least >= best:
                break
            if clock() > until:
                whole = False
                break
            if i >= told:
                good[told:told + 16] = self.column(cands[told:told + 16])
                told += 16
            if not good[i]:
                continue
            p = (float(cands[i, 0]), float(cands[i, 1]), self.h)
            if d[i] <= 1e-6:
                found.append((spent, legs))
            elif self.leg(s, p):
                found.append((least, legs + (p,)))
            else:
                later.append(i)
                continue
            best = found[-1][0]
        if later and whole:
            whole = self._round(s, spent, legs, cands, d, later, best, found, clock, until)
        found.sort(key=lambda f: f[0])
        down = seconds_down(self.h)
        return tuple(self._way(stop, number(), way, t + down, at, away)
                     for t, way in found[:c.keep]), whole

    def _way(self, stop: int, number: int, legs: Tuple[Point3, ...], seconds: float, at: float,
             away: bool) -> Way:
        lot = self.view.limits.lot
        pts = [self.start, *legs]
        off = bool(lot) and any(
            not on_lot(lot, float(p[0]), float(p[1]))
            for a, b in zip(pts, pts[1:] or pts) for p in self.samples(a, b))
        return Way(stop, number, self.start, legs, seconds, at, away, off)

    def _candidates(self, s: Point3) -> np.ndarray:
        """Return where a way may come down (N, 2), the nearest to s first, s itself first."""
        c = self.cfg
        k = int(c.within // c.spacing)
        g = np.arange(-k, k + 1) * c.spacing
        grid = np.stack(np.meshgrid(g, g, indexing='ij'), axis=-1).reshape(-1, 2)
        here = np.array(self.start[:2])
        more = [here[None, :] + grid, np.array([self.view.home], np.float64)]
        if len(self.view.flown):
            more.append(np.array([p[:2] for p in self.view.flown], np.float64))
        pts = np.concatenate(more)
        pts = pts[np.hypot(*(pts - here).T) <= c.within + 1e-9]
        d = np.hypot(pts[:, 0] - s[0], pts[:, 1] - s[1])
        pts = pts[d > 0.05]
        pts = pts[np.unique(np.round(pts, 2), axis=0, return_index=True)[1]]
        d = np.hypot(pts[:, 0] - s[0], pts[:, 1] - s[1])
        return np.concatenate([np.array([s[:2]]), pts[np.argsort(d, kind='stable')]])

    # -- round what stands in the way ----------------------------------------------------

    def _round(self, s: Point3, spent: float, legs: Tuple[Point3, ...], cands: np.ndarray,
               d: np.ndarray, later: List[int], best: float, found: list,
               clock: Callable[[], float], until: float) -> bool:
        """Look for ways with a turn to the candidates later; return whether all were tried."""
        lat = None
        for i in later:
            if spent + d[i] / LEG_SPEED + 2 * LEG_STOP >= best:
                break                                    # nor any farther one
            if clock() > until:
                return False
            if lat is None:
                lat = _Lattice(self, s)
            p = (float(cands[i, 0]), float(cands[i, 1]), self.h)
            way = lat.to(p, best - spent)
            if way is not None:
                t = spent + sum(leg_seconds(a, b) for a, b in zip((s,) + way, way))
                found.append((t, legs + way))
                best = min(best, t)
        return True

    # -- checks --------------------------------------------------------------------------

    def closed(self, way: Way, leg: int, position: Sequence[float]
               ) -> Tuple[Optional[int], str]:
        """
        Return the first part closed of what is still to fly of way, and why; None if none.

        leg: the one the drone is on, from where it is on it; len(way.legs): the column,
        from the drone's height down. What lies behind is not looked at again.
        """
        pts = (way.start, *way.legs)
        for i in range(leg, len(way.legs)):
            a, b = pts[i], pts[i + 1]
            if i == leg:
                a = _along(a, b, position)
            line = self.samples(a, b)
            if i == 0 and way.away:
                if not (self.no_nearer(line).all() and self.is_open(line[-1:])[0]):
                    return i, 'the first leg comes nearer to something than it may'
            elif not self.is_open(line).all():
                return i, 'not in open space'
            if not self.seen(a, b):
                return i, 'not all seen free'
            why = self.record.forbids(a, b)
            if why:
                return i, why
        height = self.h if leg < len(way.legs) else min(self.h, float(position[2]))
        if not self.column(np.array([way.place[:2]]), height)[0]:
            return COLUMN, self.why_not(way.place, height)
        return None, ''

    def why_not(self, place: Sequence[float], height: float) -> str:
        """Return what is wrong with the column below place, for the log."""
        p = np.array([place[:2]], np.float64)
        low = min(height, self.view.limits.min_altitude)
        for z in self.zones.all:
            if z.gaps(p, low, z.margin)[0] != np.inf:
                return f'the column is within {z.margin:g} m of {z.name}'
        d = float(self._from_occupied(p, height, True)[0])
        if d != math.inf:
            return f'something was seen {d:.1f} m from the column'
        if not self._column_free(p, height)[0]:
            return 'the column was not all seen free'
        return (self.record.forbids((*p[0], height), (*p[0], 0.0))
                or "the column is past the flight's limits")


def _along(a: Sequence[float], b: Sequence[float], p: Sequence[float]) -> Point3:
    """Return the point of the leg a -> b nearest p."""
    d = [b[k] - a[k] for k in range(3)]
    dd = sum(v * v for v in d)
    t = 1.0 if dd < 1e-12 else min(1.0, max(0.0, sum((p[k] - a[k]) * d[k]
                                                     for k in range(3)) / dd))
    return tuple(float(a[k] + t * d[k]) for k in range(3))


READ_EVERY = 0.25          # m between the points a leg is read off at on the grid


class _Lattice:
    """
    Where a leg may pass, on a 0.5 m grid at the search's height, to look for turns.

    At each node how much room there is: the distance to spare to every margin, to what
    was seen occupied and to what was not seen free. Between nodes it is read off by
    interpolation, never too much (_read), so that what is found here is not refused by
    the check that settles it, Space.leg: a path refused at a corner was given up, and the
    list called complete without it.
    """

    def __init__(self, space: Space, s: Point3) -> None:
        self.space, self.s = space, s
        c, res = space.cfg, space.res
        self.step = 2 * res
        # What a node must have for a step between two such to be read as clear (_read).
        self.least = self.step ** 2 / (4 * c.radius)
        n = 2 * space.nodes + 1
        self.at0 = space.origin[:2] + (space.lo + space.reach) * res
        self.shape = (n, n)
        i, j = np.meshgrid(np.arange(n), np.arange(n), indexing='ij')
        self.pts = self.at0 + np.stack([i, j], axis=-1).reshape(-1, 2) * self.step
        room = np.where(space._in_limits(self.pts, space.h), 1.0, -1.0)
        for z in space.zones.all:
            g = z.gaps(self.pts, space.h, z.margin + 1.0)
            np.minimum(room, g - z.margin, out=room)
        # What was seen occupied, and what was not seen free: from the window's cells.
        cells = np.full((space.n, space.n), np.inf, np.float32)
        ij, g2 = space._columns(space.h, False)
        cells[ij[:, 0], ij[:, 1]] = g2
        d = np.sqrt(_spread(cells, space.reach, res)).reshape(-1)
        np.minimum(room, np.minimum(d, space.reach * res) - c.clear, out=room)
        self.open = room
        blocked = space._flat_blocked()
        self.blocked = blocked if blocked is not None else np.ones((space.n, space.n), bool)
        self.free = self._seen_room(self.blocked)
        self.shut = self._record_room(None)
        self.room = np.minimum(np.minimum(self.open, self.free), self.shut).reshape(n, n)
        self._from_start()
        self._cost: Optional[np.ndarray] = None

    def _seen_room(self, blocked: np.ndarray) -> np.ndarray:
        cells = np.where(blocked, np.float32(0.0), np.float32(np.inf))
        d = np.sqrt(_spread(cells, self.space.reach, self.space.res)).reshape(-1)
        return np.minimum(d, self.space.reach * self.space.res) - self.space.cfg.radius

    def _record_room(self, start: Optional[Point3]) -> np.ndarray:
        """
        Return how far each node is outside what is closed; from start, as it may move.

        Less half the step a leg is read off at (_clear): between two readings it may cut
        a corner of what is closed, and Record.forbids lets it into none.
        """
        room = np.full(len(self.pts), 1.0)
        rec, h = self.space.record, self.space.h
        for entry in rec.columns + rec.stretches:
            depth = np.array([entry.depth((float(p[0]), float(p[1]), h)) for p in self.pts])
            if depth.max() <= 0.0:
                continue                         # no level leg at this height enters it
            first = entry.depth(start) if start is not None else 0.0
            may = first + CLOSED_SLACK if first > 0 else 0.0
            np.minimum(room, may - depth - READ_EVERY / 2, out=room)
        return room

    def _read(self, room: np.ndarray, pts: np.ndarray) -> np.ndarray:
        """
        Return the room at points (..., 2), between the nodes by interpolation, no more.

        A distance curves by 1 / itself at most, and none here is under the body's radius
        where the room is 0: interpolated over a step it is too much by no more than what
        is taken off, f (1 - f) step^2 / (2 radius) along each axis.
        """
        q = (pts - self.at0) / self.step
        n = self.shape[0]
        k = np.clip(np.floor(q).astype(np.int64), 0, n - 2)
        f = np.clip(q - k, 0.0, 1.0)
        i, j, fi, fj = k[..., 0], k[..., 1], f[..., 0], f[..., 1]
        flat = room.reshape(-1)
        a = i * n + j
        over = (fi * (1 - fi) + fj * (1 - fj)) * self.step ** 2 / (2 * self.space.cfg.radius)
        return ((flat[a] * (1 - fj) + flat[a + 1] * fj) * (1 - fi)
                + (flat[a + n] * (1 - fj) + flat[a + n + 1] * fj) * fi) - over

    def _clear(self, room: np.ndarray, a: Sequence[float], to: np.ndarray) -> np.ndarray:
        """
        Return which of the points to (N, 2) a straight leg from a reaches with room.

        The point a itself is known to be good: the start, a node, or a place.
        """
        ok = np.ones(len(to), bool)
        a = np.asarray(a[:2], np.float64)
        far = np.hypot(*(to - a).T)
        order = np.argsort(far)
        for part in np.array_split(order, max(1, len(order) // 512)):
            if not len(part):
                continue
            n = max(1, int(math.ceil(far[part].max() / READ_EVERY)))
            t = np.linspace(0.0, 1.0, n + 1)[None, 1:, None]
            pts = a * (1 - t) + to[part][:, None, :] * t
            ok[part] = (self._read(room, pts) >= 0.0).all(axis=1)
        return ok

    def _from_start(self) -> None:
        """Work out which nodes one leg from the start reaches (first, by node)."""
        sp, s = self.space, np.asarray(self.s[:2], np.float64)
        r = sp.cfg.radius
        # What lies behind the drone at the start of its leg is not entered (Space.seen):
        # the cells round the start count only for the legs that have them ahead.
        ij = np.argwhere(self.blocked)
        near = ij[sp._cell_gaps(s[None, :], ij)[0] < (r + 0.3) ** 2] if len(ij) else ij
        rest = self.blocked
        if len(near):
            rest = self.blocked.copy()
            rest[near[:, 0], near[:, 1]] = False
        room = np.minimum(np.minimum(self.open, self._record_room(self.s)),
                          self._seen_room(rest) if len(near) else self.free)
        to = self.pts - s
        far = np.hypot(to[:, 0], to[:, 1])
        ok = (room >= self.least) & (far > 1e-6)
        ok[ok] = self._clear(room, s, self.pts[ok])
        if len(near) and ok.any():
            u = to[ok] / far[ok][:, None]
            mid = sp.origin[:2] + (sp.lo + near + 0.5) * sp.res - s
            along = u @ mid.T
            across = np.abs(u[:, :1] * mid[None, :, 1] - u[:, 1:] * mid[None, :, 0])
            hit = ((along >= -sp.res / 2) & (across < r + sp.res / 2)
                   & (along < far[ok][:, None] + r))
            ok[ok] = ~hit.any(axis=1)
        self.first = ok
        self.far = far

    def to(self, p: Point3, within: float) -> Optional[Tuple[Point3, ...]]:
        """Return the legs from the start to p with a turn or more, soonest; None if none."""
        sp = self.space
        via = np.flatnonzero(self.first)
        if len(via):
            on = np.hypot(self.pts[via, 0] - p[0], self.pts[via, 1] - p[1])
            t = (self.far[via] + on) / LEG_SPEED + 2 * LEG_STOP
            keep = t < within
            via, t = via[keep], t[keep]
            if len(via):
                seen = self._clear(self.room, p, self.pts[via])
                via, t = via[seen], t[seen]
            for i in np.argsort(t, kind='stable')[:8]:
                q = (*(float(v) for v in self.pts[via[i]]), sp.h)
                if sp.leg(self.s, q) and sp.leg(q, p):
                    return (q, p)
        return self._by_grid(p, within)

    def _by_grid(self, p: Point3, within: float) -> Optional[Tuple[Point3, ...]]:
        """Return the legs to p by the grid's shortest path, with the turns it needs."""
        n = self.shape[0]
        if self._cost is None:
            self._cost = self._flood()
        end = np.round((np.asarray(p[:2]) - self.at0) / self.step).astype(int)
        k = np.clip(end + np.array([[i, j] for i in (-1, 0, 1) for j in (-1, 0, 1)]), 0, n - 1)
        flat = k[:, 0] * n + k[:, 1]
        flat = flat[np.isfinite(self._cost[flat])]
        flat = flat[self._clear(self.room, p, self.pts[flat])] if len(flat) else flat
        if not len(flat):
            return None
        at = int(flat[np.argmin(self._cost[flat])])
        path = [at]
        while self._came[at] >= 0:
            at = int(self._came[at])
            path.append(at)
        way = self._through(np.array(path), p, within)
        if way is None or len(way) < 3:
            return way
        # The shortest path is not the soonest: each turn costs a stop. A turn a little to
        # the side may save one, so the nodes round the turns are tried as well.
        turns = np.array([q[:2] for q in way[:-1]])
        off = np.hypot(*(self.pts[:, None, :] - turns[None]).transpose(2, 0, 1))
        i, j = np.divmod(np.arange(n * n), n)
        near = ((off.min(axis=1) <= 2.5) & (i % 2 == 0) & (j % 2 == 0)
                & (self.room.reshape(-1) >= self.least))
        near[off.argmin(axis=0)] = True                      # and the turns themselves
        t = sum(leg_seconds(a, b) for a, b in zip((self.s, *way), way))
        return self._through(np.flatnonzero(near), p, min(within, t)) or way

    def _flood(self) -> np.ndarray:
        """Return the shortest way to each node from the start, m, by the grid's steps."""
        n = self.shape[0]
        ok = self.room >= self.least
        cost = np.where(self.first, self.far, np.inf).reshape(n, n)
        came = np.full((n, n), -1, np.int64)
        index = np.arange(n * n).reshape(n, n)
        steps = [(i, j) for i in (-1, 0, 1) for j in (-1, 0, 1) if i or j]
        for _ in range(4 * n):
            changed = False
            for di, dj in steps:
                a = (slice(max(0, -di), n - max(0, di)), slice(max(0, -dj), n - max(0, dj)))
                b = (slice(max(0, di), n - max(0, -di)), slice(max(0, dj), n - max(0, -dj)))
                new = cost[a] + math.hypot(di, dj) * self.step
                better = ok[b] & (new < cost[b] - 1e-6)
                if di and dj:                 # no corner is cut: both cells beside are free
                    better &= ok[a[0], b[1]] & ok[b[0], a[1]]
                if better.any():
                    changed = True
                    cost[b] = np.where(better, new, cost[b])
                    came[b] = np.where(better, index[a], came[b])
            if not changed:
                break
        self._came = came.reshape(-1)
        return cost.reshape(-1)

    def _through(self, nodes: np.ndarray, p: Point3, within: float
                 ) -> Optional[Tuple[Point3, ...]]:
        """Return the soonest legs from the start to p with turns at nodes; each checked."""
        sp = self.space
        xy = np.concatenate([[self.s[:2]], self.pts[nodes], [p[:2]]])
        n = len(xy)
        clear = np.zeros((n, n), bool)
        clear[0, 1:-1] = self.first[nodes]
        for i in range(1, n - 1):
            clear[i, i + 1:] = self._clear(self.room, xy[i], xy[i + 1:])
        clear[1:, 1:] |= clear[1:, 1:].T
        t = np.hypot(*(xy[:, None] - xy[None]).transpose(2, 0, 1)) / LEG_SPEED + LEG_STOP
        cost = np.where(clear, t, np.inf)
        for _ in range(20):
            far = cost[0].copy()
            back = np.zeros(n, int)
            while True:                       # a leg more each time round
                new = far[:, None] + cost
                least = new.min(axis=0)
                better = least < far - 1e-9
                if not better.any():
                    break
                back[better] = new.argmin(axis=0)[better]
                far = np.where(better, least, far)
            if not far[-1] < within:
                return None
            path = [n - 1]
            while path[-1]:
                path.append(int(back[path[-1]]))
            path.reverse()
            pts = [self.s, *((float(v[0]), float(v[1]), sp.h) for v in xy[path[1:-1]]), p]
            wrong = [(a, b) for a, b, q, r in zip(path, path[1:], pts, pts[1:])
                     if not sp.leg(q, r)]
            if not wrong:
                return tuple(pts[1:])
            for a, b in wrong:
                cost[a, b] = cost[b, a] = np.inf
        return None


def on_way_back(view: View, record: Record, back: Sequence[Point3], position: Point3,
                cfg: SearchConfig = SearchConfig()) -> Tuple[Point3, ...]:
    """
    Return the first point seen occupied on each line of the way back that has one (4.4).

    Its legs from the drone's position on, and the column under its last point, over the
    takeoff point: within return_clear of the line, higher than the floor.
    """
    if not back:
        return ()
    pts = [tuple(float(v) for v in position[:3])] + [tuple(p) for p in back]
    home = back[-1]
    lines = list(zip(pts, pts[1:])) + [(home, (home[0], home[1], view.ground + cfg.floor))]
    out = [_first_occupied(view, a, b, cfg) for a, b in lines]
    return tuple(p for p in out if p is not None)


def _first_occupied(view: View, a: Sequence[float], b: Sequence[float], cfg: SearchConfig
                    ) -> Optional[Point3]:
    """Return the centre of the first occupied voxel within return_clear of a -> b."""
    v = view.voxels
    a, b = np.asarray(a, np.float64), np.asarray(b, np.float64)
    length = float(np.linalg.norm(b - a))
    n = max(1, int(math.ceil(length / (v.res / 2))))
    line = a + np.linspace(0.0, 1.0, n + 1)[:, None] * (b - a)
    k = int(math.ceil(cfg.return_clear / v.res)) + 1
    r = np.arange(-k, k + 1)
    cells = np.floor((line - v.origin) / v.res).astype(np.int64)
    cells = cells[np.concatenate([[True], np.any(cells[1:] != cells[:-1], axis=1)])]
    box = np.stack(np.meshgrid(r, r, r, indexing='ij'), axis=-1).reshape(-1, 3)
    # Looked up first and made unique after: almost none is occupied, and sorting them all
    # took 0.05 s for a way back of three legs.
    i, j, h = (np.add.outer(cells[:, x], box[:, x]).ravel() for x in range(3))
    low = int(math.floor((view.ground + cfg.floor - v.origin[2]) / v.res + 1e-6))
    ok = ((i >= 0) & (i < v.shape[0]) & (j >= 0) & (j < v.shape[1])
          & (h >= max(0, low)) & (h < v.shape[2]))
    flat = (i[ok] * v.shape[1] + j[ok]) * v.shape[2] + h[ok]
    occ = v.hits.reshape(-1)[flat] > 0
    if view.kept is not None:
        occ |= view.kept.reshape(-1)[flat]
    flat = np.unique(flat[occ])
    held = v.state_at(flat) == OCCUPIED
    if view.kept is not None:
        held |= view.kept.reshape(-1)[flat]
    flat = flat[held]
    if not len(flat):
        return None
    ijk = np.stack(np.unravel_index(flat, v.shape), axis=1)
    lo = v.origin + ijk * v.res
    best, first = None, math.inf
    for m in range(0, len(ijk), 512):
        part = lo[m:m + 512]
        gap = np.maximum(np.maximum(part[:, None, :] - line[None, :, :],
                                    line[None, :, :] - part[:, None, :] - v.res), 0.0)
        near = np.einsum('ijk,ijk->ij', gap, gap) <= cfg.return_clear ** 2 + 1e-9
        for i in np.flatnonzero(near.any(axis=1)):
            s = int(near[i].argmax())
            if s < first:
                best, first = part[i] + v.res / 2, s
    return None if best is None else tuple(float(x) for x in best)

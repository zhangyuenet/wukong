# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
The site prior: what open data showed of the site before takeoff.

Heights of what stands on the site, on a grid in the local frame, in two layers:
buildings, and everything else (trees, poles, whatever is not called a building).
They come from the open airborne lidar of the owner's town (docs/PLAN.md M4, step 6),
and in simulation from the scene, with errors put in on purpose (sim/prior.py). The
same file says when the data was taken, how far off its positions may be, and, when
known, today's weather.

A prior only adds caution (docs/PLAN.md principle 6, docs/OBSTACLE_AVOIDANCE.md L0):
its things become no-fly zones beside what the drone measures, never in place of it,
so that a prior that is old, shifted or missing a structure costs at most a viewpoint,
never a margin. What it does:
  - before takeoff: no flight when snow lies on the site (the gutters may be under it),
    or when the prior shows something standing in the open column above the takeoff
    point, which the operator confirmed clear (another spot is asked for);
  - in flight: its buildings other than the house to inspect, and everything else on it,
    are no-fly zones with the margins of their kind, grown by how far off the prior may
    still be (place()). Being known before they are seen, they steer stations and ways
    away from woods and neighbours from the start, and they cover what the depth cameras
    miss (a bare tree's twigs). They do not close a leg back along the path flown
    (HeightField.prior, check_plan's flown): placed again, the prior moves, and where it
    lay before the leg was clear of it; the drone has been there.
The house to inspect is left out of the zones: the drone measures it closely, and its
photos from above need margins as tight as measured geometry allows.
"""

import dataclasses
from dataclasses import dataclass
import math
import os
from typing import Dict, Optional, Sequence, Tuple, TYPE_CHECKING

import numpy as np
from wukong_flight.skills import HeightField, on_lot
from wukong_perception.heightmap import _label

if TYPE_CHECKING:
    from wukong_perception.heightmap import HeightMap, Rectangle

PRIOR_BUILDINGS = 'buildings (site prior)'           # no-fly zone names
PRIOR_OTHER = 'trees and the rest (site prior)'
# Lower than this is not a no-fly zone of the prior (a fence, a car, a hedge): as for
# what the drone sees (inspection.surfaces_from_heightmap).
MIN_HEIGHT = 0.8                    # m
# Of the rest, lower than this is not a no-fly zone of the prior either, nor a reason to
# doubt the takeoff spot (over_column): a car, a bin, a fence, a hedge is in plain sight,
# solid to the depth cameras whenever the drone flies that low, and it may move. A car
# parked on a driveway when the data was taken, grown by the tree margin and the prior's
# error, closed the space round the takeoff spot up to 7 m (offline). Crowns and poles,
# which the cameras may miss in part, stand higher.
PLAIN_SIGHT = 2.5                   # m
# A building in the prior is at least this tall; lower raised cells are left out of the
# buildings told apart (target_mask).
MIN_BUILDING = 2.5                  # m


@dataclass(frozen=True)
class SitePrior:
    """
    Heights over the site before takeoff, in the local frame.

    origin is the (north, east) corner of cell (0, 0); rows run north, columns east.
    Heights are metres above the takeoff point's ground, nan where nothing stands.
    """

    origin: Tuple[float, float]
    res: float
    buildings: np.ndarray
    other: np.ndarray
    source: str = ''
    date: str = ''                  # when the data was taken
    # How far off the whole grid may lie, in metres: the takeoff point's position is
    # known from a satellite fix, a few metres at worst.
    position_error: float = 2.5
    # Today's weather, when known: snow lying on the ground and roofs.
    snow: Optional[bool] = None
    weather_date: str = ''

    @property
    def has_heights(self) -> bool:
        return self.buildings.size > 0

    def cell_centres(self) -> Tuple[np.ndarray, np.ndarray]:
        rows, cols = self.buildings.shape
        n = self.origin[0] + (np.arange(rows) + 0.5) * self.res
        e = self.origin[1] + (np.arange(cols) + 0.5) * self.res
        return np.meshgrid(n, e, indexing='ij')

    def describe(self) -> str:
        """One line for the planner's map and the log."""
        parts = []
        if self.has_heights:
            b = int(np.isfinite(self.buildings).sum())
            o = int(np.isfinite(self.other).sum())
            parts.append(f'heights of {b * self.res ** 2:.0f} m^2 of buildings and '
                         f'{o * self.res ** 2:.0f} m^2 of trees and the rest'
                         + (f' (data of {self.date})' if self.date else '')
                         + f', positions within {self.position_error:g} m')
        if self.snow is not None:
            parts.append(('snow lies on the site' if self.snow else 'no snow on the site')
                         + (f' ({self.weather_date})' if self.weather_date else ''))
        return '; '.join(parts) or 'empty'


def save_heights(path: str, origin: Sequence[float], res: float, buildings: np.ndarray,
                 other: np.ndarray) -> None:
    """Write the prior's height grids (the map's prior.heights file)."""
    np.savez_compressed(path, origin=np.asarray(origin, dtype=float), res=float(res),
                        buildings=np.asarray(buildings, dtype=np.float32),
                        other=np.asarray(other, dtype=np.float32))


def spec_of(prior: SitePrior, heights: Optional[str]) -> dict:
    """Return the map's `prior` section for prior, its heights saved as the file heights."""
    out: dict = {}
    if heights and prior.has_heights:
        out['heights'] = heights
    out.update(source=prior.source, date=prior.date, position_error=prior.position_error)
    if prior.snow is not None:
        out['weather'] = {'date': prior.weather_date, 'snow': prior.snow}
    return out


def load_prior(spec: dict, base_dir: str) -> SitePrior:
    """
    Read the map's `prior` section; its heights file is relative to the map's directory.

        prior:
          heights: prior.npz           # optional: save_heights()'s grids
          source: open lidar, ...
          date: '2023-05-20'
          position_error: 2.5          # m
          weather: {date: '2026-12-06', snow: false}
    """
    if not isinstance(spec, dict):
        raise ValueError(f'prior must be a mapping, not {spec!r}')
    empty = np.zeros((0, 0), dtype=np.float32)
    origin, res, buildings, other = (0.0, 0.0), 0.5, empty, empty
    if spec.get('heights'):
        path = os.path.join(base_dir, str(spec['heights']))
        with np.load(path) as z:
            origin = (float(z['origin'][0]), float(z['origin'][1]))
            res = float(z['res'])
            buildings = np.asarray(z['buildings'], dtype=float)
            other = np.asarray(z['other'], dtype=float)
        if buildings.shape != other.shape or buildings.ndim != 2 or res <= 0:
            raise ValueError(f'{path}: the two height grids must be 2-D and alike')
    error = float(spec.get('position_error', SitePrior.position_error))
    if error < 0:
        raise ValueError(f'position_error must not be negative, got {error}')
    weather = spec.get('weather') or {}
    snow = weather.get('snow')
    return SitePrior(origin=origin, res=res, buildings=buildings, other=other,
                     source=str(spec.get('source', '')), date=str(spec.get('date', '')),
                     position_error=error, snow=None if snow is None else bool(snow),
                     weather_date=str(weather.get('date', '')))


# -- where the prior lies ----------------------------------------------------------------

@dataclass(frozen=True)
class Placement:
    """Where the prior lies: shift (north, east) to add to its positions, and how far off."""

    shift: Tuple[float, float]
    error: float                    # m: the prior lies within this of shift
    support: float = 0.0            # m^2 of buildings it was placed by (0: not placed yet)
    score: float = math.nan         # m: mean height difference at shift

    def describe(self) -> str:
        if not self.support:
            return f'as given, within {self.error:g} m'
        return (f'{self.shift[0]:+.2f} m north, {self.shift[1]:+.2f} m east of where it was '
                f'given, within {self.error:g} m (by {self.support:.0f} m^2 of buildings, '
                f'heights {self.score:.2f} m apart on average)')


def unplaced(prior: SitePrior) -> Placement:
    return Placement((0.0, 0.0), prior.position_error)


def place(prior: SitePrior, points: Optional[np.ndarray], now: Placement,
          step: float = 0.25, cap: float = 2.0, raised: float = 1.0, min_support: float = 30.0,
          tie: float = 0.05, tie_share: float = 0.2, min_error: float = 0.5) -> Placement:
    """
    Place the prior by the points measured; return now if that places it no better.

    points are (north, east, altitude), the altitude above the takeoff point's ground as
    the prior's heights are. Every
    shift within now.error of now.shift, every step metres, is scored by the mean
    height difference, capped at cap, over the prior's cells: the points are binned
    into them, where the prior would lie, the highest kept, as the prior's own heights
    are (a lidar's surface keeps the highest return in a cell): binned any other way,
    outlines grow by part of a cell on one side only, and with one end of a house seen
    that pulls the prior towards it (knowledge episode 2026-12-06, "a prior pulled
    towards the end seen"). Only cells with points count, where either they or the
    prior's buildings stand raised metres or more, and not those under the prior's
    trees and the rest, as trees grow and sway. The shifts scoring within tie of the
    best, or within tie_share of the best's score where heights fit worse, are where the
    prior may lie: their spread and a step more (the truth lies off the lattice), at
    least min_error, is how far off it may still be. Offline, over 80 placements of
    close_neighbours' prior shifted up to 2.3 m, from 5 points of a recorded flight, it
    was off by 0.12 m on average and 0.28 m at most. In Gazebo the heights fit worse,
    0.3 to 0.6 m apart on average: placed from the first look round, by 32 m^2 of
    tree_front_prior's buildings, it was 0.58 m off and, with tie alone, claimed 0.5 m.
    Over 147 placements replayed from five Gazebo flights of close_neighbours_prior and
    tree_front_prior, with tie_share 0.2 and half a step's diagonal, two were 7 mm
    further off than they claimed; with the step, none (0.88 m claimed on average). A
    placement is taken by at least min_support square metres of buildings, not at the
    edge of the search (a step past min_error at least, so that a prior given within
    less can be confirmed), and only if it narrows now or claims no more than min_error:
    a prior said to be within half a metre was never placed, and added no zone (Codex,
    PR 20). A prior that lines up with nothing within its stated error stays where it
    was, as far off as it was. The house's own
    cells count too: buildings do not move, and a structure built since, or one taken
    down, costs only cap on the cells it covers, at every shift alike.
    """
    if not prior.has_heights or points is None or not len(points):
        return now
    q = int(round(prior.res / step))
    if q < 1 or abs(q * step - prior.res) > 1e-9:
        raise ValueError(f"step {step} must divide the prior's cell {prior.res}")
    reach = max(now.error, min_error + step)
    k = int(math.floor(reach / step + 1e-9))
    rows, cols = prior.buildings.shape
    # The points' highest, step metres a cell, on the lattice of every shift tried: a
    # prior cell, wherever it is tried, is q x q of these cells.
    g0 = (prior.origin[0] + now.shift[0] - k * step, prior.origin[1] + now.shift[1] - k * step)
    gi = np.floor((points[:, 0] - g0[0]) / step).astype(int)
    gj = np.floor((points[:, 1] - g0[1]) / step).astype(int)
    shape = (rows * q + 2 * k, cols * q + 2 * k)
    ok = (gi >= 0) & (gi < shape[0]) & (gj >= 0) & (gj < shape[1])
    if not ok.any():
        return now
    grid = np.full(shape, -np.inf)
    np.maximum.at(grid, (gi[ok], gj[ok]), points[ok, 2])
    # A shift of u lattice cells puts prior cell r over lattice cells u + q*r .. + q - 1:
    # the highest of each such block, for each of the q x q phases of u, once, rather
    # than once a shift (the same maxima: a lidar prior of 160 x 160 cells, 3.5 m off,
    # took 0.4 s of the decision thread a placement). Only the prior's cells some shift
    # puts a point in can be used: the rest are left out of the sums, as they were.
    blocks = {}
    for al in range(q):
        for be in range(q):
            g = grid[al:, be:]
            lr, lc = g.shape[0] // q, g.shape[1] // q
            blocks[al, be] = g[:lr * q, :lc * q].reshape(lr, q, lc, q).max(axis=(1, 3))
    r0, r1 = max(0, (int(gi[ok].min()) - 2 * k) // q), min(rows, int(gi[ok].max()) // q + 1)
    c0, c1 = max(0, (int(gj[ok].min()) - 2 * k) // q), min(cols, int(gj[ok].max()) // q + 1)
    built = np.nan_to_num(prior.buildings, nan=0.0)[r0:r1, c0:c1]
    free = ~np.isfinite(prior.other[r0:r1, c0:c1])
    best = None
    scores = {}
    for a in range(-k, k + 1):
        for b in range(-k, k + 1):
            if math.hypot(a, b) * step > reach + 1e-9:
                continue
            u, v = a + k, b + k
            m = blocks[u % q, v % q][u // q + r0:u // q + r1, v // q + c0:v // q + c1]
            use = np.isfinite(m) & free & ((m >= raised) | (built >= raised))
            if not use.any():
                continue
            score = float(np.minimum(np.abs(m[use] - built[use]), cap).mean())
            support = float((use & (built >= raised)).sum()) * prior.res ** 2
            scores[(a, b)] = score
            if best is None or score < best[0]:
                best = (score, a, b, support)
    if best is None or best[3] < min_support:
        return now
    score, a0, b0, support = best
    tie = max(tie, tie_share * score)
    spread = max(math.hypot(a - a0, b - b0) * step
                 for (a, b), s in scores.items() if s <= score + tie)
    # Off the lattice the truth lies up to half a step's diagonal from a shift tried;
    # a step allows for that, and for 7 mm more seen in Gazebo.
    error = max(min_error, spread + step)
    moved = math.hypot(a0, b0) * step
    if moved > reach - step + 1e-9:
        return now
    if error >= now.error - 1e-9 and error > min_error + 1e-9:
        return now
    return Placement((round(now.shift[0] + a0 * step, 3), round(now.shift[1] + b0 * step, 3)),
                     round(error, 3), round(support, 1), round(score, 3))


def building_labels(prior: SitePrior) -> Tuple[np.ndarray, int]:
    """Return the prior's buildings told apart by gaps: each cell's label (0: none), how many."""
    return _label(np.nan_to_num(prior.buildings, nan=0.0) >= MIN_HEIGHT)


def place_each(prior: SitePrior, points: Optional[np.ndarray], placement: Placement,
               labels: np.ndarray, count: int, skip: Sequence[int] = (),
               min_support: float = 15.0) -> Dict[int, Placement]:
    """
    Place each building of the placed prior by itself, near where the whole prior lies.

    By its own cells only, within the whole prior's error of where it lies (place), the
    rest of the site left out; kept only where it narrows that error. A building is
    rigid: where the drone has measured part of it, the rest of it lies as that part
    does. In Gazebo, with heights fitting worse, the whole prior was placed within
    1.04 m, and the unmeasured part of close_neighbours_prior's east neighbour, its
    margin grown by that, reached over the 2.4 m gap and closed every viewpoint of the
    house's east gutter, 4 of its 5 sections; its west half, next to the gap, had been
    measured. skip: the labels left out (the house to inspect).
    """
    out: Dict[int, Placement] = {}
    if not prior.has_heights or points is None or not len(points) or not placement.support:
        return out
    reach = (placement.error + 1.0) / prior.res
    for k in range(1, count + 1):
        mask = labels == k
        if k in skip or mask.sum() * prior.res ** 2 < min_support:
            continue
        near = np.isfinite(_highest_near(np.where(mask, 1.0, -np.inf), reach))
        alone = dataclasses.replace(prior, buildings=np.where(mask, prior.buildings, np.nan),
                                    other=np.where(near, prior.other, 1.0))
        pl = place(alone, points, placement, min_support=min_support)
        if pl is not placement and pl.support and pl.error < placement.error:
            out[k] = pl
    return out


# -- what the prior forbids ----------------------------------------------------------------

def target_mask(prior: SitePrior, lot: Sequence[Tuple[float, float]],
                near: Tuple[float, float], shift: Tuple[float, float] = (0.0, 0.0),
                around: Optional['Rectangle'] = None, grow: float = 1.0) -> np.ndarray:
    """
    Return the prior's cells of the house to inspect: one building, told apart by gaps.

    around, the measured building's outline: every prior building overlapping it, grown
    by grow metres. Otherwise the building with most cells over the
    owner's lot, or, with no lot, the one nearest near (the takeoff point, or the rough
    position), as discovery takes it (HouseTask._found).
    """
    if not prior.has_heights:
        return np.zeros((0, 0), dtype=bool)
    # All of a building, its low parts too (a porch roof, a low addition): a part left
    # out would keep a margin round the house's own gutters.
    labels, count = _label(np.nan_to_num(prior.buildings, nan=0.0) >= MIN_HEIGHT)
    if not count:
        return np.zeros(labels.shape, dtype=bool)
    cn, ce = prior.cell_centres()
    cn, ce = cn + shift[0], ce + shift[1]
    if around is not None:
        b = math.radians(around.bearing_deg)
        dn, de = cn - around.center[0], ce - around.center[1]
        u = dn * math.cos(b) + de * math.sin(b)
        v = -dn * math.sin(b) + de * math.cos(b)
        inside = ((np.abs(u) <= around.length / 2 + grow)
                  & (np.abs(v) <= around.width / 2 + grow))
        return np.isin(labels, np.unique(labels[inside & (labels > 0)]))
    best, key = 0, None
    for k in range(1, count + 1):
        cells = labels == k
        if (prior.buildings[cells] < MIN_BUILDING).all():
            continue                    # a shed, a carport: not a house
        on = sum(on_lot(lot, a, b) for a, b in zip(cn[cells], ce[cells])) if lot else 0
        score = (-on, float(np.hypot(cn[cells] - near[0], ce[cells] - near[1]).min()))
        if key is None or score < key:
            best, key = k, score
    if key is None:
        return np.zeros(labels.shape, dtype=bool)
    return labels == best


def measured_as_given(prior: SitePrior, placement: Placement, measured: 'HeightMap',
                      tolerance: float = 0.75) -> np.ndarray:
    """
    Return the prior's building cells the drone has measured standing as tall as it says.

    measured is a height map of what was seen, its heights above its ground_level; a
    prior cell is measured as given when the highest of the measured cells whose centres
    fall in it, where the prior now lies, is at least its height less tolerance (a
    roof's slope over the prior's error: 0.42 m on 40 deg over 0.5 m).
    """
    rows, cols = prior.buildings.shape
    i, j = np.nonzero(np.isfinite(measured.top))
    if not len(i):
        return np.zeros((rows, cols), dtype=bool)
    n = measured.origin[0] + (i + 0.5) * measured.res
    e = measured.origin[1] + (j + 0.5) * measured.res
    a = np.floor((n - prior.origin[0] - placement.shift[0]) / prior.res).astype(int)
    b = np.floor((e - prior.origin[1] - placement.shift[1]) / prior.res).astype(int)
    ok = (a >= 0) & (a < rows) & (b >= 0) & (b < cols)
    top = np.full((rows, cols), -np.inf)
    np.maximum.at(top, (a[ok], b[ok]), measured.top[i[ok], j[ok]] + measured.ground_level)
    built = np.nan_to_num(prior.buildings, nan=-np.inf)
    return np.isfinite(built) & (top >= built - tolerance)


def as_built(prior: SitePrior, placement: Placement, n: np.ndarray, e: np.ndarray,
             h: np.ndarray, above: float = 0.5) -> np.ndarray:
    """
    Return where heights h measured at (n, e) are of the prior's buildings.

    Where the prior now lies, within its error but no more than a cell of a building
    cell of it, none of its crowns or poles that near (_near_grids), and h no more than
    above metres over the highest of those cells. Lower is that building too: its walls and
    gutters, seen from the side; behind tree_front's garage, walls seen so, lower than
    its roof, and its edges, a quarter of a metre past where the prior lay, were taken
    for a bare crown (offline). Not further: with the error's metre, a tree in a 3 m gap
    between two buildings lay within it of both (Codex, PR 20). Higher is not either: a
    branch over a roof stands above it. above allows for the prior's error over a
    roof's slope: 0.42 m on 40 deg over half a metre. Whole pieces only
    (whole_pieces).
    """
    n, e, h = np.asarray(n, float), np.asarray(e, float), np.asarray(h, float)
    if not prior.has_heights or not n.size:
        return np.zeros(n.shape, dtype=bool)
    return _as_built_at(prior, placement.shift, _near_grids(prior, placement), n, e, h, above)


def heights_at(prior: SitePrior, placement: Placement, grid: np.ndarray, n: np.ndarray,
               e: np.ndarray) -> np.ndarray:
    """
    Return the heights of grid, on the prior's grid, at points (n, e), where the prior lies.

    nan where grid has none, or the point is off it.
    """
    n, e = np.asarray(n, float), np.asarray(e, float)
    rows, cols = grid.shape
    out = np.full(n.shape, np.nan)
    if not n.size:
        return out
    a = np.floor((n - prior.origin[0] - placement.shift[0]) / prior.res).astype(int)
    b = np.floor((e - prior.origin[1] - placement.shift[1]) / prior.res).astype(int)
    ok = (a >= 0) & (a < rows) & (b >= 0) & (b < cols)
    out[ok] = grid[a[ok], b[ok]]
    return out


def _near_grids(prior: SitePrior, placement: Placement) -> Tuple[np.ndarray, np.ndarray]:
    """
    Return, for as_built, the highest building near each prior cell and whether the rest is near.

    The rest near is what the measured cells may be instead of the building: a crown or a
    pole, PLAIN_SIGHT high or more, not standing on a building's cell higher than its
    roof. Lower is in plain sight, and left out of the prior's zones for that (zones): a
    hedge, a fence, a car or a bin by a neighbour's wall, 0.6 to 2.2 m high in the
    owner's lidar, made 63 of the 247 cells of that wall, seen from the side, the rest's
    (Gazebo, owner_home, 20261211-224437). On a building's cell and higher it is on the
    roof or over it (a chimney, a vent, a branch): what is measured there no higher than
    the roof is the roof. Two such cells 1.1 m over the neighbour's roof made 47 of the
    298 cells of that roof, seen in part, the rest's (20261211-231655).
    """
    reach = min(placement.error, prior.res) / prior.res
    built = _highest_near(np.nan_to_num(prior.buildings, nan=-np.inf), reach)
    rest = np.nan_to_num(prior.other, nan=-np.inf)
    roof = np.nan_to_num(prior.buildings, nan=np.inf)
    other = _highest_near(np.where((rest >= PLAIN_SIGHT) & (rest <= roof), 1.0, -np.inf),
                          reach)
    return built, np.isfinite(other)


def _as_built_at(prior: SitePrior, shift: Tuple[float, float],
                 grids: Tuple[np.ndarray, np.ndarray], n: np.ndarray, e: np.ndarray,
                 h: np.ndarray, above: float) -> np.ndarray:
    """as_built with the prior shifted by shift, its _near_grids given."""
    built, other = grids
    a = np.floor((n - prior.origin[0] - shift[0]) / prior.res).astype(int)
    b = np.floor((e - prior.origin[1] - shift[1]) / prior.res).astype(int)
    rows, cols = prior.buildings.shape
    ok = (a >= 0) & (a < rows) & (b >= 0) & (b < cols)
    top = np.full(n.shape, -np.inf)
    top[ok] = built[a[ok], b[ok]]
    near = np.zeros(n.shape, dtype=bool)
    near[ok] = other[a[ok], b[ok]]
    return ~near & (top >= MIN_HEIGHT) & (h <= top + above)


def _highest_near(grid: np.ndarray, cells: float) -> np.ndarray:
    """Return the highest of grid within so many cells of each cell (-inf: nothing)."""
    k = int(math.ceil(cells))
    out = grid.copy()
    rows, cols = grid.shape
    for di in range(-k, k + 1):
        for dj in range(-k, k + 1):
            if (di or dj) and math.hypot(di, dj) <= cells + 1e-9:
                src = grid[max(0, -di):rows - max(0, di), max(0, -dj):cols - max(0, dj)]
                dst = out[max(0, di):rows - max(0, -di), max(0, dj):cols - max(0, -dj)]
                np.maximum(dst, src, out=dst)
    return out


def whole_pieces(candidate: np.ndarray, agree: np.ndarray, share: float = 0.9) -> np.ndarray:
    """
    Return the candidate cells whose piece, 8-connected, agrees in share of its cells or more.

    A piece of what was measured is the prior's building as a whole, or not at all. Cell
    by cell, a tree missing from the prior and standing by a wall gave its branches next
    to the wall, lower than the roof and within the prior's error of it, the buildings'
    margin (Codex, PR 20); as a piece, most of its crown lies off the building, and it
    stays a crown. A piece of roof taken for a crown, or a wall seen from the side, lies
    on the building whole.
    """
    labels, count = _label(candidate)
    if not count:
        return np.zeros(candidate.shape, dtype=bool)
    every = np.bincount(labels.ravel(), minlength=count + 1)
    agreed = np.bincount(labels.ravel(), weights=(agree & candidate).ravel().astype(float),
                         minlength=count + 1)
    good = agreed >= share * every
    good[0] = False
    return good[labels]


def agreed_pieces(prior: SitePrior, placement: Placement, ij: np.ndarray,
                  origin: Tuple[float, float], res: float, h: np.ndarray,
                  share: float = 0.9, evidence: float = 0.5, tolerance: float = 0.75,
                  step: float = 0.25, above: float = 0.5,
                  confirmed: Optional[np.ndarray] = None) -> np.ndarray:
    """
    Return which measured cells are the prior's buildings, piece by piece.

    ij: the cells' (row, column) on a grid of res metres from origin (north, east); h:
    their heights above the takeoff point's ground, as the prior's are. A piece,
    8-connected, is the prior's building as a whole when share of its cells or more lie
    as built (as_built) where the prior now lies (whole_pieces); or, if it holds
    evidence square metres measured as the prior gives that building, at one shift of
    the prior within the placement's error, every step metres. A building is rigid: the
    prior may lie anywhere within its claim, and the piece on it as a whole. The owner's
    lidar outlines stop 0.5 to 0.9 m short of a roof's edge (sim/scene_check.py), and
    the drone had placed the prior 0.5 m off, within its claim of 1.25 m: of the
    neighbour's roof seen in part, the wall under its edge, seen from the side, lay more
    than a cell off the outline, 47% of the piece agreed, it stayed a bare crown, and its
    4.5 m closed the way home at high ring station 1 (Gazebo, owner_home,
    20261211-231655).

    The evidence is the positive support a piece taken for a crown needs before the
    prior makes it a building (Codex, PR 20): cells measured where the prior now lies,
    on its building's cells away from their edges (all eight neighbours the building's
    too), from tolerance below to above over the cell's height, as measured_as_given and
    as_built allow for a roof's slope. A tree missing from the prior and standing by a
    wall holds none, whatever shift puts the building under it: the edges are where the
    outline may be short, and a crown by a wall may stand there at the eaves' height. A
    wall seen from the side, with none of its roof seen, stays as it was.

    confirmed, one per cell if given: the cells a model was shown in a photo and said
    are part of a building (HouseTask._look). They are positive support as well, at any
    height, and a piece most of whose cells the model has called a building holds
    support whatever its size. A neighbour's wall and eave seen from the side, none of
    its roof among them, lay on the prior's building as a whole at a shift within the
    claim, and stayed a bare crown: its 4.5 m closed the way to a survey station and
    twice the way home (Gazebo, owner_home, 2026-12-11 to 13). Seen along it, such a
    wall comes in pieces of 0.2 to 0.8 m^2 (20261213-100843), each too small to hold
    evidence however much of it the model confirmed. What the model says narrows
    nothing by itself: the piece must still lie on the building as a whole.
    """
    ij = np.asarray(ij, dtype=int).reshape(-1, 2)
    h = np.asarray(h, dtype=float)
    if not prior.has_heights or not len(ij):
        return np.zeros(len(ij), dtype=bool)
    lo = ij.min(axis=0)
    grid = np.zeros(tuple(ij.max(axis=0) - lo + 1), dtype=bool)
    grid[tuple((ij - lo).T)] = True
    labels, count = _label(grid)
    lab = labels[tuple((ij - lo).T)]
    every = np.bincount(lab, minlength=count + 1)
    n = origin[0] + (ij[:, 0] + 0.5) * res
    e = origin[1] + (ij[:, 1] + 0.5) * res
    grids = _near_grids(prior, placement)

    def agreeing(shift: Tuple[float, float], sel: np.ndarray) -> np.ndarray:
        ok = _as_built_at(prior, shift, grids, n[sel], e[sel], h[sel], above)
        return np.bincount(lab[sel], weights=ok.astype(float), minlength=count + 1)

    everywhere = np.ones(len(ij), dtype=bool)
    good = agreeing(placement.shift, everywhere) >= share * every
    good[0] = False
    # Measured as the prior gives it, where it now lies, away from its buildings' edges.
    built = np.isfinite(prior.buildings)
    inner = built.copy()
    rows, cols = built.shape
    inner[0, :] = inner[-1, :] = inner[:, 0] = inner[:, -1] = False
    for di in (-1, 0, 1):
        for dj in (-1, 0, 1):
            inner[1:-1, 1:-1] &= built[1 + di:rows - 1 + di, 1 + dj:cols - 1 + dj]
    a = np.floor((n - prior.origin[0] - placement.shift[0]) / prior.res).astype(int)
    b = np.floor((e - prior.origin[1] - placement.shift[1]) / prior.res).astype(int)
    on = (a >= 0) & (a < rows) & (b >= 0) & (b < cols)
    top = np.full(len(ij), np.nan)
    top[on] = np.where(inner[a[on], b[on]], prior.buildings[a[on], b[on]], np.nan)
    roof = (h >= top - tolerance) & (h <= top + above)
    said = (np.zeros(len(ij), dtype=bool) if confirmed is None
            else np.asarray(confirmed, dtype=bool).reshape(-1))
    held = np.bincount(lab, weights=(roof | said).astype(float), minlength=count + 1) * res ** 2
    told = np.bincount(lab, weights=said.astype(float), minlength=count + 1)
    maybe = ~good & ((held >= evidence) | ((told > 0) & (2 * told >= every)))
    maybe[0] = False
    if maybe.any():
        sel = maybe[lab]
        k = int(math.floor(placement.error / step + 1e-9))
        for da in range(-k, k + 1):
            for db in range(-k, k + 1):
                if (da or db) and math.hypot(da, db) * step <= placement.error + 1e-9:
                    shift = (placement.shift[0] + da * step, placement.shift[1] + db * step)
                    good |= maybe & (agreeing(shift, sel) >= share * every)
    return good[lab]


def building_cells(prior: SitePrior, placement: Placement, measured: 'HeightMap'
                   ) -> np.ndarray:
    """Return the measured map's cells that are the prior's buildings, as tall (as_built)."""
    out = np.zeros(measured.top.shape, dtype=bool)
    i, j = np.nonzero(np.isfinite(measured.top))
    if not len(i):
        return out
    agree = as_built(prior, placement, measured.origin[0] + (i + 0.5) * measured.res,
                     measured.origin[1] + (j + 0.5) * measured.res,
                     measured.top[i, j] + measured.ground_level)
    out[i[agree], j[agree]] = True
    return out


def zones(prior: SitePrior, placement: Placement, target: Optional[np.ndarray],
          margin: float, tree_margin: float, seen: Optional[np.ndarray] = None,
          labels: Optional[np.ndarray] = None,
          each: Optional[Dict[int, Placement]] = None,
          column: Optional[Tuple[Tuple[float, float], float]] = None
          ) -> Tuple[HeightField, ...]:
    """
    Return the prior's no-fly zones where it now lies, the house to inspect left out.

    Each layer is shifted to placement.shift, and its margin grows by placement.error,
    which keeps the margin from it wherever it may lie: buildings keep margin, the rest
    tree_margin, as what the drone sees does. One margin, grown once: growing the
    grid by the error first, and then by the margin, would count a cell's width twice
    (HeightField.inflated reaches a cell's diagonal past its margin). A building placed
    by itself (each, by its labels: place_each) lies and grows as that says. Every zone
    is marked as the prior's (HeightField.prior): a leg along the path flown is not held
    to it.

    seen, the building cells measured as the prior gives them (measured_as_given), are
    left to the zones of what was seen, whose margins are measured: there the prior and
    the drone agree, and the prior's error added half a metre to a neighbour's margin
    across a 2.4 m gap, which kept the roof ring off close_neighbours' east eave
    (offline). The rest is kept wherever it is, seen or not: of a bare tree the depth
    cameras see only some branches, and between them the ground.

    column, the open column the operator confirmed clear ((north, east), radius): the
    cells in it where the prior now lies are left out. The operator's look stands for
    the column, as before takeoff (over_column), and a placement that moves a crown, or
    a car parked there when the data was taken, into it does not close it: the plan
    check then counts none of the prior inside it (Limits.column_radius).
    """
    if not prior.has_heights:
        return ()
    out = []

    def field(grid: np.ndarray, name: str, keep: float, at: Placement,
              low: float = MIN_HEIGHT) -> None:
        i, j = np.nonzero(np.nan_to_num(grid, nan=-1.0) >= low)
        if not len(i):
            return
        cells = {(int(a), int(b)): float(grid[a, b]) for a, b in zip(i, j)}
        origin = (prior.origin[0] + at.shift[0], prior.origin[1] + at.shift[1])
        if column is not None:
            inside = HeightField(origin, prior.res, cells).part_near(*column)
            for c in (inside.cells if inside is not None else ()):
                del cells[c]
            if not cells:
                return
        out.append(HeightField(origin, prior.res, cells, name, keep + at.error, prior=True))

    built = np.array(prior.buildings, dtype=float)
    for drop in (target, seen):
        if drop is not None and drop.shape == built.shape:
            built[drop] = np.nan
    if each and labels is not None and labels.shape == built.shape:
        for k, at in sorted(each.items()):
            field(np.where(labels == k, built, np.nan), PRIOR_BUILDINGS, margin, at)
        built[np.isin(labels, list(each))] = np.nan
    field(built, PRIOR_BUILDINGS, margin, placement)
    field(np.array(prior.other, dtype=float), PRIOR_OTHER, tree_margin, placement, PLAIN_SIGHT)
    return tuple(out)


def over_column(prior: SitePrior, at: Tuple[float, float], radius: float,
                above: float) -> Optional[str]:
    """
    Return what the prior shows standing over the open column, if anything; else None.

    Where the prior shows it, at least `above` high. The operator looks at the column
    and confirms it clear before takeoff: the prior is a check on that look (a crown
    high over a slope is easy to miss), not a reason to doubt it wherever the prior may
    lie, nor about what stands in plain sight lower down and may have moved since (a
    car on a driveway). Its zones still keep their margins, as far off as it may be.
    """
    if not prior.has_heights:
        return None
    cn, ce = prior.cell_centres()
    near = np.hypot(cn - at[0], ce - at[1]) <= radius + prior.res / 2
    for grid, what in ((prior.buildings, 'a building'), (prior.other, 'a tree or a pole')):
        tall = near & (np.nan_to_num(grid, nan=0.0) >= above)
        if tall.any():
            return (f'the site prior shows {what} up to {float(np.nanmax(grid[tall])):.1f} m '
                    f'within {radius:g} m of the takeoff point')
    return None

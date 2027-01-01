# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
The keeper's ways down against geometry of the test's own, in random worlds.

docs/designs/sudden-battery-drop.md, AC17 and AC20. A world is a handful of boxes: some
the drone holds as zones with a margin, some it has only seen. The test looks at it with
rays of its own, straight ones from above and from the four sides, some left out, and
fills the voxel map with what they cross and hit. What a way may do is then judged on
the boxes and on the points those rays hit, with none of the keeper's code; and where the
keeper says its search was whole, a search of the test's own looks for a sooner way.
"""

import dataclasses
import itertools
import math
import random
import threading
import time
from typing import List, Optional, Sequence, Tuple

import numpy as np
import pytest

from wukong_flight.mission import Mission, VehicleState
from wukong_flight.skills import HeightField, Hover, Limits, ReturnHome, Takeoff
from wukong_flight.way_down import (Ask, Board, COLUMN, Record, RETURN, seconds_down, STOP,
                                    WAY)
from wukong_mission.keeper import Keeper, KeeperConfig
from wukong_mission.way_search import SearchConfig, Space, View
from wukong_perception.voxels import Column, FREE, VoxelConfig, VoxelMap

RES = 0.25
CFG = VoxelConfig(size=48.0, floor=-1.0, top=20.0)
PATIENT = dataclasses.replace(SearchConfig(), seconds=5.0)    # the search's rules, not its time
SPEED, PAUSE = 3.0, 2.0


@dataclasses.dataclass
class Block:
    """A box: north and east extents, bottom and top; margin None: only seen, no zone."""

    n0: float
    n1: float
    e0: float
    e1: float
    z0: float
    z1: float
    margin: Optional[float]

    def level(self, p: np.ndarray) -> np.ndarray:
        """Return the level distance of points (..., 2) or more from the footprint."""
        dn = np.maximum(np.maximum(self.n0 - p[..., 0], p[..., 0] - self.n1), 0.0)
        de = np.maximum(np.maximum(self.e0 - p[..., 1], p[..., 1] - self.e1), 0.0)
        return np.hypot(dn, de)

    def zone(self, p: np.ndarray, h: float) -> np.ndarray:
        """Return the distance as a zone counts it: it stands on the ground."""
        return np.maximum(self.level(p), max(0.0, h - self.z1))

    def solid(self, p: np.ndarray, h: float) -> np.ndarray:
        """Return the distance in three dimensions."""
        dz = max(0.0, self.z0 - h, h - self.z1)
        return np.hypot(self.level(p), dz)


class World:
    """Boxes, what was seen of them, and the keeper's view of it all."""

    def __init__(self, blocks: Sequence[Block], rng: random.Random, blind: int = 0,
                 record: Record = Record(), flown: Sequence[tuple] = ()) -> None:
        self.blocks = list(blocks)
        self.voxels = VoxelMap((0.0, 0.0), CFG)
        self.record = record
        n, _, nz = self.voxels.shape
        solid = np.zeros(self.voxels.shape, bool)
        k0 = int(round(-CFG.floor / RES))
        solid[:, :, :k0] = True                                  # the ground
        for b in self.blocks:
            i, j = (slice(int(round((v0 + 24) / RES)), int(round((v1 + 24) / RES)))
                    for v0, v1 in ((b.n0, b.n1), (b.e0, b.e1)))
            solid[i, j, k0 + int(round(b.z0 / RES)):k0 + int(round(b.z1 / RES))] = True
        looked = np.ones((n, n), bool)       # the rays from above that were cast
        for _ in range(blind):
            c = np.array([rng.uniform(-16, 16), rng.uniform(-16, 16)])
            r = rng.uniform(0.5, 3.0)
            x = (np.arange(n) + 0.5) * RES - 24
            looked &= np.hypot(x[:, None] - c[0], x[None, :] - c[1]) > r
        free, hit = np.zeros_like(solid), np.zeros_like(solid)
        for axis, back in ((2, True), (0, False), (0, True), (1, False), (1, True)):
            s = np.moveaxis(solid, axis, 2)
            s = s[:, :, ::-1] if back else s
            crossed = ~np.logical_or.accumulate(s, axis=2)
            struck = s & np.concatenate([np.ones((*s.shape[:2], 1), bool),
                                         crossed[:, :, :-1]], axis=2)
            if axis == 2:
                crossed, struck = crossed & looked[:, :, None], struck & looked[:, :, None]
            else:
                # From the sides, not where nobody looked from above either: a blind
                # spot stays one at every height.
                out = np.moveaxis(np.broadcast_to(looked[:, :, None], solid.shape), axis, 2)
                out = out[:, :, ::-1] if back else out
                crossed, struck = crossed & out, struck & out
            crossed, struck = ((m[:, :, ::-1] if back else m) for m in (crossed, struck))
            free |= np.moveaxis(crossed, 2, axis)
            hit |= np.moveaxis(struck, 2, axis)
        self.voxels.frees[free & ~hit] = 1
        self.voxels.hits[hit] = 1
        ijk = np.argwhere(hit)
        self.hits = self.voxels.origin + (ijk + 0.5) * RES
        self.hits = self.hits[self.hits[:, 2] > 0.5]
        zones = []
        for b in self.blocks:
            if b.margin is not None:
                cells = {(i, j): b.z1 for i in range(int(b.n0 * 2), int(b.n1 * 2))
                         for j in range(int(b.e0 * 2), int(b.e1 * 2))}
                zones.append(HeightField((0.0, 0.0), 0.5, cells, 'box', b.margin))
        self.limits = Limits(max_altitude=16.0, no_fly=tuple(zones))
        self.view = View(self.voxels, self.limits, (0.0, 0.0), 0.0, list(flown))

    def space(self, start: Sequence[float], cfg: SearchConfig = PATIENT) -> Space:
        """Return the keeper's search from start."""
        return Space(self.view, start, self.record, cfg)

    # -- the test's own judgement --------------------------------------------------------

    def spare(self, p: np.ndarray, h: float, seen: float = 3.0) -> np.ndarray:
        """Return the room points (N, 2) have at h: to the zones' margins and 1 m, the hits' 3."""
        room = np.full(len(p), np.inf)
        for b in self.blocks:
            if b.margin is not None:
                room = np.minimum(room, b.zone(p, h) - b.margin - 1.0)
        near = self.hits[np.abs(self.hits[:, 2] - h) < seen + 0.2]
        if len(near):
            for k in range(0, len(p), 200):
                d = np.linalg.norm(np.concatenate(
                    [p[k:k + 200, None, :] - near[None, :, :2],
                     np.broadcast_to(h - near[None, :, 2:], (len(p[k:k + 200]), len(near), 1))],
                    axis=2), axis=2)
                room[k:k + 200] = np.minimum(room[k:k + 200], d.min(axis=1) - seen)
        return room

    def body_free(self, a: Sequence[float], b: Sequence[float], h: float) -> bool:
        """Return whether all of the body, a leg's length along, lies in what was seen free."""
        a, b = np.asarray(a[:2], float), np.asarray(b[:2], float)
        length = float(np.linalg.norm(b - a))
        u = (b - a) / max(length, 1e-9)
        t = np.arange(0.0, length + 0.2, 0.2).clip(0, length)
        r = np.array([0.0, 0.5, 0.95, 1.4])
        q = np.linspace(0, 2 * math.pi, 16, endpoint=False)
        ring = np.array([(x * math.cos(y), x * math.sin(y)) for x in r for y in q])
        pts = (a + t[:, None] * u)[:, None, :] + ring[None, :, :]
        # Not what lies behind the start, nor beside it: the map is told voxel by voxel.
        ahead = (pts - a) @ u >= 0.13
        pts = pts[ahead]
        for z in (-0.7, 0.0, 0.7):
            s = self.voxels.states(np.column_stack([pts, np.full(len(pts), h + z)]))
            if not np.all(s == FREE):
                return False
        return True

    def column_free(self, p: Sequence[float], h: float) -> bool:
        """Return whether the column under p at h was seen free, 1 m round, down to 0.5 m."""
        q = np.linspace(0, 2 * math.pi, 12, endpoint=False)
        ring = np.array([(x * math.cos(y), x * math.sin(y)) for x in (0.0, 0.5, 0.95) for y in q])
        z = np.arange(0.55, h, 0.2)
        pts = np.array(p[:2]) + ring
        all3 = np.concatenate([np.column_stack([pts, np.full(len(pts), v)]) for v in z])
        return bool(np.all(self.voxels.states(all3) == FREE))

    def column_room(self, p: Sequence[float], h: float) -> float:
        """Return the least room the column under p keeps, from h down to 1.5 m, and 0.5 m."""
        pt = np.array([p[:2]], float)
        room = min((float((b.zone(pt, 1.5) - b.margin - 1.0)[0]) for b in self.blocks
                    if b.margin is not None), default=math.inf)
        at = self.hits
        dz = np.maximum(at[:, 2] - h, 0.0)
        near = dz < 3.2
        if near.any():
            d = np.hypot(np.hypot(at[near, 0] - p[0], at[near, 1] - p[1]), dz[near])
            room = min(room, float(d.min()) - 3.0)
        return room


def line(a: Sequence[float], b: Sequence[float], step: float = 0.05) -> np.ndarray:
    """Return points (N, 2) along a -> b."""
    n = max(1, int(math.ceil(math.dist(a[:2], b[:2]) / step)))
    return np.array([[a[k] + (b[k] - a[k]) * i / n for k in (0, 1)] for i in range(n + 1)])


def depths(record: Record, p: Sequence[float]) -> List[float]:
    """Return how far inside each thing closed p is, reckoned here from its figures (4.3)."""
    out = [min(2.0 - math.hypot(p[0] - c.north, p[1] - c.east), c.below - 0.1 - p[2])
           for c in record.columns]
    for s in record.stretches:
        u = np.subtract(s.end, s.start) / math.dist(s.start, s.end)
        ahead = float(np.subtract(p[:3], s.at) @ u)
        w = np.subtract(p[:3], s.start)
        off = float(np.linalg.norm(w - (w @ u) * u))
        out.append(min(ahead - 0.1, float(np.subtract(s.end, s.at) @ u) + 2.0 - ahead,
                       2.0 - off))
    return out


def in_record(record: Record, p: Sequence[float]) -> bool:
    """Return whether p lies in what the record closes."""
    return any(d > 0.02 for d in depths(record, p))


def against(record: Record, path: Sequence[Sequence[float]]) -> bool:
    """Return whether a move enters what is closed, or goes deeper into it than it began."""
    if not record.columns and not record.stretches:
        return False
    deep = np.array([depths(record, p) for p in path])
    first = np.maximum(deep[0] + 0.1, 0.0) * (deep[0] > 0.0)
    return bool(np.any(deep.max(axis=0) > first + 0.02))


def wrong_with(world: World, way, start: Sequence[float]) -> List[str]:
    """Return what of the six rules a way breaks, by the test's own geometry."""
    out = []
    pts = [tuple(start), *way.legs]
    h = start[2]
    if any(abs(p[2] - h) > 1e-9 for p in way.legs) or tuple(way.start) != tuple(start):
        out.append('not level from the start')
    for i, (a, b) in enumerate(zip(pts, pts[1:])):
        along = line(a, b)
        if i == 0 and way.away:
            out += wrong_away(world, along, h)
        elif float(world.spare(along, h).min()) < -0.02:
            out.append(f'leg {i + 1} is not in open space')
        if not world.body_free(a, b, h):
            out.append(f'leg {i + 1} was not all seen free')
        if against(world.record, [(*p, h) for p in along]):
            out.append(f'leg {i + 1} goes into what is closed')
    end = pts[-1]
    if world.column_room(end, h) < -0.02:
        out.append('the column is not in open space')
    if not world.column_free(end, h):
        out.append('the column was not all seen free')
    if against(world.record, [(end[0], end[1], z) for z in np.arange(h, 0.0, -0.1)]):
        out.append('the column goes into what is closed')
    if math.hypot(end[0] - start[0], end[1] - start[1]) > 12.0 + 8.0:
        out.append('the place is too far')
    t = sum(math.dist(a, b) / SPEED + PAUSE for a, b in zip(pts, pts[1:])) + seconds_down(h)
    if abs(t - way.seconds) > 1e-6:
        out.append('its seconds are not its own')
    return out


def wrong_away(world: World, along: np.ndarray, h: float) -> List[str]:
    """Return what the first leg breaks of rule 2: nearer than the start, or than it may."""
    out = []
    for b in world.blocks:
        if b.margin is None:
            continue
        d, m = b.zone(along, h), b.margin + 1.0
        if d[0] <= m:
            if float(d.min()) < d[0] - m / 8 - 0.02:
                out.append('the first leg goes nearer a zone it began in the margin of')
        elif float(d.min()) < m - 0.02:
            out.append('the first leg enters the margin of another zone')
    near = world.hits[np.linalg.norm(world.hits - np.array([*along[0], h]), axis=1) < 13.0]
    if len(near):
        p = np.column_stack([along[::3], np.full(len(along[::3]), h)])
        d = np.linalg.norm(p[:, None, :] - near[None, :, :], axis=2)
        # 0.25 m more: the keeper measures to the voxel, the test to its middle.
        if np.any(d < np.minimum(d[0], 3.0) - 3.0 / 8 - 0.25):
            out.append('the first leg goes nearer something seen than it may')
    if float(world.spare(along[-1:], h)[0]) < -0.02:
        out.append('the first leg does not end in open space')
    return out


# -- a search of the test's own --------------------------------------------------------------

class Search:
    """Every way on grids of the test's own, each a little inside the rules."""

    SLACK = 0.25          # m more than the rules ask: voxels, and lines read off a grid

    def __init__(self, world: World, start: Sequence[float], at: Sequence[float]) -> None:
        self.w, self.start, self.at, self.h = world, start, at, start[2]
        self.x = np.arange(-17.0, 17.01, 0.25)
        n = len(self.x)
        g = np.stack(np.meshgrid(self.x, self.x, indexing='ij'), axis=-1).reshape(-1, 2)
        pts = g + np.array(at[:2])
        room = np.full(len(pts), np.inf)
        for b in world.blocks:
            if b.margin is not None:
                room = np.minimum(room, b.zone(pts, self.h) - b.margin - 1.0)
            # Its whole box, seen or not: only fewer ways.
            room = np.minimum(room, b.solid(pts, self.h) - 3.0)
        ok = room >= self.SLACK
        free = np.ones(len(pts), bool)
        for z in (-0.74, -0.5, -0.25, 0.0, 0.25, 0.5, 0.74):
            free &= world.voxels.states(np.column_stack([pts, np.full(len(pts), self.h + z)])
                                        ) == FREE
        free = free.reshape(n, n)
        r = int(math.ceil((1.5 + self.SLACK) / 0.25))
        body = np.ones((n, n), bool)
        body[:r], body[-r:], body[:, :r], body[:, -r:] = False, False, False, False
        for di, dj in itertools.product(range(-r, r + 1), repeat=2):
            if math.hypot(di, dj) <= r:
                body[r:n - r, r:n - r] &= free[r + di:n - r + di, r + dj:n - r + dj]
        ok = ok.reshape(n, n) & body
        if world.record.columns or world.record.stretches:
            shut = np.array([in_record(world.record, (*p, self.h)) for p in pts]).reshape(n, n)
            for di, dj in itertools.product((-1, 0, 1), repeat=2):
                ok &= ~np.roll(np.roll(shut, di, 0), dj, 1)
        self.ok, self.n = ok, n

    def clear(self, a: np.ndarray, b: np.ndarray) -> np.ndarray:
        """Return which of the lines a[i] -> b[i] keep to the cells that are all right."""
        out = np.ones(len(a), bool)
        t = np.linspace(0.0, 1.0, 1 + int(math.ceil(
            np.linalg.norm(b - a, axis=1).max(initial=0.0) / 0.2)))
        for s in t:
            q = (a + (b - a) * s - np.array(self.at[:2]) + 17.0) / 0.25
            k = np.clip(np.round(q).astype(int), 0, self.n - 1)
            out &= self.ok[k[:, 0], k[:, 1]]
        return out

    def soonest(self, places: np.ndarray, below: float) -> float:
        """Return the fewest seconds of level flight to any of places, if under below."""
        at = np.array(self.at[:2])
        best = below
        d = np.hypot(*(places - at).T)
        places = places[d / SPEED + PAUSE < best]
        if not len(places):
            return best
        ones = np.repeat(at[None, :], len(places), axis=0)
        direct = self.clear(ones, places)
        for p in places[direct]:
            best = min(best, math.dist(at, p) / SPEED + PAUSE)
        # One turn, anywhere on a 0.5 m grid.
        half = np.arange(-16.0, 16.01, 0.5)
        via = np.stack(np.meshgrid(half, half, indexing='ij'), axis=-1).reshape(-1, 2) + at
        via = via[self.clear(np.repeat(at[None, :], len(via), axis=0), via)]
        for p in places[~direct]:
            t = (np.hypot(*(via - at).T) + np.hypot(*(via - p).T)) / SPEED + 2 * PAUSE
            go = via[t < best]
            if len(go):
                seen = self.clear(go, np.repeat(p[None, :], len(go), axis=0))
                best = min(best, float(t[t < best][seen].min(initial=math.inf)))
        # Any number of turns, at the points of a 2 m grid.
        two = np.arange(-16.0, 16.01, 2.0)
        g = np.stack(np.meshgrid(two, two, indexing='ij'), axis=-1).reshape(-1, 2) + at
        g = np.concatenate([at[None, :], g, places])
        i, j = np.triu_indices(len(g), 1)
        near = np.hypot(*(g[i] - g[j]).T) / SPEED + PAUSE < best
        i, j = i[near], j[near]
        can = self.clear(g[i], g[j])
        cost = np.full((len(g), len(g)), np.inf)
        t = np.hypot(*(g[i] - g[j]).T) / SPEED + PAUSE
        cost[i[can], j[can]] = cost[j[can], i[can]] = t[can]
        far = np.full(len(g), np.inf)
        far[0] = 0.0
        for _ in range(8):
            far = np.minimum(far, (far[:, None] + cost).min(axis=0))
        return min(best, float(far[-len(places):].min()))


# -- random worlds ---------------------------------------------------------------------------

def half(v: float) -> float:
    """Round to the zones' cells, so that a box is just its cells."""
    return round(v * 2) / 2


def random_block(rng: random.Random, reach: float = 14.0) -> Block:
    """Return a wall, a crown on a trunk nobody saw under, or a thing only seen."""
    n, e = rng.uniform(-reach, reach), rng.uniform(-reach, reach)
    a, b = rng.uniform(0.5, 7.0), rng.uniform(0.5, 7.0)
    z1 = half(rng.uniform(1.0, 12.0))
    z0 = half(rng.uniform(0.0, z1 - 0.5)) if rng.random() < 0.3 else 0.0
    margin = rng.choice([2.0, 2.0, 3.0, 4.5, None, None])
    return Block(half(n - a / 2), half(n + a / 2) + 0.5, half(e - b / 2), half(e + b / 2) + 0.5,
                 z0, z1, margin)


def random_record(rng: random.Random, start: Sequence[float]) -> Record:
    """Return a record as failures near start would leave it, start in or over an edge or not."""
    rec = Record()
    h = start[2]
    for _ in range(rng.choice([0, 0, 1, 2])):
        q, r = rng.uniform(0, 2 * math.pi), rng.choice([0.0, 1.9, 2.1, 5.0])
        p = (start[0] + r * math.cos(q), start[1] + r * math.sin(q))
        if rng.random() < 0.5:
            rec = rec.close_column(p, h + rng.choice([0.0, 0.0, -2.0, 0.15]))
        else:
            w, back = rng.uniform(0, 2 * math.pi), rng.uniform(1.0, 6.0)
            u = (math.cos(w), math.sin(w))
            a = (p[0] - back * u[0], p[1] - back * u[1], h)
            b = (p[0] + 5.0 * u[0], p[1] + 5.0 * u[1], h)
            rec = rec.close_stretch(a, b, (*p, h))
    return rec


def random_world(seed: int, kind: str = '') -> Tuple[World, Tuple[float, float, float]]:
    """
    Return a world and a start where a drone could stand.

    Kind 'hard': no ground right below, walls about. 'behind': the ground there is, is
    behind a wall. 'none': no ground within reach but what stands in the way of itself.
    """
    rng = random.Random(seed)
    for _ in range(100):
        blocks = [random_block(rng) for _ in range(rng.choice([1, 2, 3, 4, 6, 8]))]
        start = (rng.uniform(-4, 4), rng.uniform(-4, 4), rng.choice([2.5, 4.0, 6.0, 9.0, 13.0]))
        if kind in ('behind', 'none'):
            n, e, _ = start
            edge, wide = rng.uniform(2.5, 4.5), rng.uniform(2.0, 4.5)
            far = 13.0 if kind == 'behind' else rng.uniform(9.0, 13.0)
            on = edge if kind == 'behind' else rng.uniform(8.0, 13.0)
            blocks = [Block(half(n - far), half(n + on), half(e - far), half(e + far), 0.0,
                            rng.choice([1.0, 1.5]), rng.choice([1.5, 2.0])),
                      Block(half(n + edge), half(n + edge) + 0.5, half(e - wide),
                            half(e + rng.uniform(2.0, 4.5)), 0.0, 14.0, rng.choice([1.5, None]))]
            start = (n, e, rng.choice([6.0, 9.0]))
        if kind == 'hard':
            # Over something low and wide, with walls about: the ground is some way off.
            a, b = rng.uniform(4.0, 11.0), rng.uniform(4.0, 11.0)
            blocks = [Block(half(start[0] - a), half(start[0] + rng.uniform(3.0, 11.0)),
                            half(start[1] - b), half(start[1] + rng.uniform(3.0, 11.0)), 0.0,
                            rng.choice([1.0, 1.5]), rng.choice([2.0, None]))]
            blocks += [dataclasses.replace(random_block(rng), z0=0.0, z1=14.0)
                       for _ in range(rng.choice([1, 2, 3, 4]))]
            start = (*start[:2], rng.choice([6.0, 9.0]))
        p = np.array([start[:2]])
        if min(float(b.solid(p, start[2])[0]) for b in blocks) < 0.8:
            continue
        world = World(blocks, rng, blind=rng.choice([0, 0, 1, 3, 6]),
                      record=random_record(rng, start),
                      flown=[(rng.uniform(-9, 9), rng.uniform(-9, 9), 5.0) for _ in range(3)])
        return world, start
    raise AssertionError(f'no world for seed {seed}')


PARTS = 10


@pytest.mark.parametrize('part', range(PARTS))
def test_soonest_way_is_good_and_none_sooner_is_left_out(part: int) -> None:
    """AC17, a tenth of the 500 worlds a run: see count_soonest for what they hold."""
    seen = {}
    for seed in range(part * 50, part * 50 + 50):
        for k in one_world(seed):
            seen[k] = seen.get(k, 0) + 1
    print(seen)
    COUNTS[part] = seen


COUNTS: dict = {}


def one_world(seed: int) -> List[str]:
    """Hold the keeper's list in one random world to AC17; return what the world held."""
    kind = {2: 'behind', 7: 'none'}.get(seed % 10, 'hard' if seed % 10 in (3, 4, 5, 8, 9) else '')
    world, start = random_world(seed, kind)
    space = world.space(start)
    numbers = itertools.count()
    # Every tenth search is cut short: its clock has gone on a tenth each time it is read.
    clock = itertools.count(0.0, 0.1) if seed % 10 == 5 else None
    ways, whole = space.ways(1, 0.0, lambda: next(numbers), **(
        {'clock': lambda: next(clock), 'seconds': 0.3 + seed % 7 / 5} if clock else {}))
    for w in ways:
        assert not wrong_with(world, w, start), (seed, w, wrong_with(world, w, start))
    assert [w.seconds for w in ways] == sorted(w.seconds for w in ways), seed
    kinds = [] if whole else ['not complete']
    is_open = float(world.spare(np.array([start[:2]]), start[2])[0])
    at, spent = start, 0.0
    if any(w.away for w in ways) or is_open < -0.02:
        end = space.away()
        if end is None:
            return kinds + ['no first leg']
        kinds.append('first leg away')
        at, spent = end, math.dist(start, end) / SPEED + PAUSE
        if any(len(w.legs) == 1 for w in ways):
            kinds.append("the column at the first leg's end")
    elif is_open < 0.25:
        return kinds + ['on the edge of open space']
    down = seconds_down(start[2])
    best = min((w.seconds for w in ways), default=math.inf) - down
    if ways:
        kinds.append({0: 'right below', 1: 'one leg'}.get(len(ways[0].legs) - bool(ways[0].away),
                                                          'round something'))
    else:
        kinds.append('no way')
    # The places the keeper may come down at, the ones the test finds good by itself.
    grid = np.array([(start[0] + 2.0 * i, start[1] + 2.0 * j) for i in range(-6, 7)
                     for j in range(-6, 7)] + [(0.0, 0.0)] + [p[:2] for p in world.view.flown])
    grid = grid[np.hypot(*(grid - np.array(start[:2])).T) <= 12.0]
    d = np.hypot(*(grid - np.array(at[:2])).T)
    grid = grid[spent + d / SPEED + PAUSE < best - 1.0]
    h = start[2]

    def good(p: Sequence[float]) -> bool:
        ring = [(p[0] + 0.3 * math.cos(q), p[1] + 0.3 * math.sin(q))
                for q in np.linspace(0, 2 * math.pi, 8, endpoint=False)]
        return (world.column_room(p, h) >= 0.25
                and all(world.column_free(x, h) for x in [p, *ring])
                and not any(in_record(world.record, (x[0], x[1], z)) for x in [p, *ring]
                            for z in np.arange(0.0, h, 0.2)))
    if good(at):
        assert ways and abs(best - spent) < 1e-6, (seed, 'the place right below was left out')
    if whole and len(grid):
        places = np.array([p for p in grid if good(p)])
        if len(places):
            own = Search(world, start, at).soonest(places, best - spent - 1.0)
            assert spent + own >= best - 1.0 - 1e-6, (seed, best, spent + own)
            kinds.append('searched')
    return kinds


@pytest.mark.parametrize('seed', [337, 2492])
def test_soonest_way_round_where_the_grid_once_missed_it(seed: int) -> None:
    """
    Two worlds in which the list was called complete without a way the test found.

    The first leg of the grid's path was refused, and the path given up: read off between
    the grid's nodes the room was too much at the edge, and by a corner of what is closed.
    """
    assert {'round something', 'searched'} <= set(one_world(seed))


def test_soonest_counts() -> None:
    """The 500 worlds hold enough of each kind (run after the ten parts above)."""
    if len(COUNTS) < PARTS:
        pytest.skip('the parts ran in other processes: each printed its counts')
    total = {}
    for c in COUNTS.values():
        for k, v in c.items():
            total[k] = total.get(k, 0) + v
    print(total)
    for kind, least in (('right below', 60), ('one leg', 60), ('round something', 30),
                        ('first leg away', 60), ("the column at the first leg's end", 20),
                        ('no way', 30), ('not complete', 20), ('searched', 40)):
        assert total.get(kind, 0) >= least, (kind, total)


def test_soonest_says_when_its_time_ran_out() -> None:
    """A search stopped by its clock is not complete, and what it gives is still good."""
    cut = 0
    for seed in range(60):
        world, start = random_world(seed, 'hard' if seed % 2 else '')
        ticks = itertools.count()
        whole = world.space(start).ways(1, 0.0, lambda: 0)[1]
        ways, short = world.space(start, SearchConfig()).ways(
            1, 0.0, lambda: 0, clock=lambda: 0.1 * next(ticks))
        assert whole
        for w in ways:
            assert not wrong_with(world, w, start), (seed, w)
        cut += not short
    assert cut >= 12, cut


# -- away first, and no gap (AC20) -------------------------------------------------------------

@pytest.mark.parametrize('part', range(5))
def test_away_leg_goes_no_nearer_than_it_may(part: int) -> None:
    """From starts inside a widened margin, or by a thing only seen: rule 2 holds, 60 a part."""
    count = {'starts': 0, 'in a margin': 0, 'by a thing only seen': 0, 'a leg away': 0,
             'none': 0, 'a second leg': 0}
    for seed in range(20000 + 1000 * part, 21000 + 1000 * part):
        if count['starts'] >= 60 and count['by a thing only seen'] >= 15:
            break
        world, start = random_world(seed)
        p = np.array([start[:2]])
        zone = min((float(b.zone(p, start[2])[0]) - b.margin - 1.0 for b in world.blocks
                    if b.margin is not None), default=math.inf)
        seen = min((float(b.solid(p, start[2])[0]) for b in world.blocks if b.margin is None),
                   default=math.inf)
        if zone >= -0.02 and seen >= 2.9:
            continue
        count['starts'] += 1
        count['in a margin'] += zone < -0.02
        count['by a thing only seen'] += seen < 2.9
        ways, _ = world.space(start).ways(1, 0.0, lambda: 0)
        end = world.space(start).away()
        count['none' if end is None else 'a leg away'] += 1
        if end is not None:
            wrong = wrong_away(world, line(start, end), start[2])
            assert not wrong, (seed, wrong)
            assert math.dist(start, end) <= 8.0 + 1e-6, seed
        for w in ways:
            assert w.away and w.legs[0] == end, (seed, w)
            assert not wrong_with(world, w, start), (seed, w, wrong_with(world, w, start))
            count['a second leg'] += len(w.legs) > 1
    print(count)
    assert count['starts'] >= 60 and count['in a margin'] >= 30, count
    assert count['by a thing only seen'] >= 15 and count['a leg away'] >= 40, count
    assert count['a second leg'] >= 8, count


def test_away_from_a_wall_beside_with_another_across() -> None:
    """A wall 2.1 m to one side, another 7.9 m to the other: 1 m towards the far one is good."""
    world = World([Block(-10.0, 10.0, -6.0, -2.0, 0.0, 6.0, 2.0),
                   Block(-10.0, 10.0, 8.0, 12.0, 0.0, 6.0, 2.0)], random.Random(0))
    start = (0.0, 0.1, 4.0)
    space = world.space(start)
    assert not space.is_open(np.array([start[:2]]))[0]
    leg = line(start, (0.0, 1.1))
    assert space.no_nearer(leg).all() and space.is_open(leg[-1:])[0]
    assert not wrong_away(world, leg, 4.0)
    end = space.away()
    assert end is not None and math.dist(start, end) <= 1.0 + 1e-6, end


def test_away_from_one_thing_seen_not_past_another() -> None:
    """1.6 m from one box only seen, 2.9 m from another: no leg by the second at 2.1 m."""
    world = World([Block(-2.0, 2.0, -4.0, -2.0, 0.0, 6.0, None),
                   Block(2.0, 4.0, 1.75, 3.75, 0.0, 6.0, None)], random.Random(0))
    first, second = world.blocks
    start = (0.0, -0.4, 4.0)
    at = np.array([start[:2]])
    assert float(first.solid(at, 4.0)[0]) == pytest.approx(1.6)
    assert float(second.solid(at, 4.0)[0]) == pytest.approx(2.9, abs=0.05)
    space = world.space(start)
    past = line(start, (-0.3, 6.0))
    assert float(second.solid(past, 4.0).min()) == pytest.approx(2.1, abs=0.02)
    assert not space.no_nearer(past).all()
    wide = line(start, (-2.0, 3.0))                 # away from both: nothing against it
    assert float(second.solid(wide, 4.0).min()) > 2.9 - 0.375
    assert space.no_nearer(wide).all()
    end = space.away()
    assert end is not None and not wrong_away(world, line(start, end), 4.0), end


def gap_world(rng: random.Random, gap: float, kinds: Sequence[Optional[float]]
              ) -> Tuple[World, Tuple[float, float, float], float]:
    """Return a world whose only ground lies beyond a gap in a wall, a start, and the wall."""
    at = half(rng.uniform(3.5, 6.0))                     # the wall's near face
    left = half(rng.uniform(-3.0, 0.0))
    low = Block(-20.0, at, -20.0, 20.0, 0.0, 1.0, None)  # nothing to come down on before it
    walls = [Block(at, at + 1.0, -20.0, left, 0.0, 10.0, kinds[0]),
             Block(at, at + 1.0, left + gap, 20.0, 0.0, 10.0, kinds[1])]
    return World([low, *walls], rng), (0.0, half(left + gap / 2), 6.0), at


def test_gap_too_narrow_is_not_passed() -> None:
    """150 walls with a gap of 3 to 5.9 m, both sides zones, only seen, or one of each."""
    count = {'zones': 0, 'seen': 0, 'one of each': 0}
    for seed in range(156):
        rng = random.Random(seed)
        kinds, name = [((2.0, 2.0), 'zones'), ((None, None), 'seen'),
                       ((2.0, None), 'one of each')][seed % 3]
        gap = round(rng.uniform(3.0, 5.9) * 4) / 4        # the voxels' own size
        if kinds != (None, None):
            gap = half(gap)
        world, start, wall = gap_world(rng, min(gap, 5.75), kinds)
        ways, whole = world.space(start).ways(1, 0.0, lambda: 0)
        assert whole, seed
        assert not ways, (seed, gap, ways[0])
        count[name] += 1
    print(count)
    assert min(count.values()) >= 50, count


@pytest.mark.parametrize('kinds', [(2.0, 2.0), (None, None), (2.0, None)])
def test_gap_wide_enough_is_passed(kinds: Tuple[Optional[float], Optional[float]]) -> None:
    """The same walls with a gap of 7.5 m: the ground beyond is reached through it."""
    for seed in range(10):
        world, start, wall = gap_world(random.Random(seed), 7.5, kinds)
        ways, _ = world.space(start).ways(1, 0.0, lambda: 0)
        assert ways and ways[0].place[0] > wall, (seed, kinds)
        assert not wrong_with(world, ways[0], start), (seed, wrong_with(world, ways[0], start))


# -- the keeper beside the mission (4.2) --------------------------------------------------------

class PlaySite:
    """What the keeper serves, without a camera: a world, and frames the test hands it."""

    def __init__(self, world: World) -> None:
        self.world, self.voxels = world, world.voxels
        self.map_lock = threading.Lock()
        self.start, self.trail = (0.0, 0.0), []
        self.frames: List[tuple] = []
        self.busy, self.given_up, self.takes, self.decided = False, 0, 0, True

    def way_limits(self) -> Limits:
        """Return the world's zones."""
        return self.world.limits

    def zones_seen(self) -> bool:
        """Return whether a decision has made zones."""
        return self.decided

    def way_ground(self) -> float:
        """Return the ground's height."""
        return 0.0

    def flown_at_takeoff(self) -> Column:
        """Return the column flown at takeoff."""
        return Column((0.0, 0.0), 2.0, 0.0, 4.0)

    def deciding(self) -> bool:
        """Return whether a decision runs."""
        return self.busy

    def give_up(self) -> None:
        """Count how often a decision was asked to stop."""
        self.given_up += 1

    def frames_to_map(self, by_decision: bool) -> Tuple[VoxelMap, List[tuple]]:
        """Take the frames there are into the map."""
        assert self.map_lock.locked() and not by_decision
        self.takes += 1
        frames, self.frames = self.frames, []
        for cam, ends, hit, free in frames:
            self.voxels.add_rays(cam, ends, hit, free)
        return self.voxels, frames


def keeper_of(blocks: Sequence[Block], **kwargs: object) -> Tuple[Keeper, PlaySite]:
    """Return a keeper of a world of blocks."""
    site = PlaySite(World(blocks, random.Random(0)))
    return Keeper(site, Board(), log=lambda m: None, **kwargs), site


def shot(at: Sequence[float], hit: bool, above: float = 3.0) -> tuple:
    """Return a frame of one ray straight down that ends at a point, on something or not."""
    return ((at[0], at[1], at[2] + above), np.array([at], float), np.array([hit]), True)


AT = (0.0, 0.0, 6.0)


def test_keeper_answers_what_is_asked() -> None:
    """In flight a list; at a stop its list; on a way a check of it, and of the way back."""
    keeper, site = keeper_of([])
    did = keeper.one_round(Ask(1.0, AT))
    assert did.ways and did.complete and keeper.board.ways.at == 1.0
    assert keeper.board.back is None
    stop = Ask(2.0, (0.1, 0.0, 6.0), STOP, 3, AT, back=((0.0, 0.0, 6.0),))
    keeper.one_round(stop)
    ways = keeper.board.ways
    assert (ways.stop, ways.start, ways.at) == (3, AT, 2.0) and ways.ways[0].stop == 3
    back = keeper.board.back
    assert (back.at, back.found, back.column) == (2.0, (), False)
    way = ways.ways[0]
    keeper.one_round(Ask(3.0, AT, WAY, 3, None, way, len(way.legs)))
    route = keeper.board.route
    assert (route.stop, route.way, route.at, route.closed) == (3, way.number, 3.0, None)
    keeper.one_round(Ask(4.0, AT, RETURN, 3))
    assert keeper.board.back.column and keeper.board.back.position == AT


@pytest.mark.parametrize('north, given', [(0.0, True), (8.0, False)])
def test_keeper_takes_only_the_takeoff_column_for_free_unseen(north: float, given: bool) -> None:
    """Space no ray crossed, assumed free by a decision, carries no way but where it took off."""
    keeper, site = keeper_of([])
    x = (np.arange(site.voxels.shape[0]) + 0.5) * RES + site.voxels.origin[0]
    near = np.hypot(x[:, None] - north, x[None, :]) < 3.0
    site.voxels.frees[near], site.voxels.hits[near] = 0, 0
    did = keeper.one_round(Ask(1.0, (north, 0.0, 3.5)))
    assert did.complete and not did.ways
    site.voxels.assume_free(Column((north, 0.0), 3.5, 0.0, 5.0))
    keeper = Keeper(site, Board(), log=lambda m: None)
    keeper.one_round(Ask(2.0, (north, 0.0, 3.5)))
    assert keeper.board.ways.complete
    assert [w.legs for w in keeper.board.ways.ways][:1] == ([()] if given else [])


def test_keeper_gives_no_way_before_a_decision_made_zones() -> None:
    """Nothing tells a crown from a wall yet; the column on the way back is still checked."""
    keeper, site = keeper_of([])
    site.decided = False
    keeper.one_round(Ask(1.0, AT))
    assert keeper.board.ways.complete and not keeper.board.ways.ways
    keeper.one_round(Ask(2.0, AT, RETURN, 1, back=(AT,)))
    assert keeper.board.back.column
    keeper.one_round(Ask(3.0, AT, STOP, 1, AT))
    assert keeper.board.ways.complete and not keeper.board.ways.ways
    site.decided = True
    keeper.one_round(Ask(4.0, AT, STOP, 1, AT))
    assert keeper.board.ways.ways


def test_keeper_forgets_nothing_seen_since_the_drop() -> None:
    """Something seen once in the column closes it though ten later rays clear the voxel."""
    keeper, site = keeper_of([])
    keeper.one_round(Ask(1.0, AT, STOP, 1, AT))
    way = keeper.board.ways.ways[0]
    assert way.legs == ()
    site.frames = [shot((0.1, 0.1, 2.1), True, 5.0)]
    keeper.one_round(Ask(2.0, AT, WAY, 1, None, way, 0))
    assert keeper.board.route.closed == COLUMN
    site.frames = [shot((0.1, 0.1, 0.1), False, 7.0)] * 10
    keeper.one_round(Ask(3.0, AT, WAY, 1, None, way, 0))
    flat, _ = site.voxels.index(np.array([[0.1, 0.1, 2.1]]))
    assert site.voxels.state_at(flat)[0] == FREE                  # the map has forgotten it
    assert keeper.board.route.closed == COLUMN
    keeper.one_round(Ask(4.0, AT, STOP, 2, AT, back=((0.0, 0.0, 6.0),)))
    assert all(math.hypot(*w.place[:2]) >= 2.7 for w in keeper.board.ways.ways)
    assert keeper.board.back.found and abs(keeper.board.back.found[0][2] - 2.125) < 0.3


def test_keeper_leaves_the_frames_to_a_decision_until_a_drop() -> None:
    """While one runs in ordinary flight the map is its own; at a drop it is told to stop."""
    keeper, site = keeper_of([])
    site.busy = True
    keeper.one_round(Ask(1.0, AT))
    assert site.takes == 0 and site.given_up == 0 and keeper.board.ways.ways
    keeper.one_round(Ask(2.0, AT, STOP, 1, AT))
    assert site.takes == 1 and site.given_up == 1


def test_keeper_search_gets_only_what_the_round_has_left(monkeypatch: pytest.MonkeyPatch
                                                         ) -> None:
    """A round that waited for the map searches the shorter, and one with no time left says so."""
    keeper, site = keeper_of([Block(-3.0, 3.0, -3.0, 3.0, 0.0, 1.0, None)])
    given, search, take = [], Space.ways, site.frames_to_map
    monkeypatch.setattr(Space, 'ways', lambda self, *args, **kwargs: (
        given.append(kwargs['seconds']) or search(self, *args, **kwargs)))
    keeper.one_round(Ask(1.0, AT, STOP, 1, AT))
    assert keeper.board.ways.complete and 0.2 < given[0] <= 0.33
    for wait in (0.2, 0.35):
        def slow(by_decision: bool, wait: float = wait) -> Tuple[VoxelMap, List[tuple]]:
            time.sleep(wait)
            return take(by_decision)
        site.frames_to_map = slow
        keeper.one_round(Ask(2.0, AT, STOP, 2, AT))
    assert given[1] <= 0.13 and given[2] < 0.0
    assert not keeper.board.ways.complete and not keeper.board.ways.ways


def test_keeper_stopped_by_a_test_at_the_descent() -> None:
    """KEEPER_STOP=descent: it answers up to the first ask of the column, and never after."""
    keeper, site = keeper_of([Block(-3.0, 3.0, -3.0, 3.0, 0.0, 1.0, None)])
    keeper.silent_at_descent = True
    keeper.one_round(Ask(1.0, AT, STOP, 1, AT))
    way = keeper.board.ways.ways[0]
    assert len(way.legs) == 1
    assert keeper.one_round(Ask(2.0, AT, WAY, 1, None, way, 0)) is not None
    assert keeper.one_round(Ask(3.0, AT, WAY, 1, None, way, 1)) is None
    assert keeper.one_round(Ask(4.0, AT, STOP, 2, AT)) is None and keeper.board.route.at == 2.0


def test_keeper_runs_on_its_own_and_ends() -> None:
    """Its thread answers a new ask at once, keeps its pace, outlives an error, and stops."""
    rounds = []
    keeper, site = keeper_of([], cfg=KeeperConfig(0.2, 0.1, 0.005), on_round=rounds.append)
    keeper.start()
    try:
        time.sleep(0.1)
        assert not rounds                               # nothing is asked
        keeper.board.ask = Ask(1.0, AT)
        time.sleep(0.5)
        n = len(rounds)
        assert 2 <= n <= 4
        keeper.board.ask = Ask(2.0, AT, STOP, 1, AT, turn=1)
        time.sleep(0.06)
        assert rounds[-1].want == STOP                  # at once, not at the next pace
        limits, site.world.limits = site.world.limits, None
        time.sleep(0.3)
        n, site.world.limits = len(rounds), limits
        time.sleep(0.3)
        assert len(rounds) > n
    finally:
        keeper.close()
    n = len(rounds)
    time.sleep(0.2)
    assert len(rounds) == n


def test_mission_never_waits_for_a_keeper_that_is_stuck() -> None:
    """AC8(a): a keeper stuck 5 s with the map's lock held; the mission steps on all the while."""
    keeper, site = keeper_of([], cfg=KeeperConfig(0.05, 0.05, 0.005))
    stuck, free = threading.Event(), threading.Event()

    def hang(by_decision: bool) -> Tuple[VoxelMap, List[tuple]]:
        stuck.set()
        free.wait(10.0)
        return site.voxels, []
    site.frames_to_map = hang
    mission = Mission([Takeoff(5.0), Hover(60.0), ReturnHome()])
    keeper.board = mission.board
    keeper.start()
    s = VehicleState(t=0.0, connected=True, position_valid=True, preflight_ok=True, battery=1.0)
    try:
        steps, sent, began = [], 0, None
        for _ in range(2000):
            t = time.monotonic()
            out = mission.step(s)
            steps.append(time.monotonic() - t)
            s = dataclasses.replace(s, t=s.t + 0.05, armed=True, offboard=True, landed=False,
                                    z=-5.0)
            if stuck.is_set():
                began = began or t
                sent += out.setpoint is not None
                assert out.setpoint is not None and site.map_lock.locked()
                if t - began >= 5.0:
                    break
            time.sleep(0.01)
        assert began and time.monotonic() - began >= 5.0 and sent >= 200
        assert max(steps) < 0.05, max(steps)
    finally:
        free.set()
        keeper.close()

# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
The keeper: ways down kept ready while the drone flies, on a thread of its own.

docs/designs/sudden-battery-drop.md, 4.2. Each round takes the depth frames that came
since the last into the voxel map, then answers what the mission asks (way_down.Ask):
in normal flight the ways down from where the drone is, which nobody uses but the log
and the tests; after a sudden drop the ways down from the stop point, or a check of
the way in use, and with either the way back. It commands nothing, and the mission never
waits for it: what it says is put on the Board whole.

From the drop on, what was seen occupied stays so for the keeper, whatever later frames
make of it in the map (4.3).
"""

import dataclasses
from dataclasses import dataclass
import threading
import time
from typing import Callable, List, Optional, Protocol, Sequence, Tuple

import numpy as np

from wukong_flight.skills import Limits
from wukong_flight.way_down import (Ask, Board, FLYING, Point3, RETURN, ReturnCheck, RouteCheck,
                                    STOP, WAY, WayList)
from wukong_perception.voxels import Column, OCCUPIED, VoxelMap

from .way_search import on_way_back, SearchConfig, Space, View, Zones


@dataclass(frozen=True)
class KeeperConfig:
    """How often the keeper looks."""

    flying_every: float = 1.0      # s a round in normal flight
    drop_every: float = 0.5        # s a round from the drop on
    look: float = 0.02             # s between two looks at what is asked
    # s into a round when its search ends at the latest, whole or not: a round is to take
    # 0.4 s at most, with its wait for the map and its frames, and the checks after the
    # search. One of 984 rounds took 0.4003 s before (tree_corner in Gazebo, 2026-12-23):
    # its search had its 0.3 s whatever the round had used.
    search_until: float = 0.33


class Site(Protocol):
    """What the keeper reads of the task it serves (HouseTask)."""

    map_lock: threading.Lock
    start: Tuple[float, float]
    trail: List[Point3]

    def way_limits(self) -> Limits:
        """Return the zones and limits of the last decision; before any, the flight's own."""

    def zones_seen(self) -> bool:
        """Return whether a decision has made zones of what was seen."""

    def way_ground(self) -> float:
        """Return the ground's height."""

    def flown_at_takeoff(self) -> Column:
        """Return the part of the takeoff column the drone flew: free with no camera."""

    def deciding(self) -> bool:
        """Return whether a decision runs, which takes the frames in itself."""

    def give_up(self) -> None:
        """Ask a decision that runs to stop: its answer is no longer wanted."""

    def frames_to_map(self, by_decision: bool) -> Tuple[VoxelMap, Sequence[tuple]]:
        """Take the frames since the last time into the map; the caller holds map_lock."""


@dataclass(frozen=True)
class Round:
    """What one round did, for the log and the scorer."""

    at: float                 # the mission's time it answers for
    want: str
    work: float               # s, from its start to its answer
    frames: int               # depth frames taken in
    waited: float = 0.0       # s of it for the map's lock
    ways: Optional[int] = None
    complete: Optional[bool] = None
    seconds: Optional[float] = None         # the soonest way's


class Keeper:
    """Answers the mission's Ask from the map, round by round."""

    def __init__(self, site: Site, board: Board, cfg: KeeperConfig = KeeperConfig(),
                 search: SearchConfig = SearchConfig(),
                 log: Callable[[str], None] = print,
                 on_round: Optional[Callable[[Round], None]] = None) -> None:
        self.site, self.board, self.cfg, self.search = site, board, cfg, search
        self.log, self.on_round = log, on_round
        # For a test (AC19): fall silent for good once the descent of a way has begun.
        self.silent_at_descent = False
        self.silent = False
        self._kept: Optional[np.ndarray] = None        # seen occupied since the drop
        self._zones: Optional[Zones] = None
        self._assumed: Optional[np.ndarray] = None
        self._assumed_of: Optional[VoxelMap] = None
        self._number = 0
        self._turn = -1
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None

    # -- the thread ----------------------------------------------------------------------

    def start(self) -> None:
        """Begin the rounds, on a thread of their own."""
        if self._thread is None:
            self._thread = threading.Thread(target=self._run, name='keeper', daemon=True)
            self._thread.start()

    def close(self, timeout: float = 5.0) -> None:
        """Stop the rounds; return once the last is over, or after timeout."""
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout)

    def _run(self) -> None:
        due, errors = 0.0, 0
        while not self._stop.is_set():
            ask = self.board.ask
            now = time.monotonic()
            if ask is None or (now < due and ask.turn == self._turn):
                time.sleep(self.cfg.look)
                continue
            due = now + (self.cfg.flying_every if ask.want == FLYING else self.cfg.drop_every)
            try:
                self.one_round(ask)
            except Exception as e:   # noqa: B902 - an error costs this round, not the keeper
                errors += 1
                if errors <= 5 or errors % 100 == 0:
                    self.log(f'[keeper] round failed ({errors} so far): {type(e).__name__}: {e}')

    # -- a round -------------------------------------------------------------------------

    def one_round(self, ask: Ask) -> Optional[Round]:
        """Answer ask from the map with every frame there is; return what the round did."""
        self._turn = ask.turn
        if self.silent:
            return None
        if self.silent_at_descent and ask.want == WAY and ask.leg >= len(ask.way.legs):
            self.silent = True
            self.log('[keeper] silent from here on (a test)')
            return None
        began = time.perf_counter()
        dropped = ask.want != FLYING
        if dropped and self.site.deciding():
            self.site.give_up()
        with self.site.map_lock:
            waited = time.perf_counter() - began
            # Asked under the lock: a decision says that it runs holding it.
            busy = self.site.deciding()
            view, frames = self._view(dropped, take=dropped or not busy)
            if view is None:
                return None
            did = self._answer(ask, view, began)
        work = time.perf_counter() - began
        done = dataclasses.replace(did, work=work, frames=frames, waited=waited)
        if self.on_round is not None:
            self.on_round(done)
        return done

    def _view(self, dropped: bool, take: bool) -> Tuple[Optional[View], int]:
        """Take the frames in, and return what the round searches on, and how many."""
        site = self.site
        if dropped and self._kept is None:
            voxels = getattr(site, 'voxels', None)
            if voxels is not None:               # what was occupied at the drop
                self._kept = _occupied(voxels)
        frames: Sequence[tuple] = ()
        if take:
            voxels, frames = site.frames_to_map(by_decision=False)
        else:
            voxels = getattr(site, 'voxels', None)
            if voxels is None:
                return None, 0
        if dropped:
            if self._kept is None:
                self._kept = _occupied(voxels)
            for _, ends, hit, _ in frames:       # and what any ray has hit since
                flat, inside = voxels.index(np.asarray(ends)[np.asarray(hit, bool)])
                self._kept.reshape(-1)[flat[inside]] = True
        if self._assumed_of is not voxels:
            self._assumed, self._assumed_of = voxels.assumed_but(site.flown_at_takeoff()), voxels
        view = View(voxels, site.way_limits(), site.start, site.way_ground(),
                    list(site.trail), self._kept, self._assumed)
        if self._zones is None or self._zones.limits is not view.limits:
            self._zones = Zones(view.limits, self.search.open_extra)
        return view, len(frames)

    def _answer(self, ask: Ask, view: View, began: float) -> Round:
        did = Round(ask.at, ask.want, 0.0, 0)
        if ask.want in (FLYING, STOP):
            start = ask.start if ask.want == STOP and ask.start is not None else ask.position
            space = Space(view, start, ask.record, self.search, self._zones)
            left = self.cfg.search_until - (time.perf_counter() - began)
            # Zones are made only in decisions. Before the first there is nothing to tell a
            # crown by, which keeps more than a wall: no way, and the way back is short.
            ways, whole = (), True
            if self.site.zones_seen():
                ways, whole = space.ways(ask.stop, ask.at, self._next, seconds=left)
            self.board.ways = WayList(ask.stop, tuple(start), ways, whole, ask.at,
                                      time.perf_counter() - began)
            did = dataclasses.replace(did, ways=len(ways), complete=whole,
                                      seconds=ways[0].seconds if ways else None)
        elif ask.want == WAY and ask.way is not None:
            space = Space(view, ask.way.start, ask.record, self.search, self._zones)
            closed, why = space.closed(ask.way, ask.leg, ask.position)
            self.board.route = RouteCheck(ask.way.stop, ask.way.number, ask.at, ask.position,
                                          closed, why)
        if ask.want != FLYING:
            found = on_way_back(view, ask.record, ask.back, ask.position, self.search)
            good, why = False, ''
            if ask.want == RETURN:
                here = Space(view, ask.position, ask.record, self.search, self._zones)
                good = bool(here.column(np.array([ask.position[:2]]))[0])
                why = '' if good else here.why_not(ask.position, ask.position[2])
            self.board.back = ReturnCheck(ask.at, ask.position, found, good, why)
        return did

    def _next(self) -> int:
        self._number += 1
        return self._number


def _occupied(voxels: VoxelMap) -> np.ndarray:
    """Return which voxels are occupied, as an array of the map's shape."""
    out = np.zeros(voxels.hits.size, bool)
    at = np.flatnonzero(voxels.hits)
    out[at] = voxels.state_at(at) == OCCUPIED
    return out.reshape(voxels.shape)

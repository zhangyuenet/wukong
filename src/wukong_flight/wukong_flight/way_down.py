# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
What the mission and the keeper tell each other after a sudden battery drop.

docs/designs/sudden-battery-drop.md. The keeper (wukong_mission.keeper) makes the ways
down and checks them; the mission (emergency.py) chooses one, flies it and keeps the
record of what it may not do again. They share this module and a Board: each thing on it
is made once, never changed, and replaced whole, so neither side waits for the other.

Points are (north, east, altitude), in the plan's coordinates; times are on the link's
clock (Mission._clock). Plain Python: the flight layer has no numpy.
"""

from dataclasses import dataclass, replace
import math
from typing import Optional, Sequence, Tuple

Point3 = Tuple[float, float, float]

# How long a way takes (section 4.1): a leg at LEG_SPEED and LEG_STOP more, the column at
# COLUMN_SPEED down to HANDOVER, PX4's landing from there at LANDING_SPEED.
LEG_SPEED = 3.0          # m/s
LEG_STOP = 2.0           # s
COLUMN_SPEED = 1.0       # m/s
HANDOVER = 1.5           # m, where PX4's landing is asked for
LANDING_SPEED = 0.4      # m/s

# The record (section 4.3).
CLOSED_RADIUS = 2.0      # m round a closed column's line, or the line of a leg not flown
CLOSED_BEYOND = 2.0      # m past the end of a leg that could not be flown
CLOSED_SLACK = 0.1       # m allowed below, or ahead of, where the drone stopped
PLACE_CLEAR = 1.0        # m a leg of the way back keeps from a place seen occupied

COLUMN = -1              # RouteCheck.closed: the column, not a leg


@dataclass(frozen=True)
class Way:
    """A way down: level legs from the stop point, then straight down where they end."""

    stop: int                          # the stop of the mission it was made for
    number: int                        # its own, among all the keeper made
    start: Point3                      # the stop point
    legs: Tuple[Point3, ...]           # where each leg ends, all at the start's height
    seconds: float                     # from the start to the ground
    checked: float                     # when the whole of it was last checked
    away: bool = False                 # the first leg leads out to open space
    off_lot: bool = False              # some point of it is off the owner's lot

    @property
    def place(self) -> Point3:
        """Return where it comes straight down, and from what height."""
        return self.legs[-1] if self.legs else self.start


@dataclass(frozen=True)
class WayList:
    """The ways down from one stop point, the soonest first."""

    stop: int
    start: Point3
    ways: Tuple[Way, ...]
    complete: bool       # nothing not yet tried could be sooner than the soonest here
    at: float            # when the round that made it began
    work: float = 0.0    # s the round took


@dataclass(frozen=True)
class RouteCheck:
    """What a round found of the way in use: all of it not yet flown."""

    stop: int
    way: int                           # Way.number
    at: float
    position: Point3                   # where the drone was
    closed: Optional[int] = None       # the first part closed: a leg's index, or COLUMN
    why: str = ''


@dataclass(frozen=True)
class ReturnCheck:
    """What a round found of the way back, and of the column below the drone."""

    at: float
    position: Point3                   # where the drone was
    found: Tuple[Point3, ...] = ()     # the first occupied point on each line that has one
    column: bool = False               # the drone may come straight down where it is
    why: str = ''                      # why not, else


def seconds_down(height: float) -> float:
    """Return how long the way straight down from height takes, s."""
    return (max(0.0, height - HANDOVER) / COLUMN_SPEED
            + min(max(height, 0.0), HANDOVER) / LANDING_SPEED)


def leg_seconds(a: Sequence[float], b: Sequence[float]) -> float:
    """Return how long the straight leg a -> b takes, its stop with it, s."""
    return math.dist(a[:3], b[:3]) / LEG_SPEED + LEG_STOP


def from_line(p: Sequence[float], a: Sequence[float], b: Sequence[float]) -> float:
    """Return the distance from p to the straight piece a -> b."""
    d = [b[k] - a[k] for k in range(3)]
    dd = sum(v * v for v in d)
    along = sum((p[k] - a[k]) * d[k] for k in range(3))
    t = 0.0 if dd < 1e-12 else min(1.0, max(0.0, along / dd))
    return math.dist(p[:3], [a[k] + t * d[k] for k in range(3)])


@dataclass(frozen=True)
class ClosedColumn:
    """Within CLOSED_RADIUS of an upright line, nothing goes lower than below (4.3)."""

    north: float
    east: float
    below: float

    def depth(self, p: Sequence[float]) -> float:
        """Return how far inside p is, to the nearest edge, m; negative outside."""
        return min(CLOSED_RADIUS - math.hypot(p[0] - self.north, p[1] - self.east),
                   self.below - CLOSED_SLACK - p[2])


@dataclass(frozen=True)
class ClosedStretch:
    """What lay ahead of the drone on a leg it could not fly, round the leg's line (4.3)."""

    at: Point3                 # where the drone stopped
    end: Point3                # the leg's end
    start: Point3              # and its start, which gives the line and the direction

    def _unit(self) -> Tuple[float, ...]:
        length = math.dist(self.start, self.end)
        return tuple((self.end[k] - self.start[k]) / max(length, 1e-9) for k in range(3))

    def depth(self, p: Sequence[float]) -> float:
        """Return how far inside p is, to the nearest edge, m; negative outside."""
        u = self._unit()
        ahead = sum((p[k] - self.at[k]) * u[k] for k in range(3))
        whole = sum((self.end[k] - self.at[k]) * u[k] for k in range(3)) + CLOSED_BEYOND
        along = sum((p[k] - self.start[k]) * u[k] for k in range(3))
        off = math.dist(p[:3], [self.start[k] + along * u[k] for k in range(3)])
        return min(ahead - CLOSED_SLACK, whole - ahead, CLOSED_RADIUS - off)


def goes_into(entry: 'ClosedColumn | ClosedStretch', a: Sequence[float], b: Sequence[float]
              ) -> bool:
    """
    Return whether the straight move a -> b goes against a closed column or stretch.

    From outside, it may have no point inside. From inside (the drone drifted over the
    edge), it may go no deeper than it starts, CLOSED_SLACK allowed. The depth is the
    least of concave functions along the move, so it has one highest stretch, and what
    it grows by is what that lies above the start: found by narrowing down on it.
    """
    def at(t: float) -> float:
        return entry.depth([a[k] + (b[k] - a[k]) * t for k in range(3)])
    lo, hi = 0.0, 1.0
    for _ in range(40):
        m1, m2 = lo + (hi - lo) / 3, hi - (hi - lo) / 3
        if at(m1) < at(m2):
            lo = m1
        else:
            hi = m2
    first = at(0.0)
    deepest = max(first, at(1.0), at((lo + hi) / 2))
    return deepest > (first + CLOSED_SLACK if first > 0.0 else 1e-9)


@dataclass(frozen=True)
class Record:
    """What the mission may not do again, whatever the map says later (4.3)."""

    columns: Tuple[ClosedColumn, ...] = ()
    stretches: Tuple[ClosedStretch, ...] = ()
    places: Tuple[Point3, ...] = ()       # seen occupied on the way back

    def close_column(self, place: Sequence[float], height: float) -> 'Record':
        """Return it with the column over place closed below height."""
        c = ClosedColumn(float(place[0]), float(place[1]), float(height))
        return replace(self, columns=self.columns + (c,))

    def close_stretch(self, start: Sequence[float], end: Sequence[float],
                      at: Sequence[float]) -> 'Record':
        """Return it with what lies ahead of at on the leg start -> end closed."""
        s = ClosedStretch(tuple(at[:3]), tuple(end[:3]), tuple(start[:3]))
        return replace(self, stretches=self.stretches + (s,))

    def add_places(self, found: Sequence[Point3]) -> 'Record':
        """Return it with the places found, each once."""
        new = tuple(dict.fromkeys(tuple(p) for p in found if tuple(p) not in self.places))
        return replace(self, places=self.places + new) if new else self

    def forbids(self, a: Sequence[float], b: Sequence[float]) -> str:
        """Return what of the closed columns and stretches the move a -> b goes against."""
        for c in self.columns:
            if goes_into(c, a, b):
                return (f'the column at N {c.north:.1f} E {c.east:.1f}, closed below '
                        f'{c.below:.1f} m')
        for s in self.stretches:
            if goes_into(s, a, b):
                return (f'the leg not flown on from N {s.at[0]:.1f} E {s.at[1]:.1f} '
                        f'alt {s.at[2]:.1f}')
        return ''

    def forbids_return(self, a: Sequence[float], b: Sequence[float]) -> str:
        """Return what forbids the leg a -> b of the way back: also a place seen occupied."""
        why = self.forbids(a, b)
        if why:
            return why
        for p in self.places:
            if from_line(p, a, b) <= PLACE_CLEAR:
                return f'seen occupied at N {p[0]:.1f} E {p[1]:.1f} alt {p[2]:.1f}'
        return ''

    def forbids_home(self, above: Sequence[float]) -> str:
        """Return what forbids PX4's landing from above, over the takeoff point."""
        return self.forbids_return(above, (above[0], above[1], 0.0))


# What the mission wants of the keeper (Ask.want).
FLYING = 'flying'        # nothing is wrong: what a drop here would find
STOP = 'stop'            # stopped: the ways down from the stop point
WAY = 'way'              # on a way: a check of all of it still to fly
RETURN = 'return'        # on the way back: the column here
NOTHING = 'nothing'      # no more ways: what is on the way back only


@dataclass(frozen=True)
class Ask:
    """What the mission wants of the keeper now; replaced whole every tick."""

    at: float                             # the tick's time
    position: Point3                      # the drone's
    want: str = FLYING
    stop: int = 0
    start: Optional[Point3] = None        # STOP: the point it stopped at
    way: Optional[Way] = None             # WAY: the one it is on
    leg: int = 0                          # ... and which leg; len(legs): the column
    back: Tuple[Point3, ...] = ()         # the way back, to above the takeoff point
    record: Record = Record()
    turn: int = 0                         # goes up when an answer is wanted at once


class Board:
    """What each side last said. Every read and write is of one name: no lock is taken."""

    def __init__(self) -> None:
        self.ask: Optional[Ask] = None            # the mission's
        self.ways: Optional[WayList] = None       # the keeper's
        self.route: Optional[RouteCheck] = None
        self.back: Optional[ReturnCheck] = None

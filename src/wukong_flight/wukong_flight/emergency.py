# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
After a sudden battery drop: stop, take the soonest checked way down, or go back.

docs/designs/sudden-battery-drop.md, 4.4 and 4.5. The mission makes an Emergency on the
tick that confirms the drop and from then on asks it, every tick, where to hold or fly
and whether to ask PX4 to land. It chooses by the design's decision table; the numbers
of the rows stand beside the code that is them. It reads no map and plans nothing: the
keeper gives the ways and the checks (way_down.Board), and what those found, or what
could not be flown, goes into a record no later answer takes back.

Two clocks: now is the mission's, which leaves out the waits for PX4, and times what the
drone does; link is the link's, which runs on, and times how old an answer is.
"""

from dataclasses import dataclass, field
import enum
import math
from typing import List, Optional, Sequence, Tuple

from .way_down import (Ask, Board, COLUMN, HANDOVER, leg_seconds, NOTHING, Point3, Record,
                       RETURN, ReturnCheck, STOP, WAY, Way, WayList)


class State(enum.Enum):
    """Where the emergency stands (4.5). Kept, before a drop, is the mission without one."""

    STOPPING = 'stopping'
    FLYING = 'flying'
    WAITING = 'waiting'
    DESCENDING = 'descending'
    BACK = 'back'
    BACK_DESCENDING = 'back descending'
    NO_WAY = 'no way'
    LAST_FLYING = 'last flying'
    LAST_DESCENDING = 'last descending'
    AWAIT_TAKEOVER = 'await takeover'
    LANDING = 'landing'
    TAKEN_OVER = 'taken over'


ON_LEG = (State.FLYING, State.LAST_FLYING)
DOWN = (State.DESCENDING, State.BACK_DESCENDING, State.LAST_DESCENDING)
OVER = (State.LANDING, State.TAKEN_OVER)


@dataclass(frozen=True)
class EmergencyConfig:
    """The times and distances of 4.4 and 4.5."""

    stand_within: float = 0.5      # m from the point it holds at
    stand_speed: float = 0.3       # m/s
    fresh: float = 2.0             # s, the oldest check a way is begun or flown on
    choose: float = 5.0            # s for a way to be taken, at a stop and in NoWay
    late: float = 1.0              # s the keeper is waited for: once on a way, and at a point
    failures: int = 3              # ways begun at most
    nearer: float = 0.5            # m a leg must come nearer its end
    nearer_in: float = 5.0         # ... in this many seconds
    extra: float = 5.0             # s a leg may take over twice its time
    off_line: float = 0.5          # m from a column's line
    settle: float = 2.0            # s at a leg's end after which it is reached, still or not
    level_speed: float = 3.0       # m/s
    down_speed: float = 1.0        # m/s
    # How fast the heading sent turns, rad/s. A turn takes its torque from the lift: the
    # simulated drone hovers at 83% of its thrust, and turned at once by 180 degrees while
    # it braked it sank 1.5 m over the roof (20261224-031402).
    turn_rate: float = math.radians(45.0)
    same_point: float = 0.25       # m: a leg shorter than this is none
    low: float = 0.15              # m over HANDOVER that counts as reaching it


@dataclass(frozen=True)
class Move:
    """What the drone is to do this tick."""

    to: Point3                     # where the setpoint goes
    speed: float                   # m/s, how fast
    hold: bool = True              # it is where the drone holds: the setpoint is there at once
    face: Optional[Tuple[float, float]] = None      # the way the leg goes, to look along it
    land: bool = False             # ask PX4 to land from here


@dataclass
class _Leg:
    """A leg being flown, and how it gets on."""

    start: Point3
    end: Point3
    seconds: float                 # what it is to take
    since: float
    mark: float = math.inf         # the distance to go when it last came nearer
    marked: float = 0.0            # ... and when
    there: Optional[float] = None  # within reach of its end since

    def shift(self, by: float) -> None:
        """Leave out by seconds spent waiting on it."""
        self.since += by
        self.marked += by
        if self.there is not None:
            self.there += by


@dataclass
class Emergency:
    """The state of 4.5, from confirmation until the vehicle is no longer the mission's."""

    board: Board
    trail: Tuple[Point3, ...]              # the way back from the stop, to over the takeoff
    position: Point3                       # where the drop was confirmed: the stop point
    began: float                           # by the mission's clock
    cfg: EmergencyConfig = EmergencyConfig()
    state: State = State.STOPPING
    record: Record = Record()
    stop: int = 0                          # counts the stops
    failures: int = 0
    begun: List[Way] = field(default_factory=list)       # every way taken, in order
    ended: str = ''                        # how it ended, for the report
    came_by: str = ''                      # what brought it down: a way, the way back, ...

    def __post_init__(self) -> None:
        self.events: List[str] = []
        self.notes: List[dict] = []         # the same for the flight's trace, as fields
        self.failed: List[str] = []         # why each way that failed did
        self.asking = False                 # PX4's landing is being asked for
        self.waited = False                 # the keeper was waited for on a way (row 8)
        self.back_tried = False             # a descent was tried on the way back (row 14)
        self.missed = False                 # a wait at a point of the way back brought nothing
        self.silent_descent = False         # a descent went on with nobody looking (row 13)
        self.back: List[Point3] = list(self.trail)
        # Over the takeoff point, where the way back ends: the keeper is always asked of the
        # column under it, also once the drone is there and no leg is left.
        self._home = self.trail[-1] if self.trail else self.position
        self.way: Optional[Way] = None
        self.leg = 0
        self._own = 0                       # ways of the mission's own making: descents back
        self._on: Optional[_Leg] = None
        self._since = self.began
        self._since_link = -math.inf
        self._waiting: Optional[float] = None
        self._checked = -math.inf           # when the way in use was last found good
        self._route_at = -math.inf          # the newest route and return check taken in
        self._back_at = -math.inf
        self._turn = 1
        self._hold = self.position
        self._pos = self.position
        self._stop_at(self.position, self.began)

    # -- what the mission asks ----------------------------------------------------------------

    @property
    def over(self) -> bool:
        """Tell whether the emergency commands nothing more: PX4 lands, or it was taken over."""
        return self.state in OVER

    def end(self, state: State, why: str) -> None:
        """Note that PX4 is seen landing, or that the vehicle is no longer the mission's."""
        if self.state != state and self.state != State.TAKEN_OVER:
            if state == State.LANDING:
                self.came_by = {State.DESCENDING: 'a way down', State.LAST_DESCENDING:
                                'the last way down', State.BACK_DESCENDING:
                                'a checked column on the way back'}.get(
                                    self.state, 'the way back')
            self._enter(state, why)
            self.asking = False
            self.ended = why

    def outcome(self) -> str:
        """Return how the emergency went, for the flight's report."""
        at = f'N {self._pos[0]:.1f} E {self._pos[1]:.1f}'
        if self.state == State.LANDING:
            said = [f'came down by {self.came_by} at {at}']
            if 'way down' in self.came_by and self.begun and self.begun[-1].off_lot:
                said[0] += ', off the lot'
        elif self.state == State.TAKEN_OVER:
            said = [f'the emergency was cut short at {at}: {self.ended}']
        elif self.state == State.AWAIT_TAKEOVER:
            said = [f'the autonomous flight failed: {self.ended}']
        else:
            said = [f'the flight ended with the emergency at "{self.state.value}", {at}']
        said += [f'a way failed: {why}' for why in self.failed]
        if self.silent_descent:
            said.append('the keeper fell silent on the way down')
        return '; '.join(said)

    def step(self, now: float, link: float, position: Sequence[float], speed: float) -> Move:
        """Take in what the keeper said, go by the first row that holds; return the move."""
        self._now, self._link = now, link
        self._pos = tuple(float(v) for v in position[:3])
        self._speed = speed
        if not self.over:
            self._take_in()
            self._ROWS[self.state](self)
        return self._move()

    def ask(self, link: float) -> Optional[Ask]:
        """Return what the mission now wants of the keeper."""
        if self.over:
            return None
        want, way, start, leg = NOTHING, None, None, 0
        if self.state in (State.STOPPING, State.NO_WAY):
            want, start = STOP, self._hold
        elif self.state == State.BACK:
            want = RETURN
        elif self.way is not None:
            want, way, leg = WAY, self.way, self.leg
        return Ask(link, self._pos, want, self.stop, start, way, leg,
                   tuple(self._way_from_here()) or (self._home,), self.record, self._turn)

    # -- the keeper's answers -----------------------------------------------------------------

    def _take_in(self) -> None:
        """Record what was found, before any move is chosen (4.5, the order in a tick)."""
        self._closed: Optional[Tuple[int, str]] = None
        self._good = False
        back = self.board.back
        if back is not None and back.at > self._back_at:
            self._back_at = back.at
            self.missed = False
            new = self.record.add_places(back.found)
            if new is not self.record:
                for p in new.places[len(self.record.places):]:
                    self._say(f'seen occupied on the way back at N {p[0]:.1f} E {p[1]:.1f} '
                              f'alt {p[2]:.1f}')
                    self._note('place', at=p)
                self.record = new
        route = self.board.route
        if (route is not None and self.way is not None and route.at > self._route_at
                and (route.stop, route.way) == (self.way.stop, self.way.number)):
            self._route_at = route.at
            if route.closed is None:
                self._checked = max(self._checked, route.at)
                self._good = True
            else:
                self._closed = (route.closed, route.why)

    def _checked_within(self) -> bool:
        return self._link - self._checked < self.cfg.fresh

    # -- moving between states ----------------------------------------------------------------

    def _say(self, text: str) -> None:
        self.events.append(text)

    def _note(self, what: str, **fields: object) -> None:
        self.notes.append({'what': what, 'state': self.state.value, 'position': self._pos,
                           **fields})

    def _enter(self, state: State, why: str) -> None:
        self.state = state
        self._say(f'emergency: {state.value} ({why})')
        self._note('state', why=why, stop=self.stop)

    def _stop_at(self, point: Point3, now: float) -> None:
        """Hold at point, and give it to the keeper as a new stop."""
        self.stop += 1
        self._turn += 1
        self._hold, self._since = point, now
        self._on, self.way, self._waiting, self.asking = None, None, None, False

    def _passed(self) -> List[Point3]:
        """Return the points of the way in use flown through, the last first."""
        if self.way is None:
            return []
        pts = [self.way.start, *self.way.legs]
        return pts[self.leg::-1] if self.leg < len(pts) else pts[::-1]

    def _way_from_here(self) -> List[Point3]:
        """Return the whole way back as it stands: the part of a way flown, then the trail."""
        if self.state == State.BACK_DESCENDING and self.way is not None:
            return [self.way.start] + self.back
        out = (self._passed() if self.way is not None else []) + self.back
        return _joined(self._pos, out, self.cfg.same_point)

    def _leave_way(self) -> None:
        """Stop where the drone is, and put what it flew of the way before the way back."""
        self.back = self._way_from_here()
        self.way = None

    def _failed(self, why: str) -> None:
        """Row 7 and row 12: the way in use has failed; what is next by the state it was in."""
        state = self.state
        self._leave_way()
        self.asking = False
        self._note('failed', why=why)
        self.failed.append(why)
        if state in (State.LAST_FLYING, State.LAST_DESCENDING):
            self._await(f'the last way failed: {why}')
        elif state == State.BACK_DESCENDING:
            self._go_back(why)
        else:
            self.failures += 1
            if self.failures < self.cfg.failures:
                self._stop_at(self._pos, self._now)
                self._enter(State.STOPPING, why)
            else:
                self._go_back(f'{why}; the third way that failed')

    def _await(self, why: str) -> None:
        self._stop_at(self._pos, self._now)
        self._enter(State.AWAIT_TAKEOVER, why)
        self._say('the autonomous flight has failed: the drone holds here and must be taken '
                  'over')
        self.ended = f'no safe way left ({why}); holding at N {self._pos[0]:.1f} ' \
                     f'E {self._pos[1]:.1f} alt {self._pos[2]:.1f} for a takeover'

    # -- choosing a way (rows 3 to 5, 19 and 20) ----------------------------------------------

    def _stands(self) -> bool:
        return (math.dist(self._pos, self._hold) <= self.cfg.stand_within
                and self._speed < self.cfg.stand_speed)

    def _list(self) -> Optional[WayList]:
        """Return the newest list, if it is for this stop."""
        ways = self.board.ways
        if ways is None or ways.stop != self.stop or ways.start != self._hold:
            return None
        return ways

    def _wrong(self, w: Way) -> str:
        """Return why the mission's own arithmetic passes over a way (row 3), '' if not."""
        h = self._hold[2]
        pts = [self._hold, *w.legs]
        if w.start != self._hold or w.stop != self.stop:
            return 'it is for another stop'
        if any(abs(p[2] - h) > 0.01 for p in w.legs):
            return 'it does not stay level'
        if math.dist(w.place, pts[-1]) > 0.01:
            return 'its place is not below its last point'
        for a, b in zip(pts, pts[1:]):
            why = self.record.forbids(a, b)
            if why:
                return f'a leg goes against {why}'
        why = self.record.forbids(pts[-1], (*pts[-1][:2], 0.0))
        return f'its column goes against {why}' if why else ''

    def _choose(self) -> Optional[str]:
        """Take the soonest way of the list for this stop; return why there will be none."""
        ways = self._list()
        if ways is None:
            return None
        if self._stands() and self._link - ways.at < self.cfg.fresh:
            for w in sorted(ways.ways, key=lambda x: x.seconds):
                wrong = self._wrong(w)
                if not wrong:
                    self._take(w, ways)
                    return None
                self._say(f'way {w.number} passed over: {wrong}')
        if ways.complete and not ways.ways:
            return 'nothing within reach may be landed on'
        return None

    def _take(self, w: Way, ways: WayList) -> None:
        last = self.state == State.NO_WAY
        self.way, self.leg = w, 0
        self.begun.append(w)
        self._checked = ways.at
        self._route_at = -math.inf
        self._waiting = None
        p = w.place
        self._note('way', stop=w.stop, number=w.number, start=w.start, legs=w.legs,
                   seconds=w.seconds, away=w.away, off_lot=w.off_lot, last=last,
                   complete=ways.complete, listed=[x.seconds for x in ways.ways],
                   after=self._now - self._since)
        why = (f'{"the last way" if last else "way"} {w.number}: {len(w.legs)} leg(s), down at '
               f'N {p[0]:.1f} E {p[1]:.1f} in {w.seconds:.0f} s, the soonest of '
               f'{len(ways.ways)}{"" if ways.complete else ", the search not whole"}'
               f'{", off the lot" if w.off_lot else ""}')
        if w.legs:
            self._enter(State.LAST_FLYING if last else State.FLYING, why)
            self._begin_leg(w.start, w.legs[0])
        else:
            self._descend(State.LAST_DESCENDING if last else State.DESCENDING, why)

    def _stopping(self) -> None:
        none = self._choose()                                                       # row 3
        if self.state != State.STOPPING:
            return
        if none:                                                                    # row 4
            self._go_back(none)
        elif self._now - self._since >= self.cfg.choose:                            # row 5
            self._go_back(f'no way taken in {self.cfg.choose:.0f} s')

    def _no_way(self) -> None:
        none = self._choose()                                                       # row 19
        if self.state != State.NO_WAY:
            return
        if none or self._now - self._since >= self.cfg.choose:                      # row 20
            self._await(none or f'no way taken in {self.cfg.choose:.0f} s')

    # -- flying a leg -------------------------------------------------------------------------

    def _begin_leg(self, a: Point3, b: Point3, seconds: Optional[float] = None) -> None:
        self._on = _Leg(a, b, leg_seconds(a, b) if seconds is None else seconds, self._now,
                        math.dist(self._pos, b), self._now)

    def _reached(self) -> bool:
        """Tell whether the leg's end is reached: at it and still, or at it for a while."""
        leg = self._on
        assert leg is not None
        if math.dist(self._pos, leg.end) > self.cfg.stand_within:
            leg.there = None
            return False
        if leg.there is None:
            leg.there = self._now
        return self._speed < self.cfg.stand_speed or self._now - leg.there >= self.cfg.settle

    def _stuck(self) -> str:
        """Return why the leg cannot be flown (4.4), '' while it can."""
        leg, c = self._on, self.cfg
        assert leg is not None
        left = math.dist(self._pos, leg.end)
        if left <= leg.mark - c.nearer:
            leg.mark, leg.marked = left, self._now
        if leg.there is not None:
            return ''                        # at its end: _reached settles it in time
        if self._now - leg.marked > c.nearer_in:
            return f'no {c.nearer:g} m nearer in {c.nearer_in:.0f} s'
        if self._now - leg.since > 2 * leg.seconds + c.extra:
            return f'{self._now - leg.since:.0f} s on a leg of {leg.seconds:.0f} s'
        return ''

    def _part_closed(self) -> bool:
        """Row 7 by what a round found: fail the way if part of it is closed."""
        if self._closed is None:
            return False
        part, why = self._closed
        assert self.way is not None
        name = 'the column' if part == COLUMN else f'leg {part + 1}'
        if part == COLUMN:
            self._close_column(self.way.place)
        self._failed(f'{name} of way {self.way.number} found closed: {why}')
        return True

    def _close_column(self, place: Sequence[float]) -> None:
        self.record = self.record.close_column(place, self._pos[2])
        self._note('column', place=tuple(place[:2]), below=self._pos[2])

    def _flying(self) -> None:
        assert self.way is not None and self._on is not None
        if self._waiting is not None:
            self._waiting_for_check()
            return
        reached = self._reached()
        if self._part_closed():                                                     # row 7
            return
        stuck = '' if reached else self._stuck()
        if stuck:                                                                   # row 7
            self.record = self.record.close_stretch(self._on.start, self._on.end, self._pos)
            self._note('stretch', start=self._on.start, end=self._on.end)
            self._failed(f'leg {self.leg + 1} of way {self.way.number} cannot be flown: {stuck}')
            return
        if not self._checked_within():                                              # row 8
            last = self.state == State.LAST_FLYING
            why = f'no check of the way for {self.cfg.fresh:.0f} s'
            if self.waited:
                self._leave_way()
                if last:
                    self._await(f'{why}, and the keeper was waited for before')
                else:
                    self._go_back(f'{why}, and the keeper was waited for before')
                return
            self.waited, self._waiting, self._hold = True, self._now, self._pos
            if last:
                self._say(f'{why}: holding on the leg')
                self._note('waiting')
            else:
                self._enter(State.WAITING, why)
            return
        if reached:                                                                 # row 6
            self.leg += 1
            if self.leg < len(self.way.legs):
                self._begin_leg(self.way.legs[self.leg - 1], self.way.legs[self.leg])
                self._note('leg', leg=self.leg)
            else:
                self._descend(State.LAST_DESCENDING if self.state == State.LAST_FLYING
                              else State.DESCENDING, 'over the place')

    def _waiting_for_check(self) -> None:
        """Rows 9 and 10: hold on the leg until the keeper says something of the way."""
        assert self._waiting is not None and self._on is not None
        if self._part_closed():                                                     # row 9
            return
        waited = self._now - self._waiting
        if self._good and self._checked_within():                                   # row 9
            self._on.shift(waited)
            self._waiting = None
            if self.state == State.WAITING:
                self._enter(State.FLYING, f'the way was checked again after {waited:.1f} s')
            return
        if waited >= self.cfg.late:                                                 # row 10
            last = self.state == State.LAST_FLYING
            self._leave_way()
            why = f'no check in {self.cfg.late:.0f} s of waiting for the keeper'
            if last:
                self._await(why)
            else:
                self._go_back(why)

    # -- down a column (rows 11 to 13) --------------------------------------------------------

    def _descend(self, state: State, why: str) -> None:
        assert self.way is not None
        self.leg = len(self.way.legs)
        p = self.way.place
        end = (p[0], p[1], min(HANDOVER, p[2]))
        self._enter(state, why)
        self._begin_leg(p, end, max(0.0, p[2] - HANDOVER) / self.cfg.down_speed)
        self._waiting = None

    def _descending(self) -> None:
        assert self.way is not None and self._on is not None
        p = self.way.place
        off = math.dist(self._pos[:2], p[:2])
        low = self._pos[2] <= HANDOVER + self.cfg.low
        why = ''
        if self._closed is not None:                                                # row 12
            why = self._closed[1] or 'found closed'
        elif off >= self.cfg.off_line:
            why = f'{off:.1f} m off the line of the column'
        elif not low and not self.asking and self._waiting is None:
            why = self._stuck()
        if why:
            self._close_column(p)
            self._failed(f'the descent at N {p[0]:.1f} E {p[1]:.1f} stopped at '
                         f'{self._pos[2]:.1f} m: {why}')
            return
        if self.asking:                                                             # row 11
            return
        if self._waiting is not None:                                               # row 13
            waited = self._now - self._waiting
            if not self._checked_within() and waited < self.cfg.late:
                return
            self._waiting = None
            self._on.shift(waited)
            self._note('stood', seconds=waited)
        elif not self._checked_within():
            if not self.waited:
                self.waited, self._waiting, self._hold = True, self._now, self._pos
                self._say(f'no check of the column for {self.cfg.fresh:.0f} s: standing')
                self._note('waiting')
                return
        if not self._checked_within() and not self.silent_descent:
            self.silent_descent = True
            self._say('the keeper is silent, nothing was found in the column: on down')
            self._note('silent')
        if low:                                                                     # row 11
            self.asking = True
            self._hold = (p[0], p[1], self._pos[2])
            self._say(f'at {self._pos[2]:.1f} m over the place: PX4 to land')
            self._note('land')

    # -- the way back (rows 14 to 18) ---------------------------------------------------------

    def _go_back(self, why: str) -> None:
        self.way, self._on, self.asking, self._waiting = None, None, False, None
        self.back = _joined(self._pos, self.back, self.cfg.same_point)
        length = sum(math.dist(a, b) for a, b in zip([self._pos] + self.back, self.back))
        self._enter(State.BACK, f'{why}: back the way it came, {len(self.back)} leg(s) and '
                                f'{length:.0f} m')
        self._note('back', points=list(self.back))
        self._at_point(self._pos)

    def _at_point(self, point: Point3) -> None:
        """Begin to stand at a point of the way back."""
        self._hold, self._since, self._on = point, self._now, None
        self._since_link = self._link
        self._turn += 1

    def _check_here(self) -> Optional[ReturnCheck]:
        """Return the return check made while the drone stands here, if one came."""
        back = self.board.back
        if (back is not None and back.at >= self._since_link
                and math.dist(back.position, self._hold) <= self.cfg.stand_within):
            return back
        return None

    def _back(self) -> None:
        if self._on is not None:
            self._on_leg_back()
            return
        check = self._check_here()
        if not self.back:                                    # over the takeoff point
            why = self.record.forbids_home((*self._hold[:2], self._pos[2]))
            if why:                                                                 # row 18
                self.asking = False
                self._no_safe_way(f'not landing at the takeoff point: {why}', check)
                return
            if not self.asking and (check is not None or self._wait_over()):        # row 17
                self.asking = True
                self._say('back over the takeoff point: PX4 to land')
                self._note('land')
            return
        if check is None and not self._wait_over():
            return
        if (check is not None and check.column and not self.back_tried                # row 14
                and self._link - check.at < self.cfg.fresh
                and not self.record.forbids(self._hold, (*self._hold[:2], 0.0))):
            self.back_tried = True
            self._own += 1
            self.way = Way(self.stop, -self._own, self._hold, (), 0.0, check.at)
            self._checked, self._route_at = check.at, -math.inf
            self._descend(State.BACK_DESCENDING, 'a good column on the way back')
            return
        a, b = self._hold, self.back[0]
        why = self.record.forbids_return(a, b)
        if why:                                                                     # row 16
            self._no_safe_way(f'the leg ahead is closed: {why}', check)
            return
        self._begin_leg(a, b)                                                       # row 15
        self._note('leg', leg=len(self.back), end=b)

    def _wait_over(self) -> bool:
        """Tell whether the wait for a check at a point of the way back has ended (4.4)."""
        if self.missed:
            return True
        if self._now - self._since >= self.cfg.late:
            self.missed = True
            self._note('missed')
            return True
        return False

    def _on_leg_back(self) -> None:
        leg = self._on
        assert leg is not None
        reached = self._reached()
        why = self.record.forbids_return(_nearest(leg.start, leg.end, self._pos), leg.end)
        if why:                                                                     # row 16
            self._no_safe_way(f'the leg it is on is closed ahead: {why}', None)
            return
        stuck = '' if reached else self._stuck()
        if stuck:                                                                   # row 16
            self.record = self.record.close_stretch(leg.start, leg.end, self._pos)
            self._note('stretch', start=leg.start, end=leg.end)
            self._no_safe_way(f'a leg of the way back cannot be flown: {stuck}', None)
            return
        if reached:
            self.back.pop(0)
            self._at_point(leg.end)

    def _no_safe_way(self, why: str, check: Optional[ReturnCheck]) -> None:
        """Row 16 and row 18: the way back is cut short of the ground."""
        below = '' if check is None else (' The keeper finds the column below good.'
                                          if check.column else f' Below: {check.why}.')
        self._stop_at(self._pos, self._now)
        self._enter(State.NO_WAY, f'{why}.{below}')
        self._say(f'no safe way is known: holding at N {self._pos[0]:.1f} E {self._pos[1]:.1f} '
                  f'alt {self._pos[2]:.1f}')

    def _awaiting(self) -> None:
        """Row 21: nothing but the one setpoint."""

    _ROWS = {State.STOPPING: _stopping, State.NO_WAY: _no_way,
             State.FLYING: _flying, State.LAST_FLYING: _flying,
             State.WAITING: _waiting_for_check,
             State.DESCENDING: _descending, State.BACK_DESCENDING: _descending,
             State.LAST_DESCENDING: _descending,
             State.BACK: _back, State.AWAIT_TAKEOVER: _awaiting}

    # -- the setpoint -------------------------------------------------------------------------

    def _move(self) -> Move:
        """Return the setpoint of the state: what it flies to, or the point it holds."""
        c = self.cfg
        if self.asking:
            return Move(self._hold, c.level_speed, land=True)
        if self._on is None or self._waiting is not None:
            return Move(self._hold, c.level_speed)
        leg = self._on
        if self.state in DOWN:
            return Move(leg.end, c.down_speed, False)
        d = (leg.end[0] - leg.start[0], leg.end[1] - leg.start[1])
        return Move(leg.end, c.level_speed, False, d if math.hypot(*d) > 0.1 else None)


def _nearest(a: Point3, b: Point3, p: Point3) -> Point3:
    """Return the point of the leg a -> b nearest p."""
    d = [b[k] - a[k] for k in range(3)]
    dd = sum(v * v for v in d)
    t = 1.0 if dd < 1e-12 else min(1.0, max(0.0, sum((p[k] - a[k]) * d[k]
                                                     for k in range(3)) / dd))
    return tuple(a[k] + t * d[k] for k in range(3))


def _joined(here: Point3, points: Sequence[Point3], same: float) -> List[Point3]:
    """Return points with no leg shorter than same, seen from here; the last one stays."""
    out: List[Point3] = []
    prev = here
    for i, p in enumerate(points):
        if math.dist(prev, p) < same and (i + 1 < len(points) or not out):
            continue
        out.append(tuple(p))
        prev = p
    return out

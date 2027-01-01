# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
The mission after a sudden battery drop, against a keeper the test plays.

docs/designs/sudden-battery-drop.md: every row of the decision table (4.5) and every
other way out of each state, the ties, the chains, what an ordinary reason may no longer
do, and the choice among the keeper's ways. AC5, AC6, AC8a, AC15.
"""

import copy
from dataclasses import replace
import math
from typing import Callable, List, Optional, Sequence, Tuple

import pytest
from test_battery import expected
from wukong_flight.battery import ChargeReading, SuddenDrop
from wukong_flight.emergency import Emergency, State
from wukong_flight.mission import Command, Mission, MissionConfig, Phase, VehicleState
from wukong_flight.skills import Decide, GoTo, Hover, Land, Limits, ReturnHome, Takeoff
from wukong_flight.way_down import (Ask, Board, COLUMN, FLYING, from_line, NOTHING, RETURN,
                                    ReturnCheck, RouteCheck, STOP, WAY, Way, WayList)

DT = 0.05
STEADY = 1.0 / 1500.0             # of a full charge a second
Point = Tuple[float, float, float]
LIMITS = Limits(max_distance=100.0)


class Drone:
    """A vehicle that follows its setpoint at up to 4 m/s, and PX4 as far as it matters."""

    def __init__(self) -> None:
        self.s = VehicleState(t=0.0, connected=True, position_valid=True, preflight_ok=True,
                              battery=1.0, battery_t=0.0)
        self.commands: List[Tuple[float, Command]] = []
        self.setpoints: List[Tuple[float, object]] = []
        self.accepts = True               # PX4 takes the land command
        self.lost_lands = 0               # ... but this many get lost first
        self.held: Optional[Point] = None     # pressed against something: it does not move
        self.push = (0.0, 0.0)            # m it is pushed off its setpoint, level
        self.drain = STEADY
        self.charge = 1.0
        self.deaf = False                 # no battery sample comes
        self.sample = 0.0
        self.heard: List[Tuple[float, float]] = []      # every sample it sent

    @property
    def at(self) -> Point:
        """Return the position as north, east, altitude."""
        return (self.s.x, self.s.y, -self.s.z)

    def step(self, out) -> None:
        """Fly one tick of what the mission sent."""
        s = self.s
        for c in out.commands:
            self.commands.append((s.t, c))
            if c == Command.ENGAGE_OFFBOARD:
                s = replace(s, offboard=True)
            elif c == Command.ARM:
                s = replace(s, armed=True)
            elif c == Command.LAND:
                if self.lost_lands > 0:
                    self.lost_lands -= 1
                elif self.accepts:
                    s = replace(s, offboard=False, landing=True)
        x, y, z = s.x, s.y, s.z
        if out.setpoint is not None:
            self.setpoints.append((s.t, out.setpoint))
            if s.armed and s.offboard and self.held is None:
                sp = out.setpoint
                to = (sp.x + self.push[0], sp.y + self.push[1], sp.z)
                d = math.dist((x, y, z), to)
                k = min(1.0, 4.0 * DT / d) if d > 0 else 0.0
                x, y, z = (a + k * (b - a) for a, b in zip((x, y, z), to))
                s = replace(s, heading=sp.yaw, landed=False)
        if s.landing and not s.landed:
            z = min(0.0, z + 0.7 * DT)
            if z >= 0.0:
                s = replace(s, landed=True, armed=False, landing=False)
        speed = math.dist((x, y, z), (self.s.x, self.s.y, self.s.z)) / DT
        t = round(s.t + DT, 6)
        if s.armed:
            self.charge -= self.drain * DT
        if not self.deaf and t - self.sample >= 1.0 - 1e-9:
            self.sample = t
            s = replace(s, battery=max(0.0, self.charge), battery_t=t)
            self.heard.append((t, s.battery))
        self.s = replace(s, t=t, x=x, y=y, z=z, speed=speed)


class Keeper:
    """The keeper as the test plays it: what it answers is set by the test, and when."""

    def __init__(self, mission: Mission) -> None:
        self.board = mission.board
        self.mission = mission
        self.every = 0.5
        self.next = 0.0
        self.turn = -1
        self.silent = False
        self.lists: Callable[[Ask], Optional[Tuple[List[Way], bool]]] = lambda a: ([], True)
        self.closed: Callable[[Ask], Optional[int]] = lambda a: None
        self.found: Callable[[Ask], Sequence[Point]] = lambda a: ()
        self.column: Callable[[Ask], bool] = lambda a: False
        self.asks: List[Ask] = []

    def step(self) -> None:
        """Answer, if a round is due."""
        ask = self.board.ask
        if ask is None or ask.want == FLYING:
            return
        now = ask.at
        if self.silent or (now < self.next - 1e-9 and ask.turn == self.turn):
            return
        self.next, self.turn = now + self.every, ask.turn
        self.asks.append(ask)
        self.answer(ask)

    def answer(self, ask: Ask) -> None:
        """Put the answer to ask on the board now."""
        if ask.want == STOP:
            got = self.lists(ask)
            if got is not None:
                self.board.ways = WayList(ask.stop, ask.start, tuple(got[0]), got[1], ask.at)
        elif ask.want == WAY:
            part = self.closed(ask)
            self.board.route = RouteCheck(ask.way.stop, ask.way.number, ask.at, ask.position,
                                          part, '' if part is None else 'a box')
        self.board.back = ReturnCheck(ask.at, ask.position, tuple(self.found(ask)),
                                      ask.want == RETURN and self.column(ask))


def way(ask: Ask, *legs: Point, number: int = 1, seconds: Optional[float] = None,
        **fields: object) -> Way:
    """Return a way from the stop asked about through legs, at its height unless said."""
    pts = [ask.start] + [(p[0], p[1], ask.start[2]) if len(p) == 2 else p for p in legs]
    t = sum(math.dist(a, b) / 3 + 2 for a, b in zip(pts, pts[1:])) + 8.0
    return Way(ask.stop, number, ask.start, tuple(pts[1:]), t if seconds is None else seconds,
               ask.at, **fields)


class Flight:
    """A mission flown to a sudden drop, and on from there tick by tick."""

    def __init__(self, plan: Sequence[object], config: MissionConfig = MissionConfig()) -> None:
        self.m = Mission(plan, config, LIMITS)
        self.d = Drone()
        self.k = Keeper(self.m)
        self.states: List[Tuple[float, State]] = []
        self.events: List[Tuple[float, str]] = []
        self.path: List[Point] = []
        self.outs: List[object] = []
        self.first_flying: Optional[float] = None

    @property
    def e(self):
        """Return the emergency, once there is one."""
        return self.m.emergency

    @property
    def state(self) -> Optional[State]:
        """Return its state."""
        return None if self.e is None else self.e.state

    def tick(self) -> object:
        """Run one tick: the mission's step, the vehicle, then the keeper."""
        out = self.m.step(self.d.s)
        if self.first_flying is None and self.m.phase == Phase.RUNNING:
            self.first_flying = self.d.s.t
        if self.e is not None and (not self.states or self.states[-1][1] != self.e.state):
            self.states.append((self.d.s.t, self.e.state))
        self.events += [(self.d.s.t, x) for x in out.events]
        self.outs.append(out)
        self.d.step(out)
        self.path.append(self.d.at)
        self.k.step()
        return out

    def until(self, done: Callable[[], bool], seconds: float = 200.0) -> 'Flight':
        """Tick until done(); fail if it takes longer than seconds."""
        for _ in range(int(seconds / DT)):
            if done():
                return self
            self.tick()
        raise AssertionError(f'not within {seconds} s; state {self.state}, phase {self.m.phase}, '
                             f'at {self.d.at}, {self.events[-6:]}')

    def run(self, seconds: float) -> 'Flight':
        """Tick for seconds."""
        for _ in range(int(round(seconds / DT))):
            self.tick()
        return self

    def to(self, state: State, seconds: float = 100.0) -> 'Flight':
        """Tick until the emergency is in state."""
        return self.until(lambda: self.state == state, seconds)

    def drop(self, much: float = 0.4) -> 'Flight':
        """Take much of the charge at once, and tick until the mission has confirmed it."""
        self.d.charge -= much
        return self.until(lambda: self.e is not None, 4.0)

    def went(self) -> List[State]:
        """Return the states passed through, in order."""
        return [s for _, s in self.states]

    def lands(self, since: float = 0.0) -> List[float]:
        """Return when PX4 was asked to land, from since on."""
        return [t for t, c in self.d.commands if c == Command.LAND and t >= since]


OUT = [Takeoff(6.0), GoTo(0.0, 30.0, 6.0), GoTo(30.0, 30.0, 6.0), Hover(50.0), ReturnHome()]


def on_second_leg(plan: Sequence[object] = OUT, north: float = 15.0) -> Flight:
    """Return a flight on the second leg of plan, north m along it, the detector ready."""
    f = Flight([plan[0], plan[1], Hover(20.0), *plan[2:]])
    return f.until(lambda: f.d.at[0] >= north and f.d.at[1] > 29.0)


def stopped(lists: Callable[[Ask], Tuple[List[Way], bool]], **answers: object) -> Flight:
    """Return a flight at the tick a drop is confirmed, the keeper answering as said."""
    f = on_second_leg()
    f.k.lists = lists
    for name, value in answers.items():
        setattr(f.k, name, value)
    return f.drop(MUCH)


def east(a: Ask, m: float = 9.0) -> Point:
    """Return the point m east of the stop."""
    return (a.start[0], a.start[1] + m, a.start[2])


def one_leg(a: Ask) -> Tuple[List[Way], bool]:
    """Return a list with one way: a leg east, then down."""
    return [way(a, east(a))], True


def right_below(a: Ask) -> Tuple[List[Way], bool]:
    """Return a list whose way is the column at the stop."""
    return [way(a)], True


MUCH = 0.4          # how much of a charge is gone at once, in the flights below


def flying() -> Flight:
    """Return a flight on the leg of a way."""
    return stopped(one_leg).to(State.FLYING)


def descending() -> Flight:
    """Return a flight going down the column of a way."""
    return stopped(right_below).to(State.DESCENDING)


def going_back(**answers: object) -> Flight:
    """Return a flight on its way back: nothing within reach may be landed on."""
    return stopped(lambda a: ([], True), **answers).to(State.BACK)


# -- the rows of 4.5 --------------------------------------------------------------------------

def test_row1_the_ordinary_budget_goes_home_with_no_drop() -> None:
    """A charge that runs low without falling: the ordinary return, and no emergency."""
    f = on_second_leg()
    f.d.drain = 0.006                    # a pack of 167 s: no drop by the rule
    f.until(lambda: f.m.finished, 400)
    assert f.e is None and f.m.phase == Phase.DONE
    assert any('back the way it came' in e or "plan's own way home" in e for _, e in f.events)


@pytest.mark.parametrize('when', ['on a leg', 'stationary', 'deciding', 'holding',
                                  'backing out', 'homebound'])
def test_row2_wherever_the_drop_is_confirmed_it_stops_there(when: str) -> None:
    """In each listed phase: Stopping where it is, no command, the stop told to the keeper."""
    if when == 'on a leg':
        f = on_second_leg()
    elif when == 'stationary':
        f = Flight([Takeoff(6.0), GoTo(0.0, 30.0, 6.0), Hover(60.0), ReturnHome()])
        f.until(lambda: isinstance(f.m.plan[f.m.index], Hover)).run(20.0)
    elif when == 'deciding':
        f = Flight([Takeoff(6.0), GoTo(0.0, 30.0, 6.0), Hover(15.0), Decide('next'),
                    ReturnHome()])
        f.until(lambda: any(o.decide for o in f.outs)).run(2.0)
    elif when == 'holding':
        f = Flight([Takeoff(6.0), GoTo(0.0, 30.0, 6.0), Hover(15.0), GoTo(30.0, 30.0, 6.0),
                    ReturnHome()], MissionConfig(time_out_at_leg=2))
        f.until(lambda: f.m.phase == Phase.HOLD).run(5.0)
    elif when == 'backing out':
        f = Flight([Takeoff(6.0), GoTo(0.0, 30.0, 6.0), Hover(15.0), GoTo(30.0, 30.0, 6.0),
                    Hover(60.0), ReturnHome()], MissionConfig(time_out_at_leg=2,
                                                              handover_wait=2.0))
        f.until(lambda: f.m.backing_out).run(2.0)
    else:
        f = Flight([Takeoff(6.0), GoTo(0.0, 30.0, 6.0), Hover(20.0), GoTo(30.0, 30.0, 6.0),
                    ReturnHome()])
        f.until(lambda: isinstance(f.m.plan[f.m.index], ReturnHome) and f.d.at[0] < 25.0)
    f.k.silent = True
    f.drop()
    at = f.path[-2]
    assert f.state == State.STOPPING and f.m.phase == Phase.EMERGENCY
    assert f.outs[-1].commands == [] and not f.outs[-1].decide
    sp = f.outs[-1].setpoint
    assert math.dist((sp.x, sp.y, -sp.z), at) < 1e-6
    ask = f.m.board.ask
    assert ask.want == STOP and ask.stop == 1 and math.dist(ask.start, at) < 1e-6
    f.run(1.0)
    assert math.dist(f.d.at, at) < 0.3                       # and there it stays
    assert not f.lands()


def test_row2_the_stop_holds_the_heading_it_finds() -> None:
    """
    Turning takes lift: a stop amid a turn does not go on with it (20261224-031402).

    The budget had turned the drone about a second before; stopping, it turned on, and sank
    from 7.6 m to 6.0 m over the roof. It holds the heading as far as it was sent.
    """
    f = Flight([Takeoff(6.0), GoTo(0.0, 30.0, 6.0, (0.0, 50.0)), Hover(20.0),
                GoTo(-20.0, 30.0, 6.0, (-20.0, 10.0)), ReturnHome()])
    f.until(lambda: isinstance(f.m.plan[f.m.index], Hover)).run(19.0)
    turned = f.d.s.heading
    f.until(lambda: abs(math.remainder(f.d.s.heading - turned, math.tau)) > 0.5)
    f.k.silent = True
    f.drop(MUCH)
    before, heading = (o.setpoint.yaw for o in f.outs[-2:])
    assert 0.5 < abs(math.remainder(heading - turned, math.tau)) < 2.8       # amid the turn
    assert heading == before
    f.run(1.0)
    assert f.state == State.STOPPING and f.d.s.heading == heading
    assert len({o.setpoint.yaw for o in f.outs[-20:]}) == 1


@pytest.mark.parametrize('made,along', [
    (lambda: flying(), math.pi / 2), (lambda: going_back(), -math.pi)])
def test_a_leg_is_looked_along_and_never_turned_to_at_once(made: Callable[[], Flight],
                                                           along: float) -> None:
    """The heading sent turns at 45 degrees a second at most, from the drop to the ground."""
    f = made()
    since = f.states[0][0]
    f.until(lambda: abs(math.remainder(f.d.s.heading - along, math.tau)) < 0.02, 10.0)
    f.until(lambda: f.m.finished)
    yaws = [sp.yaw for t, sp in f.d.setpoints if t >= since]
    turned = [abs(math.remainder(b - a, math.tau)) for a, b in zip(yaws, yaws[1:])]
    assert 0.0 < max(turned) <= math.radians(45.0) * DT + 1e-6


def test_row3_the_soonest_way_is_taken_standing() -> None:
    """Of a list for this stop: the soonest, not before the drone stands."""
    f = stopped(lambda a: ([way(a, east(a, 6.0), number=1, seconds=20.0),
                            way(a, east(a, -6.0), number=2, seconds=12.0)], True))
    f.to(State.FLYING)
    assert f.e.way.number == 2
    f.to(State.DESCENDING).until(lambda: f.m.finished)
    assert f.m.phase == Phase.DONE and f.state == State.LANDING
    place = f.e.begun[0].place
    assert math.dist(f.d.at[:2], place[:2]) < 0.3 and f.e.came_by == 'a way down'


def test_row3_a_place_right_below_is_gone_down_at_once() -> None:
    """With no leg: Descending, 1 m/s to 1.5 m, then PX4."""
    f = stopped(right_below).to(State.DESCENDING)
    t0 = f.d.s.t
    f.until(lambda: bool(f.lands()))
    assert State.FLYING not in f.went()
    assert abs((f.d.s.t - t0) - 4.4) < 1.0 and f.d.at[2] < 1.7


def test_row4_a_whole_list_with_no_way_goes_back_at_once() -> None:
    """Not after 5 s: the search was whole."""
    f = going_back()
    assert f.states[1][0] - f.states[0][0] < 1.0


@pytest.mark.parametrize('lack', ['no list', 'not whole', 'another stop', 'moving', 'too old',
                                  'climbs'])
def test_row5_no_way_taken_in_5_s_goes_back(lack: str) -> None:
    """Whatever it is that lacks."""
    f = on_second_leg()
    if lack == 'no list':
        f.k.lists = lambda a: None
    elif lack == 'not whole':
        f.k.lists = lambda a: ([], False)
    elif lack == 'another stop':
        f.k.lists = lambda a: ([replace(way(a, east(a)), stop=a.stop + 5)], True)
    elif lack == 'climbs':
        f.k.lists = lambda a: ([way(a, (a.start[0], a.start[1] + 9, a.start[2] + 2))], True)
    elif lack == 'moving':
        f.k.lists = one_leg
        f.d.push = (0.8, 0.0)
    f.drop()
    if lack == 'too old':
        t = f.d.s.t - 3.0
        ask = f.m.board.ask
        f.k.silent = True
        f.m.board.ways = WayList(ask.stop, ask.start, (way(ask, east(ask)),), True, t)
    f.to(State.BACK, 6.0)
    took = f.states[1][0] - f.states[0][0]
    assert abs(took - 5.0) < 0.11, took


@pytest.mark.parametrize('last', [False, True])
def test_row6_leg_after_leg_then_down(last: bool) -> None:
    """Flying and LastFlying: the next leg at each end, the descent over the place."""
    def two(a: Ask) -> Tuple[List[Way], bool]:
        return [way(a, east(a, 6.0), (a.start[0] + 6.0, a.start[1] + 6.0))], True
    f = last_way(two) if last else stopped(two)
    f.to(State.LAST_FLYING if last else State.FLYING)
    turn = f.e.way.legs[0]
    f.to(State.LAST_DESCENDING if last else State.DESCENDING)
    assert min(math.dist(p, turn) for p in f.path) < 0.5
    f.until(lambda: f.m.finished)
    assert f.m.phase == Phase.DONE


def last_way(lists: Callable[[Ask], Tuple[List[Way], bool]]) -> Flight:
    """Return a flight in NoWay whose keeper gives lists for that point, and none before."""
    return stopped(lambda a: lists(a) if a.stop > 1 else ([], True),
                   found=lambda a: [(5.0, 30.0, 6.0)]).to(State.NO_WAY)


@pytest.mark.parametrize('failure', [1, 2, 3])
@pytest.mark.parametrize('how', ['closed leg', 'closed column', 'cannot be flown'])
def test_row7_a_way_that_fails_stops_the_drone(how: str, failure: int) -> None:
    """After the first and second failure another way is looked for, after the third not."""
    f = flying()
    for n in range(1, failure + 1):
        f.to(State.FLYING)
        f.run(1.0)
        w = f.e.way
        if how == 'cannot be flown':
            f.d.held = f.d.at
        else:
            f.k.closed = lambda a, p=(0 if how == 'closed leg' else COLUMN): p
        f.until(lambda: f.state != State.FLYING, 8.0)
        f.d.held, f.k.closed = None, (lambda a: None)
        if n < 3:
            assert f.state == State.STOPPING and f.e.stop == n + 1
        else:
            assert f.state == State.BACK
        rec = f.e.record
        assert len(rec.columns) == (how == 'closed column')
        assert len(rec.stretches) == (how == 'cannot be flown')
        if how == 'closed column':
            assert rec.columns[-1].north == w.place[0] and rec.columns[-1].below > 5.9
        f.k.lists = lambda a, k=n: ([way(a, east(a, 4.0 * (-1) ** k * 2), number=k + 1)], True)
        if n < failure:
            f.e.record = replace(rec, columns=(), stretches=())        # to fail once more
    assert len(f.e.begun) == failure


def test_row7_the_last_way_that_fails_ends_in_await_takeover() -> None:
    """From LastFlying there is no other."""
    f = last_way(one_leg).to(State.LAST_FLYING).run(1.0)
    f.k.closed = lambda a: 0
    f.to(State.AWAIT_TAKEOVER, 2.0)


def test_row8_and_9_the_keeper_late_once_is_waited_for() -> None:
    """No check for 2 s: hold on the leg; a check within 1 s: on along the same way."""
    f = flying().run(0.3)
    f.k.silent = True
    f.to(State.WAITING, 3.0)
    at = f.d.at
    f.run(0.6)
    assert math.dist(f.d.at, at) < 0.3
    f.k.silent = False
    f.to(State.FLYING, 1.0)
    assert f.e.stop == 1 and len(f.e.begun) == 1
    f.until(lambda: f.m.finished)
    assert f.e.came_by == 'a way down'


@pytest.mark.parametrize('failures', [0, 1, 2])
def test_row9_the_check_it_waited_for_says_closed(failures: int) -> None:
    """As row 7: another way while a failure is left, the way back after the third."""
    f = flying().run(0.3)
    f.e.failures = failures
    f.k.silent = True
    f.to(State.WAITING, 3.0)
    f.k.silent, f.k.closed = False, lambda a: COLUMN
    f.until(lambda: f.state != State.WAITING, 1.0)
    assert f.state == (State.BACK if failures == 2 else State.STOPPING)
    assert len(f.e.record.columns) == 1


def test_row10_no_check_in_1_s_goes_back() -> None:
    """The wait is 1 s, not more."""
    f = flying().run(0.3)
    f.k.silent = True
    f.to(State.WAITING, 3.0).to(State.BACK, 1.2)


def test_row8_a_keeper_late_again_is_not_waited_for() -> None:
    """The wait was used: straight to the way back."""
    f = flying()
    f.e.waited = True
    f.k.silent = True
    f.to(State.BACK, 3.0)
    assert State.WAITING not in f.went()


@pytest.mark.parametrize('used', [False, True])
@pytest.mark.parametrize('answer', [None, 'good', 'closed'])
def test_row8_the_last_way_waits_in_itself(used: bool, answer: Optional[str]) -> None:
    """LastFlying: its one wait, if it is left; then AwaitTakeover."""
    f = last_way(one_leg).to(State.LAST_FLYING)
    f.e.waited = used
    f.k.silent = True
    f.until(lambda: f.state != State.LAST_FLYING or f.e.waited and not used, 3.0)
    if used:
        assert f.state == State.AWAIT_TAKEOVER
        return
    if answer:
        f.run(0.3)
        f.k.silent, f.k.closed = False, (lambda a: 0 if answer == 'closed' else None)
        f.run(0.6)
    else:
        f.run(1.2)
    assert f.state == (State.LAST_FLYING if answer == 'good' else State.AWAIT_TAKEOVER)


def down_in(state: State, seconds: float = 1.0) -> Flight:
    """Return a flight seconds into each of the three descents."""
    if state == State.DESCENDING:
        f = descending()
    elif state == State.LAST_DESCENDING:
        f = last_way(right_below).to(state)
    else:
        f = going_back(column=lambda a: a.position[0] < 1.0).to(state, 60.0)
    return f.run(seconds)


DESCENTS = [State.DESCENDING, State.BACK_DESCENDING, State.LAST_DESCENDING]
AFTER = {State.DESCENDING: State.STOPPING, State.BACK_DESCENDING: State.BACK,
         State.LAST_DESCENDING: State.AWAIT_TAKEOVER}


@pytest.mark.parametrize('state', DESCENTS)
def test_row11_px4_is_asked_at_1_5_m_until_it_lands(state: State) -> None:
    """The command every second and the setpoint held, in the same state, until PX4 lands."""
    f = down_in(state)
    f.d.lost_lands = 3
    f.until(lambda: len(f.lands()) == 3)
    assert f.state == state
    asked = f.lands()
    assert all(abs(b - a - 1.0) < 0.06 for a, b in zip(asked, asked[1:]))
    f.until(lambda: f.m.finished)
    assert f.state == State.LANDING and f.m.phase == Phase.DONE


@pytest.mark.parametrize('how', ['closed', 'off the line', 'stuck', 'closed while asked'])
@pytest.mark.parametrize('state', DESCENTS)
def test_row12_a_descent_stops_for_good_where_it_is(state: State, how: str) -> None:
    """Closed or not to be flown: no lower there, and what is next by the state."""
    f = down_in(state)
    if how == 'closed while asked':
        f.d.lost_lands = 100
        f.until(lambda: len(f.lands()) == 2)
    if how == 'off the line':
        f.d.push = (0.6, 0.0)
    elif how == 'stuck':
        f.d.held = f.d.at
    else:
        f.k.closed = lambda a: COLUMN
    f.k.lists = lambda a: ([], True)
    f.until(lambda: f.state != state, 7.0)
    low, t = f.d.at[2], f.d.s.t
    f.d.push, f.d.held, f.k.closed = (0.0, 0.0), None, (lambda a: None)
    assert f.state == AFTER[state]
    c = f.e.record.columns[-1]
    assert abs(c.below - low) < 0.1
    f.run(8.0)
    assert min(p[2] for p in f.path[-160:] if math.hypot(p[0] - c.north, p[1] - c.east) < 2.0
               ) > low - 0.35
    assert not f.lands(since=t)


@pytest.mark.parametrize('used', [False, True])
@pytest.mark.parametrize('state', DESCENTS)
def test_row13_a_silent_keeper_does_not_stop_a_descent(state: State, used: bool) -> None:
    """It stands 1 s, if the keeper was not waited for before, and goes on down."""
    f = down_in(state, 0.2)
    f.e.waited = used
    f.k.silent = True
    f.until(lambda: f.m.finished, 30.0)
    zs = [p[2] for p in f.path if p[2] > 1.7]
    still = sum(abs(a - b) < 1e-6 and a < 5.9 for a, b in zip(zs, zs[1:])) * DT
    assert (0.7 < still < 1.4) if not used else still < 0.3, still
    assert f.m.phase == Phase.DONE and f.state == State.LANDING


@pytest.mark.parametrize('state', DESCENTS)
def test_row13_a_late_check_still_has_its_veto(state: State) -> None:
    """Going down with nobody looking, a check that comes and says closed stops it."""
    f = down_in(state, 0.2)
    f.k.silent = True
    f.until(lambda: f.e.silent_descent, 6.0)
    f.k.silent, f.k.closed = False, lambda a: COLUMN
    f.k.lists = lambda a: ([], True)
    f.until(lambda: f.state != state, 0.7)
    assert f.state == AFTER[state] and len(f.e.record.columns) == 1


def test_row14_down_a_good_column_on_the_way_back_once() -> None:
    """At a point short of home, on a check made while standing there; not a second time."""
    f = going_back(column=lambda a: a.position[0] < 1.0 and a.position[1] > 20)
    f.to(State.BACK_DESCENDING, 40.0)
    assert math.dist(f.d.at[:2], (0.0, 30.0)) < 0.6
    f.k.closed = lambda a: COLUMN
    f.to(State.BACK, 3.0)
    f.k.closed, f.k.column = (lambda a: None), (lambda a: True)
    f.until(lambda: f.m.finished, 60.0)
    assert f.went().count(State.BACK_DESCENDING) == 1
    assert math.hypot(*f.d.at[:2]) < 0.5 and f.e.came_by == 'the way back'


def test_row14_no_second_descent_at_a_later_point() -> None:
    """One descent on the way back failed: a good column at the next point is not tried."""
    d = Direct(trail=((0.0, 30.0, 6.0), (0.0, 0.0, 6.0))).go(State.BACK_DESCENDING)
    d.tick(closed=COLUMN)
    assert d.e.state == State.BACK
    d.tick(column=False)
    d.tick((0.0, 30.0, 6.0))
    d.tick(column=True)
    assert d.e.state == State.BACK and d.moves[-1].to == (0.0, 0.0, 6.0)


@pytest.mark.parametrize('silent', [False, True])
def test_row15_leg_by_leg_after_the_check_or_the_wait(silent: bool) -> None:
    """Each leg once its check came, or 1 s after getting there; missed once, no more waits."""
    f = going_back()
    f.k.silent = silent
    f.until(lambda: f.m.finished, 90.0)
    assert f.went()[1:] == [State.BACK, State.LANDING]
    marks = [i for i, p in enumerate(f.path) if math.dist(p, (0.0, 30.0, 6.0)) < 0.3]
    assert marks and math.hypot(*f.d.at[:2]) < 0.5
    legs = [n for t, n in notes(f) if n['what'] == 'leg']
    assert [n['end'] for n in legs] == [(0.0, 30.0, 6.0), (0.0, 0.0, 6.0)]
    assert len([1 for _, n in notes(f) if n['what'] == 'missed']) == (1 if silent else 0)


def notes(f: Flight) -> List[Tuple[int, dict]]:
    """Return what the emergency noted for the trace, by the number of the tick."""
    return [(i, x) for i, o in enumerate(f.outs) for k, x in o.records if k == 'emergency']


@pytest.mark.parametrize('how', ['before it', 'on it', 'cannot be flown'])
def test_row16_the_leg_ahead_closed_ends_in_no_way(how: str) -> None:
    """The record blocks the next leg, or the one it is on, or it cannot be flown."""
    f = going_back()
    if how == 'before it':
        f.k.found = lambda a: [(0.0, 12.0, 6.0)]
        f.to(State.NO_WAY, 30.0)
        assert math.dist(f.d.at, (0.0, 30.0, 6.0)) < 0.6
    elif how == 'on it':
        f.until(lambda: f.d.at[0] < 0.3 and f.d.at[1] < 25.0, 30.0)
        f.k.found = lambda a: [(0.0, 5.0, 6.0)]
        f.to(State.NO_WAY, 1.0)
        assert f.d.at[1] > 20.0
    else:
        f.until(lambda: f.d.at[0] < 0.3 and f.d.at[1] < 25.0, 30.0)
        f.d.held = f.d.at
        f.to(State.NO_WAY, 6.0)
        assert len(f.e.record.stretches) == 1
    assert f.m.board.ask.want == STOP


def test_row17_px4_lands_it_over_the_takeoff_point_from_there() -> None:
    """From the return's height, no flown descent."""
    f = going_back()
    f.until(lambda: bool(f.lands()), 60.0)
    assert f.d.at[2] > 5.5 and math.hypot(*f.d.at[:2]) < 0.6
    f.until(lambda: f.m.finished, 30.0)
    assert f.state == State.LANDING


@pytest.mark.parametrize('when', ['before', 'while asked'])
def test_row18_no_landing_on_a_takeoff_column_seen_occupied(when: str) -> None:
    """Not asked for, or asked for no more: NoWay."""
    f = going_back()
    if when == 'before':
        f.k.found = lambda a: [(0.3, 0.0, 2.0)]
        f.to(State.NO_WAY, 60.0)
        assert not f.lands() and math.hypot(*f.d.at[:2]) < 0.6
    else:
        f.d.lost_lands = 100
        f.until(lambda: len(f.lands()) == 2, 60.0)
        f.k.found = lambda a: [(0.3, 0.0, 2.0)]
        f.to(State.NO_WAY, 1.0)
        n = len(f.lands())
        f.run(6.5)
        assert len(f.lands()) == n


@pytest.mark.parametrize('below', [False, True])
def test_row19_the_last_way_is_taken_from_there(below: bool) -> None:
    """A list for that point within 5 s: LastFlying, or LastDescending right below."""
    f = last_way(right_below if below else one_leg)
    f.to(State.LAST_DESCENDING if below else State.LAST_FLYING, 5.0)
    f.until(lambda: f.m.finished, 60.0)
    assert f.e.came_by == 'the last way down'


@pytest.mark.parametrize('whole', [False, True])
def test_row20_no_last_way_awaits_takeover(whole: bool) -> None:
    """After 5 s, or at once where the search was whole."""
    f = last_way(lambda a: ([], whole))
    t = f.d.s.t
    f.to(State.AWAIT_TAKEOVER, 6.0)
    assert (f.d.s.t - t < 1.0) if whole else abs(f.d.s.t - t - 5.0) < 0.2


def awaiting() -> Flight:
    """Return a flight that awaits takeover."""
    return last_way(lambda a: ([], True)).to(State.AWAIT_TAKEOVER)


def test_row21_one_setpoint_and_nothing_else() -> None:
    """Whatever the keeper says by then."""
    f = awaiting()
    f.k.lists, f.k.column = right_below, (lambda a: True)
    f.run(0.1)
    n, t = len(f.outs), f.d.s.t
    f.run(70.0)
    assert not f.lands(since=t) and all(o.setpoint is not None for o in f.outs[n:])
    sent = {(o.setpoint.x, o.setpoint.y, o.setpoint.z) for o in f.outs[n:]}
    assert len(sent) == 1 and f.m.board.ask.want == NOTHING
    assert any('must be taken over' in e for _, e in f.events)


def test_the_takeoff_column_is_asked_about_to_the_end() -> None:
    """Whatever is left of the way back, the keeper is asked of what ends over home."""
    f = going_back()
    while not f.m.finished:
        ask = f.m.board.ask
        if ask is not None and f.state == State.BACK:
            assert ask.back and math.hypot(*ask.back[-1][:2]) < 0.6, f.d.at
        f.tick()
    assert f.state == State.LANDING


def test_row22_the_ground_is_the_end() -> None:
    """Landing, then done; the mission still says that it was not completed."""
    f = descending()
    f.until(lambda: f.m.finished, 30.0)
    assert f.m.phase == Phase.DONE and 'sudden battery drop' in f.m.failure


def to_the_end(f: Flight) -> Flight:
    """Return a flight flown on until the mission has finished."""
    return f.until(lambda: f.m.finished, 60.0)


def taken_over() -> Flight:
    """Return a flight whose pilot takes over on the leg of a way."""
    f = flying()
    f.d.s = replace(f.d.s, offboard=False)
    return f.run(0.2)


def failed_then_down() -> Flight:
    """Return a flight whose first way fails, down by the second, off the lot, unwatched."""
    f = flying()
    f.k.lists = lambda a: ([way(a, number=2, off_lot=True)], True)
    f.k.closed = lambda a: 0
    f.to(State.STOPPING, 5.0)
    f.k.closed = lambda a: None
    f.to(State.DESCENDING)
    f.k.silent = True
    return to_the_end(f)


@pytest.mark.parametrize('made, said', [
    (lambda: to_the_end(descending()), ['came down by a way down at N 1', 'E 30.']),
    (lambda: to_the_end(going_back()), ['came down by the way back at N ']),
    (lambda: to_the_end(going_back(column=lambda a: True)),
     ['came down by a checked column on the way back at N ']),
    (lambda: to_the_end(last_way(right_below)), ['came down by the last way down at N ']),
    (failed_then_down, ['came down by a way down at N ', ', off the lot; ',
                        '; a way failed: leg 1 of way 1 found closed: a box; ',
                        '; the keeper fell silent on the way down']),
    (taken_over, ['the emergency was cut short at N ']),
    (awaiting, ['the autonomous flight failed: no safe way left (', 'for a takeover']),
    (flying, ['the flight ended with the emergency at "flying", N '])])
def test_the_report_says_how_it_went(made: Callable[[], Flight], said: Sequence[str]) -> None:
    """One sentence for each end there is, and what went wrong on the way to it."""
    out = made().e.outcome()
    assert out.startswith(said[0]) and all(x in out for x in said[1:]), out
    assert ('a way failed' in out) == ('off the lot' in out) == ('silent' in out) == (
        made is failed_then_down), out


# -- the emergency by itself: every position, answer and clock is the test's ------------------

class Direct:
    """An Emergency stepped by hand, to put two events on one tick."""

    def __init__(self, trail: Sequence[Point] = ((0.0, 30.0, 6.0), (0.0, 0.0, 6.0)),
                 at: Point = (15.0, 30.0, 6.0)) -> None:
        self.board = Board()
        self.now, self.at = 100.0, at
        self.e = Emergency(self.board, tuple(trail), at, self.now)
        self.moves: List[object] = []

    def tick(self, at: Optional[Point] = None, dt: float = DT, speed: float = 0.0,
             ways: Optional[Sequence[Sequence[Point]]] = None, whole: bool = True,
             closed: Optional[int] = None, checked: bool = False,
             found: Sequence[Point] = (), column: Optional[bool] = None) -> object:
        """Step once: the drone at a point, and what the keeper has said by then."""
        self.now = round(self.now + dt, 6)
        self.at = self.at if at is None else at
        e, b = self.e, self.board
        if ways is not None:
            start = e.ask(self.now).start
            made = [Way(e.stop, 10 * e.stop + i, start, tuple(legs),
                        10.0 + i, self.now) for i, legs in enumerate(ways)]
            b.ways = WayList(e.stop, start, tuple(made), whole, self.now)
        if closed is not None or checked:
            b.route = RouteCheck(e.way.stop, e.way.number, self.now, self.at, closed, 'a box')
        if found or column is not None:
            b.back = ReturnCheck(self.now, self.at, tuple(found), bool(column))
        self.moves.append(e.step(self.now, self.now, self.at, speed))
        return self.moves[-1]

    def go(self, state: State) -> 'Direct':
        """Bring it to state by the keeper's answers alone."""
        last = state in (State.LAST_FLYING, State.LAST_DESCENDING, State.AWAIT_TAKEOVER)
        x, y, z = self.at
        leg, here = [(x, y + 9.0, z)], []
        if state in (State.FLYING, State.WAITING):
            self.tick(ways=[leg])
        elif state == State.DESCENDING:
            self.tick(ways=[here])
        elif state != State.STOPPING:
            self.tick(ways=[])
            assert self.e.state == State.BACK
            if state == State.BACK_DESCENDING:
                self.tick(column=True)
            elif state != State.BACK:
                self.tick(found=[(self.e.back[0][0] + 5.0, y, z)])
                assert self.e.state == State.NO_WAY
            if last:
                self.tick(ways={State.LAST_FLYING: [leg], State.LAST_DESCENDING: [here]}.get(
                    state, []))
        if state == State.WAITING:
            self.tick(dt=2.0)
        assert self.e.state == state, (self.e.state, self.e.events)
        return self


LEGS = [State.FLYING, State.LAST_FLYING]


@pytest.mark.parametrize('off', [False, True])
@pytest.mark.parametrize('state', DESCENTS)
def test_tie_1_5_m_and_a_finding(state: State, off: bool) -> None:
    """At 1.5 m the column is found closed, or the drone 0.5 m off it: no landing there."""
    d = Direct().go(state)
    x, y, _ = d.at
    d.tick((x, y, 2.0), checked=True)
    move = d.tick((x + 0.5 * off, y, 1.5), closed=None if off else COLUMN, checked=True)
    assert not any(m.land for m in d.moves) and move.to[2] == 1.5
    assert d.e.state == AFTER[state] and d.e.record.columns[-1].below == 1.5


@pytest.mark.parametrize('state', DESCENTS)
def test_tie_1_5_m_and_a_check_2_s_old(state: State) -> None:
    """The wait comes first; the landing after it."""
    d = Direct().go(state)
    x, y, _ = d.at
    d.tick((x, y, 3.0), checked=True)
    move = d.tick((x, y, 1.5), dt=2.0)
    assert not move.land and move.to == (x, y, 1.5) and d.e.waited
    d.tick(dt=0.9)
    assert not d.moves[-1].land
    assert d.tick(dt=0.2).land and d.e.state == state


@pytest.mark.parametrize('state', DESCENTS + [State.BACK])
def test_tie_a_lost_landing_command_and_a_finding(state: State) -> None:
    """Asked for, not landing yet, and then found closed: asked for no more."""
    if state == State.BACK:
        d = Direct(at=(0.0, 0.0, 6.0), trail=((0.0, 0.0, 6.0),)).go(state)
        assert d.tick(column=False).land
        d.tick()
        move = d.tick(found=[(0.2, 0.1, 3.0)])
        assert d.e.state == State.NO_WAY
    else:
        d = Direct().go(state)
        x, y, _ = d.at
        assert d.tick((x, y, 1.5), checked=True).land
        assert d.tick().land
        move = d.tick(closed=COLUMN)
        assert d.e.state == AFTER[state]
    assert not move.land and not d.e.asking
    d.board.route = None
    for _ in range(20):
        assert not d.tick(d.at).land


def asked_and_found(state: State) -> Flight:
    """Return a flight PX4 has not yet landed, a finding against its column just come."""
    if state == State.BACK:
        f = going_back(found=lambda a: ())
    else:
        f = down_in(state)
    f.d.accepts = False
    f.until(lambda: len(f.lands()) == 2, 60.0)
    return f


def find(f: Flight) -> None:
    """Put a finding against the column below on the board, for the next tick."""
    f.k.closed = lambda a: COLUMN
    if f.state == State.BACK:
        f.k.found = lambda a: [(0.3, 0.0, 2.0)]
    f.k.answer(f.m.board.ask)


@pytest.mark.parametrize('how', ['left offboard', 'disarmed', 'never taken'])
@pytest.mark.parametrize('state', DESCENTS + [State.BACK])
def test_tie_the_vehicle_lost_and_a_finding_while_a_landing_is_asked_for(state: State, how: str
                                                                         ) -> None:
    """Row 23 comes first (PR 83): a finding takes back no landing of a drone not its own."""
    control, f = asked_and_found(state), asked_and_found(state)
    if how == 'never taken':
        for x in (control, f):
            x.until(lambda: x.d.s.t - x.lands()[0] > x.m.config.land_confirm_timeout)
    else:
        find(control)                    # the same finding, the drone still the mission's
        out = control.tick()
        assert control.m.phase == Phase.EMERGENCY and out.setpoint is not None
        assert control.state == (State.NO_WAY if state == State.BACK else AFTER[state])
        f.d.s = replace(f.d.s, offboard=False, armed=how != 'disarmed')
    find(f)
    record = f.e.record
    outs = [f.tick() for _ in range(40)]
    assert all(o.setpoint is None and o.commands == [] for o in outs), outs[0]
    assert f.m.phase == Phase.ABORTED and f.state == State.TAKEN_OVER
    assert f.e.record is record and not f.e.failed       # nothing was decided on it
    assert {'left offboard': 'left offboard', 'disarmed': 'disarmed',
            'never taken': 'did not start landing'}[how] in f.m.failure


@pytest.mark.parametrize('how', ['closed', '2 s old'])
@pytest.mark.parametrize('state', LEGS)
def test_tie_a_legs_end_and_a_check(state: State, how: str) -> None:
    """Row 7 or 8 before the next leg or the descent."""
    d = Direct().go(state)
    end = d.e.way.legs[-1]
    d.tick((end[0], end[1] - 1.0, end[2]), checked=True)
    if how == 'closed':
        d.tick(end, closed=COLUMN)
        assert d.e.state == (State.STOPPING if state == State.FLYING else State.AWAIT_TAKEOVER)
        assert len(d.e.record.columns) == 1
    else:
        d.tick(end, dt=2.0)
        assert d.e.state == (State.WAITING if state == State.FLYING else State.LAST_FLYING)
        assert d.e.waited and d.moves[-1].to == end
    assert not d.e.asking and d.moves[-1].to[2] == end[2]


def test_tie_a_return_point_with_the_leg_blocked_and_a_good_column() -> None:
    """It comes down there: the column is looked at first."""
    d = Direct().go(State.BACK)
    d.tick(column=False)
    d.tick((0.0, 30.0, 6.0))
    d.tick(found=[(0.0, 12.0, 6.0)], column=True)
    assert d.e.state == State.BACK_DESCENDING


def test_tie_a_return_point_and_its_next_leg_said_occupied() -> None:
    """The leg is not begun."""
    d = Direct().go(State.BACK)
    d.tick(column=False)
    d.tick((0.0, 30.0, 6.0), found=[(0.0, 12.0, 6.0)])
    n = len(d.moves)
    for _ in range(30):
        d.tick()
    assert d.e.state == State.NO_WAY
    assert all(m.to == (0.0, 30.0, 6.0) for m in d.moves[n - 1:])


def test_tie_over_takeoff_and_its_column_said_occupied() -> None:
    """No landing command."""
    d = Direct().go(State.BACK)
    d.tick(column=False)
    d.tick((0.0, 30.0, 6.0))
    d.tick(column=False)
    d.tick((0.0, 0.0, 6.0), found=[(0.4, 0.0, 1.0)])
    for _ in range(30):
        d.tick()
    assert d.e.state == State.NO_WAY and not any(m.land for m in d.moves)


# -- the eight sequences of 6.4 ---------------------------------------------------------------

def test_chain_1_the_keeper_one_round_late() -> None:
    """On along the same way."""
    f = flying().run(0.3)
    way_ = f.e.way
    f.k.silent = True
    f.run(1.4)
    f.k.silent = False
    f.until(lambda: f.m.finished)
    assert f.e.begun == [way_] and State.WAITING not in f.went()
    assert f.e.came_by == 'a way down'


def test_chain_2_the_one_wait_is_used_in_a_descent() -> None:
    """A second loss of the checks, on a level leg, goes straight to the way back."""
    f = descending()
    f.k.silent = True
    f.until(lambda: f.e.waited, 3.0)
    f.k.silent, f.k.closed = False, (lambda a: COLUMN)
    f.k.lists = lambda a: ([way(a, east(a), number=2)], True)
    f.to(State.STOPPING, 1.0)
    f.k.closed = lambda a: None
    f.to(State.FLYING, 3.0).run(0.6)
    f.k.silent = True
    f.to(State.BACK, 3.0)
    assert State.WAITING not in f.went()


def test_chain_3_the_first_leg_away_fails_and_another_is_taken() -> None:
    """The second way leads off another way than the leg that could not be flown."""
    f = stopped(lambda a: ([way(a, east(a, 6.0), number=1, away=True)], True)).to(State.FLYING)
    f.run(0.5)
    f.d.held = f.d.at
    f.k.lists = lambda a: ([way(a, east(a, 6.0), number=2, seconds=9.0, away=True),
                            way(a, (a.start[0] - 7.0, a.start[1]), number=3, away=True)], True)
    f.until(lambda: f.e.stop == 2, 8.0)
    f.d.held = None
    f.to(State.FLYING, 3.0)
    assert f.e.way.number == 3
    f.until(lambda: f.m.finished)
    assert f.m.phase == Phase.DONE


def test_chain_4_several_ways_share_the_leg_that_failed() -> None:
    """None of them is taken."""
    f = flying().run(0.5)
    f.d.held = f.d.at
    f.k.lists = lambda a: ([way(a, east(a, 5.0 + k), (a.start[0] + 4.0, a.start[1] + 5.0 + k),
                                number=2 + k) for k in range(4)], True)
    f.until(lambda: f.e.stop == 2, 8.0)
    f.d.held = None
    f.to(State.BACK, 6.0)
    assert len(f.e.begun) == 1
    assert sum('passed over' in e for _, e in f.events) >= 4


def test_chain_5_the_third_failure_is_a_descent() -> None:
    """Going back over that column, nothing opens it again: it is not gone down."""
    f = descending()
    f.e.failures = 2
    f.run(1.0)
    f.k.closed = lambda a: COLUMN
    f.to(State.BACK, 2.0)
    low, c = f.d.at[2], f.e.record.columns[-1]
    f.k.column = lambda a: math.hypot(a.position[0] - c.north, a.position[1] - c.east) < 1.9
    n = len(f.path)
    f.until(lambda: f.m.finished, 90.0)
    assert State.BACK_DESCENDING not in f.went()
    near = [p[2] for p in f.path[n:] if math.hypot(p[0] - c.north, p[1] - c.east) < 1.9]
    assert min(near) > low - 0.3 and math.hypot(*f.d.at[:2]) < 0.6


def test_chain_6_a_way_home_the_plan_had_is_not_gone_back_along() -> None:
    """Only what was flown is: not the leg planned straight home."""
    f = Flight([Takeoff(6.0), GoTo(0.0, 30.0, 6.0), GoTo(30.0, 30.0, 6.0), Hover(20.0),
                ReturnHome()])
    f.until(lambda: isinstance(f.m.plan[f.m.index], ReturnHome) and f.d.at[0] < 20.0)
    f.drop().until(lambda: f.m.finished, 90.0)
    back = next(x for _, x in notes(f) if x['what'] == 'back')['points']
    assert [tuple(round(v, 1) for v in p) for p in back] == [
        (30.0, 30.0, 6.0), (0.0, 30.0, 6.0), (0.0, 0.0, 6.0)]
    assert min(math.dist(p[:2], (30.0, 30.0)) for p in f.path[-1500:]) < 0.6


def test_chain_7_down_on_the_way_back_and_up_again_to_no_way() -> None:
    """A descent short of home stopped above a box; the leg on is blocked: no way at the top."""
    f = going_back(found=lambda a: [(0.0, 12.0, 6.0)] if a.position[0] < 1.0 else [],
                   column=lambda a: a.position[0] < 1.0)
    f.to(State.BACK_DESCENDING, 40.0).run(2.0)
    f.k.closed, f.k.column = (lambda a: COLUMN), (lambda a: False)
    f.to(State.BACK, 1.0)
    low = f.d.at[2]
    seen: List[Ask] = []

    def last(a: Ask) -> Tuple[List[Way], bool]:
        seen.append(a)
        return [way(a, seconds=8.0, number=8), way(a, east(a, 9.0), number=9)], True
    f.k.lists, f.k.closed = last, (lambda a: None)
    f.to(State.NO_WAY, 30.0)
    assert abs(f.d.at[2] - 6.0) < 0.6 and low < 5.0
    f.to(State.LAST_FLYING, 5.0)
    assert f.e.way.number == 9                         # not the column it had stopped in
    assert seen[0].record.columns and abs(seen[0].record.columns[0].below - low) < 0.3
    f.until(lambda: f.m.finished, 60.0)
    assert f.e.came_by == 'the last way down'


def test_chain_8_drift_off_the_line_while_the_keeper_is_silent() -> None:
    """0.6 m off: it stops."""
    f = descending().run(0.2)
    f.k.silent = True
    f.until(lambda: f.e.silent_descent, 6.0)
    f.d.push = (0.6, 0.0)
    f.until(lambda: f.state != State.DESCENDING, 3.0)
    assert len(f.e.record.columns) == 1 and not f.lands()


# -- priority over the ordinary return (6.2's running snapshot, 6.3) --------------------------

SIX = [('74 then 73.75', 0.74, (41.0, 0.7375), 40.0, 41.0),
       ('78 then 71.75', 0.78, (41.0, 0.7175), None, 41.0),
       ('78 then 77.75', 0.78, (41.0, 0.7775), None, 41.0),
       ('74 then 89.75', 0.74, (41.0, 0.8975), 40.0, None),
       ('78 then none', 0.78, None, None, 42.0),
       ('78 then 89.5 at 42', 0.78, (42.0, 0.895), None, None)]


@pytest.mark.parametrize('what,at_40,then,returns,stops', SIX, ids=[c[0] for c in SIX])
def test_priority_of_a_drop_and_the_budget(what: str, at_40: float,
                                           then: Optional[Tuple[float, float]],
                                           returns: Optional[float],
                                           stops: Optional[float]) -> None:
    """The six timing cases of 6.3, the pose held at 36 m on the leg from 30 to 45."""
    f = Flight([Takeoff(4.0), GoTo(30.0, 0.0, 4.0), GoTo(45.0, 0.0, 4.0), Hover(30.0),
                ReturnHome()], MissionConfig(leg_timeout=1e6))
    f.d.deaf = False
    f.until(lambda: f.m.index == 2 and f.d.at[0] >= 35.9)
    f.d.held, f.d.deaf, f.k.silent = (36.0, 0.0, 4.0), True, True
    t0 = f.d.s.t
    f.m._reading = ChargeReading(f.m.config.battery_rate, f.m.config.battery_measure,
                                 f.m.config.battery_window)
    f.m.drop = SuddenDrop(f.m.config.battery_rate)
    for k in range(40):                       # the series of the design, up to 39 s
        f.m._reading.take(t0 - 40.0 + k, 1.0 - 0.0025 * k, True)
        f.m.drop.take(t0 - 40.0 + k, 1.0 - 0.0025 * k)
    feed = [(40.0, at_40)] + ([then] if then else [])
    if then and stops is None:                # recovered: the steady drain goes on
        feed += [(then[0] + k, then[1] - 0.0025 * k) for k in range(1, 5)]
    heard, turned, stopped_at = (39.0, 1.0 - 0.0025 * 39), None, None
    for i in range(90):
        now = 40.0 + i * DT
        for at, charge in feed:
            if at <= now + 1e-9:
                heard = (at, charge)
        f.d.s = replace(f.d.s, x=36.0, y=0.0, z=-4.0, speed=0.0, battery=heard[1],
                        battery_t=t0 + heard[0] - 40.0)
        out = f.tick()
        if turned is None and any('battery at' in e for e in out.events):
            turned = round(now, 2)
        if stopped_at is None and f.m.phase == Phase.EMERGENCY:
            stopped_at = round(now, 2)
            sp = out.setpoint
            assert (sp.x, sp.y, sp.z) == pytest.approx((36.0, 0.0, -4.0))
        if stopped_at is not None:            # nothing of the plan any more
            assert out.commands == [] and not any('skill ' in e and ': ' in e and 'giv' not in e
                                                  for e in out.events), out.events
            assert (out.setpoint.x, out.setpoint.y) == pytest.approx((36.0, 0.0))
    assert (turned, stopped_at) == (returns, stops), what
    assert f.m.backing_out == (returns is not None)


@pytest.mark.parametrize('how', ['retracing', "the plan's own way home"])
def test_priority_on_an_ordinary_return(how: str) -> None:
    """A drop interrupts both kinds of return the budget begins."""
    f = returning(how)
    f.drop()
    assert f.m.phase == Phase.EMERGENCY and f.state == State.STOPPING
    assert f.outs[-1].commands == [] and 'sudden battery drop' in f.m.failure
    assert 'battery at' in f.m.failure                      # and what came before it
    f.until(lambda: f.m.finished, 90.0)


def returning(how: str) -> Flight:
    """Return a flight the budget has sent home on a charge that fell steadily."""
    after = [GoTo(45.0, 20.0, 4.0)] if how == 'retracing' else []
    f = Flight([Takeoff(4.0), GoTo(30.0, 0.0, 4.0), GoTo(45.0, 0.0, 4.0), Hover(60.0),
                *after, ReturnHome()], MissionConfig(leg_timeout=1e6))
    f.d.charge, f.d.drain = 0.55, 0.0025
    f.k.lists = lambda a: ([], True)
    f.until(lambda: f.m.backing_out if after else f.m._homebound, 200.0)
    return f


# -- the five old route inputs, replayed (6.1, 6.3) -------------------------------------------

SQUARE = [Takeoff(5), GoTo(-25, 0, 5), GoTo(-25, -25, 5), GoTo(0, -25, 5)]
ROUTES = {
    'loop': ([Takeoff(5), GoTo(-8, 0, 5), GoTo(-8, -20, 5), GoTo(-28, -20, 5), GoTo(-28, 0, 5),
              GoTo(-8, 0, 5), Hover(30), GoTo(-8, 10, 5), ReturnHome()], 0, 20.0,
             lambda m: m.index == 5 and m.phase == Phase.RUNNING),
    'hover': (SQUARE + [Hover(60), ReturnHome()], 0, 20.0,
              lambda m: m.index == 4 and m.phase == Phase.RUNNING),
    'home': (SQUARE + [GoTo(0, -8, 5), ReturnHome()], 0, 10.0,
             lambda m: m.index == 4 and m.phase == Phase.RUNNING),
    'away': ([Takeoff(5), GoTo(-15, 0, 5), GoTo(-15, -15, 5), Hover(1), GoTo(-45, -15, 5),
              ReturnHome()], 0, 20.0, lambda m: m.index == 4 and m.phase == Phase.RUNNING),
    'hold': (SQUARE + [GoTo(0, 0, 5), ReturnHome()], 4, 20.0,
             lambda m: m.phase == Phase.HOLD)}


@pytest.mark.parametrize('name', sorted(ROUTES))
def test_priority_in_the_old_route_inputs(name: str) -> None:
    """Drains of 10 and 20 s a charge are drops: told when the samples say, then obeyed."""
    plan, timed_out, pack_, when = ROUTES[name]
    f = Flight(plan, MissionConfig(time_out_at_leg=timed_out))
    f.k.silent = True
    f.d.drain = 1.0 / 1500.0
    f.until(lambda: when(f.m), 120.0)
    f.d.drain = 1.0 / pack_
    f.until(lambda: f.e is not None, 15.0)
    assert not f.lands(), 'an ordinary landing was asked for first'
    n = len(f.outs)
    f.run(4.0)
    assert f.state == State.STOPPING and not f.lands()
    here = f.e.position
    for o in f.outs[n - 1:]:
        assert math.dist((o.setpoint.x, o.setpoint.y, -o.setpoint.z), here) < 1e-6
    told_at = f.m.drop.confirmed
    heard = dict(f.d.heard)
    first = f.first_flying
    want = expected([(t - first, 100.0 * c) for t, c in sorted(heard.items()) if t >= first],
                    f.d.s.t - first)
    assert want is not None and told_at - first == pytest.approx(want, abs=1e-6)


def test_priority_ends_where_a_landing_was_asked_for() -> None:
    """A landing the plan asked PX4 for is left to the landing logic of today."""
    f = Flight([Takeoff(6.0), GoTo(8.0, 0.0, 6.0), Hover(15.0), ReturnHome()])
    f.d.lost_lands = 3
    f.until(lambda: len(f.lands()) == 1)
    f.d.charge -= 0.4
    f.until(lambda: f.m.finished, 60.0)
    assert f.e is None and f.m.phase == Phase.DONE and len(f.lands()) == 4


# -- interrupted returns (6.3) ----------------------------------------------------------------

def stop_at(f: Flight, point: Point) -> Flight:
    """Hold the drone at point as it passes it, and confirm a drop there."""
    f.until(lambda: math.dist(f.d.at, point) < 0.25, 200.0)
    f.d.held = point
    f.d.s = replace(f.d.s, x=point[0], y=point[1], z=-point[2])
    f.drop()
    f.d.held = None
    return f


def low_on_the_loop() -> Flight:
    """Return a flight whose budget lets it finish the leg that closes its loop first."""
    plan = [Takeoff(4.0), GoTo(10.0, 0.0, 4.0), GoTo(10.0, 30.0, 4.0), GoTo(40.0, 30.0, 4.0),
            GoTo(40.0, 0.0, 4.0), GoTo(10.0, 0.0, 4.0), Hover(30.0), GoTo(10.0, -20.0, 4.0),
            ReturnHome()]
    for k in range(20):
        f = Flight(plan)
        f.d.charge, f.d.drain = 0.58 + 0.005 * k, 0.0025
        f.k.lists = lambda a: ([], True)
        f.until(lambda f=f: f.m.backing_out or f.m.index == 5, 200.0)
        f.d.drain = 0.01                   # faster on this leg: a drain, not a drop
        f.until(lambda f=f: f.m.backing_out or f.m.index > 5, 200.0)
        f.d.drain = 0.0025
        if f.m.index == f.m._flying_out and 26.0 < f.d.at[0] < 39.0:
            return f
    raise AssertionError('no charge has the budget turn on that leg')


def interrupted(case: str) -> Tuple[Flight, Point, List[Point]]:
    """Return the case's flight at the drop, where it is, and the way back it should have."""
    if case == 'retrace':
        return (stop_at(returning('retracing'), (15.0, 0.0, 4.0)), (15.0, 0.0, 4.0),
                [(0.0, 0.0, 4.0)])
    if case == 'planned':
        f = Flight([Takeoff(4.0), GoTo(30.0, 0.0, 4.0), GoTo(30.0, 30.0, 4.0), ReturnHome()])
        f.k.lists = lambda a: ([], True)
        f.until(lambda: isinstance(f.m.plan[f.m.index], ReturnHome))
        return (stop_at(f, (15.0, 15.0, 4.0)), (15.0, 15.0, 4.0),
                [(30.0, 30.0, 4.0), (30.0, 0.0, 4.0), (0.0, 0.0, 4.0)])
    return (stop_at(low_on_the_loop(), (25.0, 0.0, 4.0)), (25.0, 0.0, 4.0),
            [(40.0, 0.0, 4.0), (40.0, 30.0, 4.0), (10.0, 30.0, 4.0), (10.0, 0.0, 4.0),
             (0.0, 0.0, 4.0)])


@pytest.mark.parametrize('case', ['retrace', 'planned', 'finishing the leg'])
def test_priority_interrupted_return_goes_back_along_what_was_flown(case: str) -> None:
    """The way told to the keeper, the legs commanded and the path flown are the trail."""
    f, at, trail = interrupted(case)
    ask = f.m.board.ask
    assert [tuple(round(v, 6) for v in p) for p in ask.back] == trail
    n = len(f.path)
    f.until(lambda: f.m.finished, 200.0)
    legs = [x['end'] for _, x in notes(f) if x['what'] == 'leg']
    assert [tuple(round(v, 6) for v in p) for p in legs] == trail
    left, pts = list(trail), [at] + trail
    for p in f.path[n:]:
        i = len(trail) - len(left)
        while left and math.dist(p, left[0]) < 0.5 and len(left) > 1:
            left.pop(0)
            i += 1
        if p[2] > 3.5:
            a, b = pts[i], pts[i + 1]
            assert min(from_line(p, a, b), from_line(p, pts[max(0, i - 1)], a)) < 0.5, (p, a, b)
    assert len(left) == 1 and math.hypot(*f.d.at[:2]) < 0.5 and f.e.came_by == 'the way back'


def test_priority_interrupted_retrace_blocked_ahead() -> None:
    """Something on the 15 m left and no safe column: no way, not on, and not back to 30."""
    f, at, _ = interrupted('retrace')
    f.k.found = lambda a: [(5.0, 0.0, 4.0)]
    n = len(f.path)
    f.to(State.NO_WAY, 6.0).to(State.AWAIT_TAKEOVER, 6.0).run(3.0)
    assert all(math.dist(p, at) < 0.5 for p in f.path[n:])


def test_priority_interrupted_retrace_after_part_of_a_way() -> None:
    """Part of a way flown from 15 m, the keeper lost: that part back to 15, then on to 0."""
    f, at, _ = interrupted('retrace')
    f.k.lists = lambda a: ([way(a, (at[0], 12.0))], True)
    f.e._stop_at(at, f.d.s.t)                     # the list there was, was empty
    f.to(State.FLYING, 3.0).run(2.0)
    f.k.silent = True
    f.to(State.BACK, 5.0)
    out = f.d.at
    assert out[1] > 2.0
    n = len(f.path)
    f.until(lambda: f.m.finished, 60.0)
    legs = [x['end'] for _, x in notes(f) if x['what'] == 'leg']
    assert [tuple(round(v, 6) for v in p) for p in legs] == [at, (0.0, 0.0, 4.0)]
    assert any(math.dist(p, at) < 0.5 for p in f.path[n:]) and math.hypot(*f.d.at[:2]) < 0.5


OUTWARD = [(30.0, 0.0, 4.0), (30.0, 30.0, 4.0)]
HOMEWARD = {                    # how the plan ends, and the height it comes home at
    'return home': ([ReturnHome()], 4.0),
    'return home, higher': ([GoTo(30.0, 30.0, 9.0), ReturnHome()], 9.0),
    'a last leg, then land': ([GoTo(30.0, 30.0, 9.0), GoTo(0.0, 0.0, 9.0), Land()], 9.0),
    'a last leg, then return home': ([GoTo(0.0, 0.0, 4.0), ReturnHome()], 4.0)}


def coming_home(case: str, slides: bool) -> List[Tuple[Flight, bool]]:
    """
    Return the flight at each tick from 1.5 m before home to the landing, each on its own.

    And whether it had arrived over the takeoff point by then: within 0.5 m of it, with the
    setpoint sent there. One that slides goes on past the point, 0.8 m.
    """
    end, _ = HOMEWARD[case]
    f = Flight([Takeoff(4.0), *(GoTo(*p) for p in OUTWARD), *end])
    f.k.lists = lambda a: ([], True)
    f.until(lambda: f.m.index >= len(f.m.plan) - 2 and math.hypot(*f.d.at[:2]) < 1.5)
    ticks, been, past = [], False, 0.0
    while f.m.phase == Phase.RUNNING:
        sp = f.outs[-1].setpoint
        been = been or math.hypot(*f.d.at[:2]) < 0.5 and math.hypot(sp.x, sp.y) < 1e-6
        if slides and been and len(ticks) < 60:
            past = min(0.8, past + 0.1)
            f.d.s = replace(f.d.s, x=-past, y=-past / 4, speed=1.0)
        ticks.append((copy.deepcopy(f), been))
        f.tick()
    assert f.lands() and len(ticks) < 200
    return ticks


@pytest.mark.parametrize('slides', [False, True])
@pytest.mark.parametrize('case', sorted(HOMEWARD))
def test_priority_home_already_it_does_not_leave_again(case: str, slides: bool) -> None:
    """Told as it stops over the takeoff point, at whatever tick, it lands there (PR 83)."""
    up = HOMEWARD[case][1]
    ticks = coming_home(case, slides)
    home, far = 0, 0
    for f, been in ticks:
        f.m.drop.confirmed = f.d.s.t              # told on this tick
        f.tick()
        if f.e is None:                           # the landing was asked for on it
            assert f.lands()
            continue
        back = [tuple(round(v, 6) for v in p) for p in f.m.board.ask.back]
        if not been:
            assert back[-1][:2] == (0.0, 0.0) and len(back) >= 3, back
            far += 1
            continue
        home += 1
        assert all(math.hypot(*p[:2]) < 0.5 and p[2] == pytest.approx(up, abs=0.3)
                   for p in back), back
        if home in (1, 20, 40):                   # ... and flown to the end
            n = len(f.path)
            f.until(lambda f=f: f.m.finished, 30.0)
            assert max(math.hypot(*p[:2]) for p in f.path[n:]) < 1.0
            assert f.e.came_by == 'the way back' and f.m.phase == Phase.DONE
    assert far >= 5 and home >= (40 if slides else 1), (far, home)


# -- the mission's choice (AC6) ---------------------------------------------------------------

def choosing(**kwargs: object) -> Direct:
    """Return an emergency at its first stop, standing."""
    return Direct(**kwargs)


def lists(d: Direct, *ways_: Way, whole: bool = True, stop: Optional[int] = None,
          at: Optional[float] = None) -> None:
    """Put a list of the test's own on the board."""
    start = d.e.ask(d.now).start
    d.board.ways = WayList(d.e.stop if stop is None else stop, start, tuple(ways_), whole,
                           d.now if at is None else at)


def own(d: Direct, number: int, seconds: float, legs: Sequence[Point] = (), **kw: object) -> Way:
    """Return a way of the test's own from the stop."""
    start = d.e.ask(d.now).start
    return Way(kw.pop('stop', d.e.stop), number, start, tuple(legs), seconds, d.now, **kw)


CHOICES = ['the soonest', 'on the lot or off', 'too old', 'grown old before it stands',
           'empty and not whole', 'for another stop', 'a leg that climbs', 'against the record',
           'started elsewhere']


@pytest.mark.parametrize('case', CHOICES)
def test_choice_of_a_way(case: str) -> None:
    """The soonest of a list that answers this stop, no older than 2 s, by arithmetic good."""
    d = choosing()
    x, y, z = d.at
    a, b = (x, y + 8.0, z), (x, y - 8.0, z)
    if case == 'the soonest':
        lists(d, own(d, 1, 30.0, [a]), own(d, 2, 12.0, [b]), own(d, 3, 20.0, [a]))
        d.tick()
        assert d.e.way.number == 2
    elif case == 'on the lot or off':
        lists(d, own(d, 1, 12.5, [a]), own(d, 2, 12.0, [b], off_lot=True))
        d.tick()
        assert d.e.way.number == 2 and d.e.way.off_lot
    elif case == 'too old':
        lists(d, own(d, 1, 12.0, [a]), at=d.now - 2.0)
        d.tick()
        assert d.e.way is None and d.e.state == State.STOPPING
    elif case == 'grown old before it stands':
        lists(d, own(d, 1, 12.0, [a]))
        for _ in range(39):
            d.tick(speed=1.0)
        assert d.e.way is None
        d.tick(speed=0.0, dt=0.1)
        assert d.e.way is None and d.e.state == State.STOPPING
        lists(d, own(d, 2, 12.0, [a]))
        d.tick()
        assert d.e.way.number == 2
    elif case == 'empty and not whole':
        lists(d, whole=False)
        d.tick(dt=1.0)
        assert d.e.state == State.STOPPING
        lists(d, own(d, 1, 12.0, [a]))
        d.tick()
        assert d.e.way.number == 1
    elif case == 'for another stop':
        lists(d, own(d, 1, 12.0, [a], stop=7), stop=7)
        d.tick()
        assert d.e.way is None
    elif case == 'a leg that climbs':
        lists(d, own(d, 1, 12.0, [(a[0], a[1], z + 1.0)]), own(d, 2, 20.0, [b]))
        d.tick()
        assert d.e.way.number == 2
    elif case == 'against the record':
        d.e.record = d.e.record.close_column(a, 5.0)
        lists(d, own(d, 1, 12.0, [a]), own(d, 2, 20.0, [b]))
        d.tick()
        assert d.e.way.number == 2
    else:
        w = replace(own(d, 1, 12.0, [a]), start=(x + 1.0, y, z))
        lists(d, w, own(d, 2, 20.0, [b]))
        d.tick()
        assert d.e.way.number == 2


@pytest.mark.parametrize('case', ['another way', 'another stop', 'older than the last'])
def test_choice_a_check_counts_only_for_the_way_in_use(case: str) -> None:
    """It neither closes the way nor keeps it fresh."""
    d = Direct().go(State.FLYING)
    w = d.e.way
    for _ in range(3):
        d.tick(dt=0.6)
        d.board.route = RouteCheck(w.stop + (case == 'another stop'),
                                   w.number + (case == 'another way'),
                                   d.now if case != 'older than the last' else 90.0, d.at,
                                   0 if case != 'older than the last' else None)
    d.tick(dt=0.3)
    assert d.e.state == State.WAITING


def test_choice_a_return_check_made_elsewhere() -> None:
    """It allows no descent here, and what it found is kept."""
    d = Direct().go(State.BACK)
    d.tick(column=False)
    d.tick((0.0, 30.0, 6.0))
    # Answered after it got there, of where it was before.
    d.board.back = ReturnCheck(d.now + 0.01, (15.0, 30.0, 6.0), ((0.0, 12.0, 6.0),), True)
    d.tick()
    assert d.e.state == State.BACK and d.e.record.places == ((0.0, 12.0, 6.0),)
    d.tick(dt=1.0)
    assert d.e.state == State.NO_WAY


def test_choice_a_check_that_grew_old_while_the_state_was_lost() -> None:
    """The link's clock runs on through a wait for the vehicle: the way is not flown on."""
    f = flying().run(0.5)
    f.k.silent = True
    s = f.d.s
    for _ in range(60):
        s = replace(s, t=round(s.t + DT, 6), connected=False)
        f.m.step(s)
    assert f.state == State.FLYING                       # held, nothing decided
    f.d.s = replace(f.d.s, t=round(s.t + DT, 6))
    f.tick()
    assert f.state == State.WAITING


def test_choice_an_ordinary_return_takes_no_way() -> None:
    """Whatever the keeper offers, a charge that runs low goes home by the plan."""
    f = returning('retracing')
    f.k.lists = right_below
    f.until(lambda: f.m.finished, 90.0)
    assert f.e is None and math.hypot(*f.d.at[:2]) < 0.5


# -- isolation from the ordinary flight (AC15) ------------------------------------------------

TRIGGERS = ['charge below the threshold', 'no reading for 30 s', "the plan's leg timed out",
            'the wait for the pilot over']


def pull(f: Flight, trigger: str) -> None:
    """Apply one ordinary reason to turn, already due."""
    if trigger == TRIGGERS[0]:
        f.d.charge = 0.04
        f.d.s = replace(f.d.s, battery=0.04, battery_t=f.d.s.t)
        f.d.sample = f.d.s.t
    elif trigger == TRIGGERS[1]:
        f.d.deaf = True
        f.d.s = replace(f.d.s, battery_t=f.d.s.t - 40.0)
        f.m._reading.at = f.d.s.t - 40.0
    elif trigger == TRIGGERS[2]:
        f.m._skill_start = -1e6
        f.m._leg_limit = 1.0
    else:
        f.m.config = replace(f.m.config, handover_wait=-1.0)


@pytest.mark.parametrize('trigger', TRIGGERS)
def test_priority_control_each_reason_turns_an_ordinary_flight(trigger: str) -> None:
    """In Kept each of the four does act."""
    if trigger == TRIGGERS[3]:
        f = Flight([Takeoff(6.0), GoTo(0.0, 30.0, 6.0), Hover(15.0), GoTo(30.0, 30.0, 6.0),
                    ReturnHome()], MissionConfig(time_out_at_leg=2))
        f.until(lambda: f.m.phase == Phase.HOLD)
    else:
        f = on_second_leg()
    if trigger == TRIGGERS[0]:
        f.d.charge = 0.31                       # low by steps no drop is told from
        f.m._reading = ChargeReading(f.m.config.battery_rate, f.m.config.battery_measure,
                                     f.m.config.battery_window)
        f.m.drop = SuddenDrop()
        f.d.charge = 0.04
        f.d.s = replace(f.d.s, battery=0.04, battery_t=f.d.s.t)
    else:
        pull(f, trigger)
    phase = f.m.phase
    f.run(0.1)
    assert f.m.backing_out or f.m.phase != phase, f.events[-3:]
    assert f.e is None


STATES = [State.STOPPING, State.FLYING, State.WAITING, State.DESCENDING, State.BACK,
          State.BACK_DESCENDING, State.NO_WAY, State.LAST_FLYING, State.LAST_DESCENDING,
          State.AWAIT_TAKEOVER, State.LANDING, State.TAKEN_OVER]


def in_state(state: State) -> Flight:
    """Return a flight in each state after a confirmed drop, always the same one."""
    if state == State.STOPPING:
        return stopped(lambda a: None).run(0.2)
    if state == State.FLYING:
        return flying().run(0.3)
    if state == State.WAITING:
        f = flying().run(0.3)
        f.k.silent = True
        return f.to(State.WAITING, 3.0)
    if state in DESCENTS:
        return down_in(state, 0.5)
    if state == State.BACK:
        return going_back().run(1.0)
    if state == State.NO_WAY:
        return last_way(lambda a: None).run(0.2)
    if state == State.LAST_FLYING:
        return last_way(one_leg).to(state).run(0.3)
    if state == State.AWAIT_TAKEOVER:
        return awaiting()
    if state == State.LANDING:
        return descending().to(state, 20.0)
    f = flying().run(0.3)
    f.d.s = replace(f.d.s, offboard=False)
    return f.to(state, 1.0)


def follow(f: Flight, seconds: float) -> List[tuple]:
    """Return what the mission did each tick from here."""
    out = []
    for _ in range(int(seconds / DT)):
        o = f.tick()
        sp = o.setpoint
        out.append((f.state, f.m.phase, None if sp is None else (sp.x, sp.y, sp.z, sp.yaw),
                    tuple(o.commands), f.e.record, f.e.way, f.e.stop))
    return out


@pytest.mark.parametrize('trigger', TRIGGERS)
@pytest.mark.parametrize('state', STATES)
def test_priority_no_ordinary_reason_acts_in_the_emergency(state: State, trigger: str,
                                                           monkeypatch: pytest.MonkeyPatch
                                                           ) -> None:
    """
    The 48 pairs: with the reason and without, tick by tick the same.

    After a drop so small that the budget had not turned the drone round for it already:
    what has turned once does not ask again, and would show nothing here.
    """
    monkeypatch.setitem(globals(), 'MUCH', 0.12)
    control, f = in_state(state), in_state(state)
    assert control.state == f.state == state and not f.m.backing_out
    pull(f, trigger)
    seconds = 12.0
    assert follow(f, seconds) == follow(control, seconds)


def test_priority_the_pairs_are_all_there() -> None:
    """Twelve states, four reasons."""
    assert len(set(STATES)) == 12 and len(set(TRIGGERS)) == 4
    assert set(STATES) == set(State)


@pytest.mark.parametrize('trigger', TRIGGERS)
@pytest.mark.parametrize('state', [State.DESCENDING, State.BACK])
def test_priority_while_a_landing_is_asked_for(state: State, trigger: str) -> None:
    """The same with PX4's landing asked for and not taken yet."""
    def make() -> Flight:
        f = in_state(state)
        f.d.lost_lands = 3
        return f.until(lambda: len(f.lands()) == 1, 60.0)
    control, f = make(), make()
    pull(f, trigger)
    assert follow(f, 12.0) == follow(control, 12.0)


def test_priority_a_long_wait_for_a_takeover() -> None:
    """Over 60 s, the charge below the threshold, then no reading: one setpoint, then none."""
    f = awaiting()
    f.run(0.1)
    n = len(f.outs)
    f.run(20.0)
    f.d.charge = 0.10
    f.run(5.0)
    f.d.deaf = True
    f.run(45.0)
    sent = {(o.setpoint.x, o.setpoint.y, o.setpoint.z) for o in f.outs[n:]}
    assert len(sent) == 1 and f.state == State.AWAIT_TAKEOVER and f.e.record.places
    assert all(o.commands == [] for o in f.outs[n:])
    f.d.s = replace(f.d.s, offboard=False)
    f.run(0.1)
    n = len(f.outs)
    f.run(2.0) if not f.m.finished else [f.tick() for _ in range(40)]
    assert f.state == State.TAKEN_OVER and f.m.phase == Phase.ABORTED
    assert all(o.setpoint is None and o.commands == [] for o in f.outs[n:])


# -- row 23 and the checks of today (AC15) ----------------------------------------------------

@pytest.mark.parametrize('how', ['left offboard', 'disarmed'])
@pytest.mark.parametrize('state', [s for s in STATES if s != State.TAKEN_OVER])
def test_row23_the_vehicle_is_no_longer_the_missions(state: State, how: str) -> None:
    """Nothing is commanded any more, and the report says which it was."""
    f = in_state(state)
    f.d.s = replace(f.d.s, offboard=False, landing=False, armed=how != 'disarmed')
    f.tick()
    assert f.state == State.TAKEN_OVER and f.m.phase == Phase.ABORTED
    n = len(f.outs)
    for _ in range(40):
        f.tick()
    assert all(o.setpoint is None and o.commands == [] for o in f.outs[n:])
    assert ('disarmed' if how == 'disarmed' else 'control') in f.m.failure


@pytest.mark.parametrize('how', ['lost state', 'a reset', 'the operator'])
@pytest.mark.parametrize('state', STATES[:10])
def test_row23_a_check_of_today_ends_the_emergency(state: State, how: str) -> None:
    """Each does what it does today: PX4 lands it where it is, or it brakes and lands."""
    f = in_state(state)
    if how == 'lost state':
        s = f.d.s
        for _ in range(25):
            s = replace(s, t=round(s.t + DT, 6), position_valid=False)
            out = f.m.step(s)
        assert f.m.phase == Phase.LAND and Command.LAND in out.commands or f.m.emergency.over
    elif how == 'a reset':
        f.d.s = replace(f.d.s, resets_missed=f.d.s.resets_missed + 1)
        f.tick()
        assert f.m.phase in (Phase.BRAKE, Phase.LAND)
    else:
        f.m.request_land()
        f.tick()
        assert f.m.phase in (Phase.BRAKE, Phase.LAND)
    assert f.state == State.TAKEN_OVER


def test_row23_px4_takes_the_landing_a_tick_after_a_veto() -> None:
    """The command was on its way: the vehicle is no longer the rule's, and it says so."""
    f = descending()
    f.d.lost_lands = 100
    f.until(lambda: len(f.lands()) == 1)
    f.k.closed = lambda a: COLUMN
    f.k.lists = lambda a: None
    f.to(State.STOPPING, 1.0)
    f.d.s = replace(f.d.s, offboard=False, landing=True)
    f.tick()
    assert f.state == State.TAKEN_OVER and f.m.failure


def test_row23_px4_never_takes_the_landing() -> None:
    """Asked until today's limit, then left to PX4's failsafe."""
    f = descending()
    f.d.accepts = False
    f.until(lambda: f.m.finished, 60.0)
    assert f.state == State.TAKEN_OVER and 'did not start landing' in f.m.failure
    first = f.lands()[0]
    assert f.d.s.t - first < f.m.config.land_confirm_timeout + 1.0

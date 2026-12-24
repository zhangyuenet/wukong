# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
A thousand random flights whose charge falls at once: the mission and the keeper together.

docs/designs/sudden-battery-drop.md, AC3, AC4, AC21. A flight is a random plan in a random
world (test_keeper.World), its charge taken away somewhere on it, on an ordinary return
too. From there things go wrong: something stands where nothing was seen before, on a leg,
on the way back, in a column, and the map may forget it again; a leg cannot be flown; the
keeper is late, falls silent, speaks again; PX4 does not hear a command. The real mission
flies and the real keeper searches. What they may do is judged by this file's own account:
of the trail (Account.trail), of what the keeper has said and when (said), of what may not
be gone into again (closed), of the boxes there are, and of the time.
"""

from concurrent.futures import ProcessPoolExecutor
import dataclasses
import math
import multiprocessing
import os
import random
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
import pytest
from test_keeper import Block, depths, half, PATIENT, PlaySite, random_block, World, wrong_with

from wukong_flight.emergency import State
from wukong_flight.mission import Command, Mission, MissionConfig, Phase, VehicleState
from wukong_flight.skills import GoTo, Hover, Limits, ReturnHome, Takeoff
from wukong_flight.way_down import Board, COLUMN, FLYING, Record
from wukong_mission.keeper import Keeper, KeeperConfig
from wukong_perception.voxels import OCCUPIED

DT = 0.1
FAST = 3.5                     # m/s the vehicle follows its setpoint with at most
STEADY = 1.0 / 900.0           # of a full charge a second
DRAIN = 0.0075                 # ... and where the budget is to turn the drone; no sudden drop
Point = Tuple[float, float, float]
FLIGHTS = 1000
PLAIN = KeeperConfig(search_until=1e9)       # no search is cut short by a busy machine
DOWN = (State.DESCENDING, State.BACK_DESCENDING, State.LAST_DESCENDING)
ON_WAY = (State.FLYING, State.WAITING, State.LAST_FLYING)
ENDS = (State.LANDING, State.AWAIT_TAKEOVER, State.TAKEN_OVER)


def off(p: Sequence[float], a: Sequence[float], b: Sequence[float]) -> Tuple[float, float]:
    """Return p's distance from the piece a -> b, and how far along it is, m."""
    a, b, p = (np.asarray(v[:3], float) for v in (a, b, p))
    length = float(np.linalg.norm(b - a))
    t = 0.0 if length < 1e-9 else float(np.clip((p - a) @ (b - a) / length, 0.0, length))
    q = a if length < 1e-9 else a + (b - a) * t / length
    return float(np.linalg.norm(p - q)), t


@dataclasses.dataclass
class Box:
    """Something that stands there from a moment on: its middle, 1 m across, 0.75 m high."""

    at: Point
    since: float
    what: str
    on_line: bool = True

    def holds(self, p: np.ndarray) -> np.ndarray:
        """Return which points (N, 3) are in it."""
        c = np.array(self.at)
        return np.all(np.abs(p - c) <= [0.5, 0.5, 0.375], axis=1)


class Vehicle:
    """A drone that goes to its setpoint, drifts a little, is held at times; and PX4."""

    def __init__(self, charge: float) -> None:
        self.s = VehicleState(t=0.0, connected=True, position_valid=True, preflight_ok=True,
                              battery=charge, battery_t=0.0)
        self.charge, self.drain = charge, STEADY
        self.sample = 0.0
        self.drift = (0.0, 0.0, 0.0)
        self.held = False
        self.deaf = 0                    # landing commands lost before one is heard

    @property
    def at(self) -> Point:
        """Return where it is: north, east, altitude."""
        return (self.s.x, self.s.y, -self.s.z)

    def moved_to(self, sp) -> np.ndarray:
        """Return where a tick towards sp takes it."""
        p = np.array([self.s.x, self.s.y, self.s.z])
        if sp is None or self.held or not (self.s.armed and self.s.offboard):
            return p
        to = np.array([sp.x, sp.y, sp.z]) + self.drift
        d = float(np.linalg.norm(to - p))
        return p + (to - p) * (min(1.0, FAST * DT / d) if d > 0 else 0.0)

    def step(self, out) -> None:
        """Fly one tick of what the mission sent."""
        s = self.s
        for c in out.commands:
            if c == Command.ENGAGE_OFFBOARD:
                s = dataclasses.replace(s, offboard=True)
            elif c == Command.ARM:
                s = dataclasses.replace(s, armed=True)
            elif c == Command.LAND and self.deaf > 0:
                self.deaf -= 1
            elif c == Command.LAND:
                s = dataclasses.replace(s, offboard=False, landing=True)
        self.s = s
        p = self.moved_to(out.setpoint)
        if out.setpoint is not None and s.armed and s.offboard and not self.held:
            s = dataclasses.replace(s, heading=out.setpoint.yaw, landed=False)
        if s.landing and not s.landed:
            p[2] = min(0.0, p[2] + 0.7 * DT)
            if p[2] >= 0.0:
                s = dataclasses.replace(s, landed=True, armed=False, landing=False)
        speed = float(np.linalg.norm(p - [self.s.x, self.s.y, self.s.z])) / DT
        t = round(s.t + DT, 6)
        if s.armed:
            self.charge = max(0.0, self.charge - self.drain * DT)
        if t - self.sample >= 1.0 - 1e-9:
            self.sample = t
            s = dataclasses.replace(s, battery=self.charge, battery_t=t)
        self.s = dataclasses.replace(s, t=t, x=float(p[0]), y=float(p[1]), z=float(p[2]),
                                     speed=speed)


# -- the test's own account -------------------------------------------------------------------


class Account:
    """What a flight may do, reckoned from what was flown and what the keeper had said."""

    def __init__(self, world: World, plan: Sequence[object]) -> None:
        self.world = world
        self.points = [(p.north, p.east, p.altitude) for p in plan if isinstance(p, GoTo)]
        self.next = 0
        self.trail: List[Point] = []         # reached and not gone back from, in order
        self.closed = Record()               # used as a list of entries: depths() reads it
        self.made_at: List[Point] = []       # where each entry was made
        self.places: List[Tuple[float, Point]] = []
        self.good: Dict[object, float] = {}  # a way's number, or 'here': when found good
        self.here: Optional[Point] = None    # where 'here' was
        self.wrong: List[str] = []
        self.counts: Dict[str, int] = {}
        self.leg_from: Optional[Point] = None
        self.back: Optional[List[Point]] = None
        self.before: Optional[Point] = None
        self.unclosed: List[Point] = []      # the trail before the last loop was closed
        self.closing: Optional[Point] = None

    def count(self, what: str) -> None:
        """Count one of what a thousand flights must hold enough of."""
        self.counts[what] = self.counts.get(what, 0) + 1

    # -- the trail (4.4, "The way back after an interruption") --

    def reach(self, p: Point) -> None:
        """Take in a point reached: a point passed before closes a loop."""
        for k, q in enumerate(self.trail):
            if math.dist(p, q) < 0.5:
                self.unclosed, self.closing = self.trail[::-1], p
                del self.trail[k + 1:]
                return
        if math.hypot(*p[:2]) < 0.5:         # over the takeoff point: the way home ends here
            self.unclosed, self.closing = self.trail[::-1], p
        self.trail.append(p)

    def fly(self, at: Point, retracing: bool) -> None:
        """Follow the drone before the drop: on by the plan's points, or back by the trail."""
        if not self.trail:
            if at[2] > 3.4 and math.hypot(*at[:2]) < 0.5:
                self.trail.append((0.0, 0.0, self.up))
            return
        was, self.before = self.before, at
        ahead = self.points[self.next] if self.next < len(self.points) else None
        if retracing and was is not None:
            # Which way it goes tells whether the leg it is on is still flown out.
            if ahead is not None and math.dist(at, ahead) < math.dist(was, ahead) - 1e-6 and \
                    off(at, self.trail[-1], ahead)[0] < 0.1 and not self.turned:
                if math.dist(at, ahead) < 0.5:
                    self.reach(ahead)
                    self.next, self.turned, self.just = self.next + 1, True, True
                return
            if math.dist(at, was) < 1e-6:
                return
            if not self.turned:
                self.turned = self.just = True
            # Back at it; or it turned there and is off from it: what lies before it is left.
            if len(self.trail) > 1 and (
                    math.dist(at, self.trail[-1]) < 0.5 or self.just and
                    math.dist(at, self.trail[-1]) > math.dist(was, self.trail[-1]) + 1e-6):
                self.trail.pop()
            self.just = False
            return
        if ahead is not None and math.dist(at, ahead) < 0.5:
            self.reach(ahead)
            self.next += 1

    up = 0.0                                 # the takeoff height
    turned = just = False                    # it flies back; since the tick before

    def home(self) -> List[Point]:
        """Return the trail, the last first, to the first of its points above the takeoff."""
        way = self.trail[::-1]
        over = [i for i, p in enumerate(way) if math.hypot(*p[:2]) < 0.5]
        return way[:over[0] + 1] if over else way


class Play:
    """One random flight, from its takeoff to the ground, or to waiting for a takeover."""

    def __init__(self, seed: int) -> None:
        self.rng = random.Random(seed)
        self.seed = seed
        self.kind = ('out', 'out', 'out', 'planned', 'retrace', 'finishing')[seed % 6]
        self.plan, charge, config = self._plan()
        self.world = world = self._world()
        # The lot: the plan keeps to it, a way down need not.
        pts = [(p.north, p.east) for p in self.plan if isinstance(p, GoTo)] + [(0.0, 0.0)]
        lo = [min(p[k] for p in pts) - self.rng.choice([1.0, 3.0, 20.0]) for k in (0, 1)]
        hi = [max(p[k] for p in pts) + self.rng.choice([1.0, 3.0, 20.0]) for k in (0, 1)]
        self.lot = ((lo[0], lo[1]), (hi[0], lo[1]), (hi[0], hi[1]), (lo[0], hi[1]))
        world.limits = dataclasses.replace(world.limits, lot=self.lot)
        world.view.limits = world.limits
        self.m = Mission(self.plan, config, Limits(max_distance=100.0, max_altitude=30.0))
        self.v = Vehicle(charge)
        self.site = PlaySite(world)
        self.k = Keeper(self.site, Board(), PLAIN, PATIENT, log=lambda m: None)
        self.a = Account(world, self.plan)
        self.a.up = self.plan[0].altitude
        self.boxes: List[Box] = []
        self.post: List[Tuple[float, str, object]] = []      # answers on their way
        self.path: List[Tuple[float, Point]] = []
        self.due, self.turn = 0.0, -1
        self.states: List[Tuple[float, State]] = []
        self.commanded: List[Tuple[float, object, List[Command], Optional[State]]] = []
        self.told: Optional[float] = None
        self._script()

    # -- what is flown, and what goes wrong --

    def _world(self) -> World:
        return world_for(self.seed, self.plan)

    def _plan(self) -> Tuple[List[object], float, MissionConfig]:
        r = self.rng
        up = r.choice([4.0, 6.0, 8.0])
        cfg = MissionConfig(max_speed=3.0)
        if self.kind == 'finishing':
            # A loop whose last leg the budget has it finish (test_way_down.low_on_the_loop).
            a, w, d = r.uniform(5, 9), r.uniform(12, 15), r.uniform(9, 12)
            pts = [(a, 0, up), (a, d, up), (a + w, d, up), (a + w, 0, up), (a, 0, up)]
            plan = [Takeoff(up), Hover(12.0), *(GoTo(*map(float, p)) for p in pts), Hover(30.0),
                    GoTo(a, -10.0, up), ReturnHome()]
            return plan, 0.9, dataclasses.replace(cfg, battery_reserve=self._line(plan, cfg))
        pts, at = [], (0.0, 0.0, up)
        for _ in range(r.randint(2, 4)):
            for _ in range(50):
                p = (r.uniform(-15, 15), r.uniform(-15, 15),
                     min(10.0, max(4.0, at[2] + r.choice([0.0, 0.0, -2.0, 2.0, 3.0]))))
                if math.dist(p[:2], at[:2]) > 6.0 and math.hypot(*p[:2]) > 4.0:
                    break
            pts.append(p)
            at = p
        plan = [Takeoff(up), Hover(13.0), *(GoTo(*p) for p in pts), Hover(4.0)]
        if self.kind == 'planned':
            plan += [GoTo(at[0] * 0.4, at[1] * 0.4 + 5.0, at[2]), GoTo(0.0, 0.0, at[2])]
        if self.kind == 'retrace':
            # Work after them that the budget does not reach, off to the side of the last leg.
            u = np.subtract(at[:2], pts[-2][:2])
            u = u / max(1e-9, float(np.linalg.norm(u))) * r.choice([-3.0, 3.0])
            plan[-1:] = [Hover(r.uniform(5.0, 30.0)),
                         GoTo(float(at[0] - u[1]), float(at[1] + u[0]), at[2]),
                         Hover(60.0), Hover(60.0)]
        plan.append(ReturnHome())
        return plan, r.uniform(0.6, 0.95), cfg

    def _line(self, plan: Sequence[object], cfg: MissionConfig) -> float:
        """
        Return the reserve with which the budget turns the drone part of the way along that leg.

        Flown once without one: what is left there above the way home. The charge falls
        faster on that leg, so that the budget has not asked before.
        """
        m, v = Mission(plan, dataclasses.replace(cfg, battery_reserve=0.0),
                       Limits(max_distance=100.0, max_altitude=30.0)), Vehicle(0.9)
        part = self.rng.uniform(0.35, 0.65)
        while m.index < 6 or math.dist(v.at, self._end(plan)) > (1.0 - part) * math.dist(
                (plan[5].north, plan[5].east), self._end(plan)[:2]):
            v.drain = DRAIN if m.index == 6 else STEADY
            v.step(m.step(v.s))
        return m.charge(v.s) - m.battery_needed(v.s)[0] - cfg.battery_margin

    @staticmethod
    def _end(plan: Sequence[object]) -> Point:
        return plan[6].north, plan[6].east, plan[6].altitude

    def _script(self) -> None:
        r = self.rng
        self.drop_in: Optional[float] = None
        self.much = r.uniform(0.2, 0.35)
        self.takes = r.choice([0.0, 0.0, 1.0, 2.5])             # s the fall takes
        self.after = r.uniform(0.3, 8.0)
        if self.kind == 'finishing' and r.random() < 0.7:
            self.after = 0.0                 # confirmed before that leg is flown out
        self.phase_ = r.uniform(0.0, 0.5)
        self.late = r.choice([0.0, 0.0, 0.1, 0.3, 0.6])         # s an answer is on its way
        q = r.random()
        self.silences: List[Tuple[float, float]] = []
        if q < (0.12 if self.kind == 'out' else 0.3):
            self.silences = [(r.uniform(0.0, 3.0), 1e9)]
        elif q < 0.45:
            for _ in range(r.randint(1, 3)):
                a = r.uniform(0.0, 40.0)
                self.silences.append((a, a + r.uniform(1.5, 6.0)))
        self.quiet_down = r.random() < 0.15                     # silent as a descent begins
        # What happens, each once: where, in which state, how long into it (or at an arrival),
        # and whether the map forgets it.
        wheres = ['leg', 'later leg', 'column', 'home column', 'back', 'beside', 'stuck',
                  'stuck back', 'deaf']
        self.events = []
        for _ in range(r.choice([0, 1, 1, 2, 3, 4, 5])):
            self.events.append({'where': r.choice(wheres), 'wait': r.uniform(0.0, 4.0),
                                'arrival': r.random() < 0.3, 'forgets': r.random() < 0.5})
        if r.random() < 0.25:                                   # one after another fails
            self.events += [{'where': w, 'wait': r.uniform(0.0, 2.0), 'arrival': False,
                             'forgets': r.random() < 0.5}
                            for w in r.choices(['leg', 'column', 'stuck'], k=4)]
        # What seldom comes about by itself: tried for in every flight that gets there.
        for share, where, arrival, states in (
                (0.3, 'back now', False, (State.BACK,)), (0.25, 'back next', True, (State.BACK,)),
                (0.25, 'home column', True, (State.BACK,)),
                (0.15, 'column', True, (State.FLYING, State.LAST_FLYING)),
                (0.1, 'under', True, (State.DESCENDING,)),
                (0.4, 'under', True, (State.BACK_DESCENDING, State.LAST_DESCENDING)),
                (0.3, 'column', False, (State.BACK_DESCENDING, State.LAST_DESCENDING)),
                (0.2, 'beside', False, (State.FLYING,))):
            if r.random() < share:
                self.events.append({'where': where, 'wait': r.uniform(0.0, 1.5),
                                    'arrival': arrival, 'forgets': r.random() < 0.5,
                                    'in': states})
        if self.quiet_down:
            self.events.append({'where': 'column', 'wait': 0.0, 'arrival': False, 'late': True,
                                'forgets': False, 'in': (State.DESCENDING,)})
        if self.kind == 'out' and self.seed % 4 == 0:           # over the takeoff point
            self.after = r.uniform(0.0, 0.8)
            self.events.append({'where': r.choice(['column', 'column', 'stuck']),
                                'wait': r.uniform(0.0, 1.0), 'arrival': False,
                                'forgets': r.random() < 0.5, 'in': (State.DESCENDING,)})
        self.arriving = ''
        self.route_at = 0.0
        self.noise = r.random() < 0.15                          # the map changes far away
        self.forget: List[Tuple[float, Box]] = []
        self.gone_from_map: List[Box] = []

    # -- running --

    def silent(self, ahead: float = 0.0) -> bool:
        """Return whether the keeper says nothing now, or for a while within ahead seconds."""
        if self.told is None:
            return False
        t = self.v.s.t - self.told
        return any(a <= t + ahead and t < b for a, b in self.silences)

    def _silent_from(self, t: float, seconds: float) -> bool:
        return any(a <= t - self.told + seconds and t - self.told < b for a, b in self.silences)

    at_once = False                          # the keeper is told of the next box at once
    seen_late = False                        # ... or as a silence of its ends

    def tick(self) -> None:
        """Run a tick: what the mission is told, its step, the vehicle, the keeper."""
        m, v, a, now = self.m, self.v, self.a, self.v.s.t
        self._deliver(now)
        was = m.emergency.state if m.emergency else None
        way = m.emergency.way if m.emergency else None
        out = m.step(v.s)
        e = m.emergency
        if self.told is None:
            a.fly(v.at, m.backing_out)
            self._charge(now)
        if e is not None and self.told is None:
            self.told = now
            a.trail = a.home()[::-1]
            if len(a.trail) > 1 and math.dist(a.trail[-1], v.at) < 0.55:
                a.trail.pop()                # just there, or not quite: either will do
            a.reach_stop = v.at
            self.confirmed()
        state = e.state if e else None
        if e is not None:
            self._judge(now, was, state, way, out)
            if state != was:
                self.states.append((now, state))
        self.commanded.append((now, out.setpoint, list(out.commands), state))
        if e is not None and state not in ENDS:
            self._happen(now)
        v.step(out)
        self.path.append((v.s.t, v.at))
        if e is not None and state not in ENDS:
            self._keeper(v.s.t)

    def confirmed(self) -> None:
        """Begin the account of the way back: the trail, and from the stop to it."""
        a = self.a
        self.legs_back = [a.reach_stop] + a.trail[::-1]
        # Still flying up to where a loop closes: closed or not yet, both ways are flown ones.
        self.other: List[Point] = []
        if a.closing is not None and self.v.s.speed > 0.3 and \
                math.dist(a.closing, a.reach_stop) < 0.5:
            self.other = [a.reach_stop] + a.unclosed
        self.tail = len(self.legs_back)
        self.flown_way: List[Point] = []           # of the emergency's ways, in order
        self.stop = a.reach_stop
        self.begun = []
        # What it was at, by the test's own account of where it had been going.
        self.motion = ('retracing' if a.turned else 'finishing a leg') if self.m.backing_out \
            else 'on the way out' if a.next < len(a.points) - 2 * (self.kind == 'planned') \
            else 'a planned return'
        a.count(self.motion)
        self.first_leg = math.inf

    def _charge(self, now: float) -> None:
        """Take the charge away: at a random moment, or on the return the case is about."""
        m, v = self.m, self.v
        if self.drop_in is None and now > 14.5:
            on = {'out': m.phase == Phase.RUNNING,
                  'planned': m.index >= len(self.plan) - 3,
                  'retrace': m.backing_out, 'finishing': m.backing_out}[self.kind]
            if self.kind in ('retrace', 'finishing') and not m.backing_out:
                # A drain, no drop, that the budget must turn for on the leg wanted.
                want = m.index >= 3 if self.kind == 'retrace' else m.index == 6
                v.drain = DRAIN if want else STEADY
            if on:
                v.drain = STEADY
                self.drop_in = now + (self.after * 3 if self.kind == 'out' else self.after / 3)
        if self.drop_in is not None and self.drop_in <= now:
            if self.takes == 0.0:
                if now - DT < self.drop_in:
                    v.charge = max(0.0, v.charge - self.much)
            elif now < self.drop_in + self.takes:
                v.charge = max(0.0, v.charge - self.much * DT / self.takes)

    def _deliver(self, now: float) -> None:
        for when, kind, thing in [x for x in self.post if x[0] <= now + 1e-9]:
            setattr(self.m.board, kind, thing)
            e = self.m.emergency
            if kind == 'route' and e.way is not None and (thing.stop, thing.way) == (
                    e.way.stop, e.way.number):
                if thing.closed is None:
                    self.a.good[thing.way] = max(self.a.good.get(thing.way, -1e9), thing.at)
                else:
                    self._at_arrival()
                if thing.closed == COLUMN:
                    self._close_column(e.way.place)
                    if now - self.route_at > 2.0:
                        self.a.count('column closed after a silence')
                    self.a.count({State.DESCENDING: 'column closed in a descent',
                                  State.LAST_DESCENDING: 'column closed in the last descent',
                                  State.BACK_DESCENDING: 'column closed in the descent back'
                                  }.get(e.state, 'column closed before the descent'))
                    if e.asking:
                        self.a.count('closed while PX4 is asked')
                self.route_at = now
            elif kind == 'back':
                if thing.column:
                    self.a.good['here'], self.a.here = thing.at, thing.position
                for p in thing.found:
                    if all(math.dist(p, q) > 1e-6 for _, q in self.a.places):
                        self.a.places.append((now, p))
                        self._count_place(p, e)
                        if e.state == State.BACK:
                            self._at_arrival()
        self.post = [x for x in self.post if x[0] > now + 1e-9]

    def _at_arrival(self) -> None:
        """Count a finding told in the very tick of an arrival."""
        if self.arriving:
            self.a.count(f'told on arrival at {self.arriving}')
            self.arriving = ''

    def _arrives(self, sp) -> str:
        """Return what the drone will have reached by the next tick, and had not before."""
        e, v = self.m.emergency, self.v
        if e.state in ENDS or e._on is None or e.asking or sp is None:
            return ''
        n = v.moved_to(sp)
        if e.state in DOWN:
            return {State.DESCENDING: '1.5 m', State.BACK_DESCENDING: '1.5 m on the way back',
                    State.LAST_DESCENDING: '1.5 m by the last way'
                    }[e.state] if v.at[2] > 1.65 >= -n[2] else ''
        if e.state not in ON_WAY + (State.BACK,):
            return ''
        speed = math.dist(n, (v.s.x, v.s.y, v.s.z)) / DT
        there = math.dist((n[0], n[1], -n[2]), e._on.end) <= 0.5
        if not there or speed >= 0.3 or (math.dist(v.at, e._on.end) <= 0.5 and v.s.speed < 0.3):
            return ''
        if e.state != State.BACK:
            return 'the end of a leg'
        return 'a point of the way back' if len(e.back) > 1 else 'the takeoff point'

    def _count_place(self, p: Point, e) -> None:
        if math.hypot(*p[:2]) < 1.0:
            self.a.count('takeoff column said occupied')
        elif e.state != State.BACK:
            self.a.count('leg back said occupied before the way back')
        elif e._on is not None and off(p, e._on.start, e._on.end)[0] < 1.0:
            self.a.count('leg back said occupied with the drone on it')
        else:
            self.a.count('leg back said occupied before it was reached')

    def _close_column(self, place: Point) -> None:
        a = self.a
        if math.hypot(*place[:2]) < 1.0:
            a.count('takeoff column closed by a failed descent')
        a.closed = a.closed.close_column(place, self.v.at[2])
        a.made_at.append(self.v.at)

    def _keeper(self, now: float, at_once: bool = False) -> None:
        """Run a round if one is due, and send its answers off."""
        ask = self.m.board.ask
        if ask is None or ask.want == FLYING or self.silent():
            return
        if not at_once and now < self.due - 1e-9 and ask.turn == self.turn:
            return
        self.due, self.turn = now + 0.5 + (self.phase_ if self.turn < 0 else 0.0), ask.turn
        if self.noise:
            q = self.rng.uniform(0, 6.3)
            c = (self.v.at[0] + 19 * math.cos(q), self.v.at[1] + 19 * math.sin(q),
                 half(self.rng.uniform(1.0, 9.0)) + 0.125)
            legs = [(p, q) for way in (self.legs_back, self.other) for p, q in zip(way, way[1:])]
            if all(off(c, p, q)[0] > 3.0 for p, q in legs):     # nothing the flight is about
                self._see(Box(c, now, 'far', False), now)
        self.site.trail = list(self.a.trail)
        mine = self.k.board
        mine.ways = mine.route = mine.back = None
        self.k.one_round(ask)
        self._look_away()
        late = 0.0 if at_once else self.late
        for kind in ('ways', 'route', 'back'):
            thing = getattr(mine, kind)
            if thing is not None:
                self.post.append((now + late, kind, thing))
        if mine.ways is not None and mine.ways.ways:
            self._check_list(mine.ways)

    def _check_list(self, ways) -> None:
        """Hold the list's soonest and its last way to the six rules (AC3d)."""
        self.world.record = self.a.closed
        for w in {w.number: w for w in (ways.ways[0], ways.ways[-1])}.values():
            for why in wrong_with(self.world, w, ways.start):
                self.a.wrong.append(f'way {w.number}: {why}')

    # -- things in the way --

    def _see(self, box: Box, now: float) -> None:
        """Hand the keeper frames that show a box from above, and count it for the test."""
        n, e, z = box.at
        g = np.arange(-0.375, 0.5, 0.25)
        ends = np.array([(n + i, e + j, z + 0.25) for i in g for j in g])
        self.site.frames.append(((n, e, z + 4.0), ends, np.ones(len(ends), bool), True))
        flat, inside = self.world.voxels.index(ends)
        self.world.hits = np.concatenate([self.world.hits, (np.floor(ends / 0.25) + 0.5) * 0.25])

    def _forget(self, box: Box) -> None:
        """Hand the keeper frames that look through where a box was seen."""
        n, e, z = box.at
        g = np.arange(-0.375, 0.5, 0.25)
        ends = np.array([(n + i, e + j, z + 0.25) for i in g for j in g])
        for k in range(24):                  # three rays through it clear a voxel hit once
            cam = np.array([n + 0.4 * (-1) ** k, e + 0.3 * (-1) ** (k // 2), z + 3.0])
            self.site.frames.append((tuple(cam), cam + (ends - cam) * 1.1,
                                     np.zeros(len(ends), bool), True))
        self.gone_from_map.append(box)

    def _look_away(self) -> None:
        """Count the boxes the map holds no trace of any more, once a round has looked."""
        if self.site.frames:
            return
        for box in self.gone_from_map:
            if not self._on_map(box):
                self.a.count('a box the map forgot')
                continue
            beside = [b for b in self.boxes if b is not box and math.dist(b.at, box.at) < 1.8]
            assert beside, 'the map has not forgotten the box'      # or another stands there
        self.gone_from_map = []

    def _on_map(self, box: Box) -> bool:
        voxels, (n, e, z) = self.world.voxels, box.at
        g = np.arange(-0.375, 0.5, 0.25)
        flat, _ = voxels.index(np.array([(n + i, e + j, z + 0.25) for i in g for j in g]))
        return bool((voxels.state_at(flat) == OCCUPIED).any())

    def _add(self, p: Sequence[float], what: str, now: float, forgets: bool,
             on_line: bool = True) -> bool:
        """Put a box round p, on the map's grid; not where the drone is, nor in the ground."""
        c = (half(p[0]), half(p[1]), max(0.875, half(p[2]) - 0.125))
        here = self.v.at
        if self.m.emergency.asking and not self.v.deaf:
            return False                     # PX4 has the drone before anybody can be told
        if math.dist(c, here) < (2.4 if what == 'column' else 2.6 if self.at_once else 5.5):
            return False
        if self.silent(2.5) and not (self.seen_late and self.silent() and math.dist(
                c, here) > 3.2 and not self._silent_from(now + 0.8, 2.5)):
            return False                     # the mission would have no evidence of it
        box = Box(c, now, what, on_line)
        self.boxes.append(box)
        self._see(box, now)
        if forgets:
            self.forget.append((now + self.rng.uniform(0.6, 3.0), box))
        return True

    def _happen(self, now: float) -> None:
        """Let what is to go wrong do so, and the drone drift."""
        e, r, v = self.m.emergency, self.rng, self.v
        for when, box in [x for x in self.forget if x[0] <= now]:
            if not self.silent(0.5):
                self._forget(box)
        self.forget = [x for x in self.forget if x[0] > now]
        if r.random() < DT / 3.0:
            v.drift = (r.uniform(-0.2, 0.2), r.uniform(-0.2, 0.2), r.uniform(-0.15, 0.15))
        if self.quiet_down and e.state == State.DESCENDING and self.states[-1][0] < now - 1.0 \
                and not self.site.frames and not self.post:
            self.quiet_down = False
            self.silences.append((now - self.told, now - self.told + r.choice([3.0, 8.0, 1e9])))
        self.arriving = self._arrives(self.commanded[-1][1])
        since = now - self.states[-1][0] if self.states else 0.0
        if v.held:
            # Free again once the mission has given up what it could not do.
            if (e.state, e.way, e.stop) != self.held_in:
                v.held = False
            return
        for ev in list(self.events):
            if self._one(ev, e, since, now):
                self.events.remove(ev)
                break

    def _one(self, ev: dict, e, since: float, now: float) -> bool:
        """Try one event now; return whether it is over."""
        r, where, here = self.rng, ev['where'], self.v.at
        leg = e._on
        near = leg is not None and math.dist(here, leg.end) < 0.9
        if e.state not in ev.get('in', (e.state,)) or not (
                self.arriving if ev['arrival'] else since >= ev['wait']):
            return False
        done = False
        self.seen_late = 'late' in ev
        # Told at once, too, where PX4 may have the drone before the next round is over.
        home = [here, *e.back] if e.state == State.BACK else []
        left = here[2] - 1.65 if e.state in DOWN else sum(
            math.dist(p, q) for p, q in zip(home, home[1:])) / FAST if home else math.inf
        self.at_once = not self.seen_late and not self.silent(0.5) and (
            ev['arrival'] or where in ('under', 'back now') or left < 2.0 or r.random() < 0.3)
        if where in ('leg', 'later leg', 'beside') and e.state in ON_WAY:
            pts = [e.way.start, *e.way.legs]
            i = e.leg + (where == 'later leg' or where == 'beside' and r.random() < 0.5)
            if i < len(e.way.legs):
                a, b = np.array(pts[i]), np.array(pts[i + 1])
                p = a + (b - a) * r.uniform(0.3, 1.0)
                if where == 'beside':
                    u = (b - a) / max(1e-9, float(np.linalg.norm(b - a)))
                    p = p + np.array([-u[1], u[0], 0.0]) * r.choice([-2.0, 2.0])
                done = self._add(p, where, now, ev['forgets'], where != 'beside')
                if done:
                    self.a.count('box on a leg' if where != 'beside' else 'box only seen')
        elif where == 'column' and e.way is not None:
            low = min(e.way.place[2] - 1.0, here[2] - (3.4 if self.seen_late else 2.6)
                      if e.state in DOWN or ev['arrival'] else math.inf)
            if low > 0.9:
                done = self._add((*e.way.place[:2], r.uniform(0.9, low)), 'column', now,
                                 ev['forgets'])
                if done:
                    self.a.count('box in a column')
        elif where in ('back now', 'back next') and len(e.back) > (where == 'back next'):
            i = where == 'back next'
            a, b = np.array([here, *e.back][i]), np.array(e.back[i])
            far = float(np.linalg.norm(b - a))
            if far > 3.3:
                done = self._add(a + (b - a) * r.uniform(3.2, min(far, 7.0)) / far, where, now,
                                 ev['forgets'])
        elif where == 'home column' and math.hypot(*here[:2]) > 1.0 or (
                where == 'home column' and here[2] > 4.0 and e.state == State.BACK):
            done = self._add((0.0, 0.0, r.uniform(0.9, 3.0)),
                             'column' if math.hypot(*here[:2]) < 1.0 else where, now,
                             ev['forgets'])
        elif where == 'back':
            pts = [here, *e.back]
            if len(pts) > 1:
                i = r.randrange(len(pts) - 1)
                a, b = np.array(pts[i]), np.array(pts[i + 1])
                done = self._add(a + (b - a) * r.uniform(0.2, 1.0), where, now, ev['forgets'])
        elif where == 'stuck' and e.state in ON_WAY[::2] + DOWN and not near and not e.asking \
                or where == 'stuck back' and e.state == State.BACK and leg is not None:
            if leg is not None and math.dist(here, leg.start) > 0.3 and math.dist(
                    here, leg.end) > 1.0:
                self.v.held, self.held_at, done = True, now, True
                self.held_in = (e.state, e.way, e.stop)
        elif where == 'deaf' and e.state in DOWN:
            self.v.deaf, done = r.choice([1, 2, 3]), True
            if r.random() < 0.7:             # and something comes in under it meanwhile
                self.events.append({'where': 'under', 'wait': 0.0, 'arrival': False,
                                    'forgets': False})
        elif where == 'under':
            if (e.asking and self.v.deaf > 0 or ev['arrival']) and not self.silent(1.5):
                box = Box((half(here[0]), half(here[1]), 0.875), now, 'under')
                self.boxes.append(box)
                self._see(box, now)
                done = True
        # Under a drone PX4 is being asked to land: known before it is asked again.
        if done and self.at_once:
            self._keeper(now, at_once=True)      # its round is over before the next tick
        return done

    # -- judging, tick by tick --

    def _judge(self, now: float, was: Optional[State], state: State, way, out) -> None:
        """Hold what the mission did this tick to what it had been told and had flown."""
        a, e = self.a, self.m.emergency
        moved = state != was
        if moved:
            self.v.drift = (0.0, 0.0, 0.0)     # told to hold where it is, or a new line
        if way is not None and e.way is not way:            # a way ended
            self._way_ended(now, was, state, way)
        if e.way is not None and e.way is not way:
            self._way_begun(now, state, e.way)
        if moved and state == State.BACK and was != State.BACK_DESCENDING:
            self._goes_back(was)
        if moved and state in DOWN:
            self._descent(now, state, e.way)
        if moved and state == State.NO_WAY:
            self._no_way(now, was)
        for c in out.commands:
            if c == Command.LAND and state not in (State.TAKEN_OVER,):
                self._land(now, was, state)
            elif c != Command.LAND:
                a.wrong.append(f'{c} in the emergency')
        sp = out.setpoint
        if sp is not None and state not in ENDS[:1]:
            self._setpoint(now, state, (sp.x, sp.y, -sp.z), moved)

    def _way_begun(self, now: float, state: State, w) -> None:
        a, here = self.a, self.v.at
        self.progress = 0.0
        if state == State.BACK_DESCENDING:
            return
        self.begun.append((now, w, state in (State.LAST_FLYING, State.LAST_DESCENDING)))
        if math.dist(here, w.start) > 0.5 or self.v.s.speed >= 0.3:
            a.wrong.append(f'way {w.number} begun {math.dist(here, w.start):.2f} m from its '
                           f'start at {self.v.s.speed:.2f} m/s')
        if math.dist(w.start, self.stop) > 1e-6:
            a.wrong.append(f'way {w.number} is not from the stop')
        lists = self.m.board.ways
        a.good[w.number] = lists.at
        if now - lists.at > 2.0 + 1e-6:
            a.wrong.append('a way begun on an old list')
        inside = [d > 0.0 for d in depths(a.closed, self.stop)]
        if any(inside):
            a.count('a stop over the edge of what is closed')
        a.count('right below' if not w.legs else 'a leg or more')
        if w.away:
            a.count('a first leg away')
        if w.off_lot:
            a.count('off the lot')
        if len(self.begun) > 1:
            a.count('another way after a failure')

    def _way_ended(self, now: float, was: Optional[State], state: State, w) -> None:
        """Take in how far a way was flown, and what its end closes (4.3)."""
        a, here = self.a, self.v.at
        if state in (State.LANDING, State.TAKEN_OVER):
            return
        if was == State.BACK_DESCENDING:
            if not a.closed.columns or a.made_at[-1] != here:
                self._close_column(w.place)
            # Up to where it left the trail, and on along what is left of it.
            self.legs_back = [here, w.start] + self.legs_back[self.at_leg + 1:]
            self.at_leg, self.along = 0, 0.0
            a.count('a failed descent on the way back')
            return
        line = [w.start, *w.legs]
        reached = [p for i, p in enumerate(line) if i <= self.leg_no(w, was)]
        self.flown_way += reached
        if was in DOWN:
            if not a.made_at or a.made_at[-1] != here:
                self._close_column(w.place)          # it could not be flown, or was found shut
        elif was in ON_WAY and self.stuck(now):
            i = self.leg_no(w, was)
            a.closed = a.closed.close_stretch(line[i], line[i + 1], here)
            a.made_at.append(here)
            a.count('a leg that cannot be flown')
        self.stop = here

    def stuck(self, now: float) -> bool:
        """Return whether it was held long enough to give the leg up for that (5 s)."""
        return self.v.held and now - self.held_at > 4.5

    def leg_no(self, w, was: Optional[State]) -> int:
        """Return how many legs of w were flown out, by where the drone has been."""
        if was in DOWN:
            return len(w.legs)
        return self.legs_done

    def _goes_back(self, was: Optional[State]) -> None:
        """Reckon the way back: what was flown of the ways, the last first, and the trail."""
        a, here = self.a, self.v.at
        flown = self.flown_way[::-1]
        while flown and math.dist(flown[-1], self.legs_back[0]) < 0.25:
            flown.pop()                      # where a way began is where the last one ended
        pts = [here] + flown + self.legs_back
        self.legs_back = pts
        self.at_leg, self.along = 0, 0.0
        n = len(pts) - self.tail + 1             # to the end of the trail's own first leg
        self.first_leg = sum(math.dist(p, q) for p, q in zip(pts[:n], pts[1:])) + min(
            1.0, math.dist(*pts[n - 1:n + 1])) if len(pts) > n else math.inf
        up = max(p[2] for p in pts) - here[2]
        a.count('a way back that climbs' if up > 0.5 else 'a way back')
        if min(p[2] for p in pts) < here[2] - 0.5:
            a.count('a way back that comes down')
        e = self.m.emergency
        why = 'late' if was in ON_WAY and self.failures() < 3 else (
            'third failure' if self.failures() >= 3 else
            'nothing listed' if e._list() is not None and not e._list().ways else 'no list')
        a.count(f'back: {why}')

    def failures(self) -> int:
        """Return how many ways failed so far."""
        return len(self.m.emergency.failed)

    def _descent(self, now: float, state: State, w) -> None:
        """Check that a descent begins in a column found good within 2 s (AC21a)."""
        a = self.a
        if state == State.BACK_DESCENDING:
            a.count('a descent on the way back')
            if now - a.good.get('here', -1e9) > 2.0 + 1e-6 or math.dist(a.here, self.v.at) > 0.6:
                a.wrong.append('down on the way back in a column nobody found good')
        elif now - a.good.get(w.number, -1e9) > 2.0 + 1e-6:
            a.wrong.append(f'the descent began on a check {now - a.good[w.number]:.1f} s old')

    def sent_along(self) -> int:
        """Return which leg of the trail it was last sent along: near a corner two are near."""
        pts, k = self.legs_back, self.at_leg
        sp = next(s for _, s, _, _ in reversed(self.commanded) if s is not None)
        to = (sp.x, sp.y, -sp.z)
        while k + 2 < len(pts) and (math.dist(pts[k], pts[k + 1]) < 0.25 or off(
                to, *pts[k + 1:k + 3])[0] < off(to, *pts[k:k + 2])[0] - 0.05
                and math.dist(to, pts[k + 1]) > 0.3):
            k += 1
        return k

    def _no_way(self, now: float, was: Optional[State]) -> None:
        """Check the reason of NoWay: a box or an entry ahead, or a leg not to be flown (AC4)."""
        a, here = self.a, self.v.at
        self.stop = here
        ahead = list(self.legs_back[self.sent_along() + 1:])
        while len(ahead) > 1 and math.dist(ahead[0], here) < 0.55:
            ahead.pop(0)
        ahead = [here] + [p for p in ahead if math.dist(p, here) > 0.55]
        a.count('no way')
        if self.stuck(now):
            # Which leg, by the test's own trail and where it was sent; closed from here on.
            pts, k = self.legs_back, self.sent_along()
            if k + 1 < len(pts):
                a.closed = a.closed.close_stretch(pts[k], pts[k + 1], here)
                a.made_at.append(here)
            return
        line = [(p, q) for p, q in zip(ahead, ahead[1:])][:1] or [(here, (0.0, 0.0, 0.0))]
        # The leg itself too, where it stands at that leg's start: it bobs about it, and a
        # leg that runs along the lower edge of a closed column goes in by less than that
        # (seed 952: 0.7 cm in, the drone 13 cm above the leg).
        at = self.legs_back[self.sent_along() + 1] if self.sent_along() + 1 < len(
            self.legs_back) else here
        if math.dist(at, here) < 0.55:
            line.append((at, line[0][1]))
        shut = any(off(b.at, p, q)[0] < 1.9 for b in self.boxes for p, q in line)
        for p, q in line:
            n = max(1, int(math.dist(p, q) / 0.1))
            walk = [tuple(p[k] + (q[k] - p[k]) * i / n for k in range(3)) for i in range(n + 1)]
            shut |= any(max(depths(a.closed, x), default=-1.0) > -0.06 for x in walk)
        if not shut and self.other:
            self.legs_back, self.other = self.legs_back[:-self.tail] + self.other, []
            a.counts['no way'] -= 1
            self._no_way(now, was)
        elif not shut:
            a.wrong.append(f'no way, and nothing in the way from {here} to {line}')

    def _land(self, now: float, was: Optional[State], state: State) -> None:
        """PX4 is asked: nothing said by now may lie against the column (AC21a)."""
        a, here = self.a, self.v.at
        # Under the point it holds at: the drone may be up to half a metre off it.
        sp = next(s for _, s, _, _ in reversed(self.commanded) if s is not None)
        for n, d in enumerate(depths(a.closed, (sp.x, sp.y, max(0.0, here[2] - 0.5)))):
            if d > 0.12:
                a.wrong.append(f'PX4 asked to land into closed entry {n}')
        if math.hypot(*here[:2]) < 0.8 and state in (State.BACK, State.LANDING) and \
                was not in DOWN:
            if any(math.hypot(*p[:2]) < 0.9 and p[2] < here[2] for _, p in a.places):
                a.wrong.append('PX4 asked to land on a takeoff column said occupied')
        elif here[2] > 1.5 + 0.35:
            a.wrong.append(f'PX4 asked to land from {here[2]:.1f} m')

    def _setpoint(self, now: float, state: State, sp: Point, moved: bool) -> None:
        a, here, e = self.a, self.v.at, self.m.emergency
        if a.closed.columns or a.closed.stretches:
            deep, mine = depths(a.closed, sp), depths(a.closed, here)
            if moved or not hasattr(self, 'deep') or len(self.deep) != len(mine):
                self.deep = mine
            for n, (d, first) in enumerate(zip(deep, self.deep)):
                if d > max(first, mine[n], 0.0) + 0.12:
                    a.wrong.append(f'{state.value}: a setpoint {d:.2f} m into closed entry {n}')
        if state in ON_WAY + DOWN and e.way is not None:
            self._on_the_way(state, here, e.way)
        elif state == State.BACK:
            self._on_the_way_back(now, here, sp)
        elif state in (State.NO_WAY, State.AWAIT_TAKEOVER, State.STOPPING):
            if moved:
                self.still = sp
            elif math.dist(sp, self.still) > 1e-6:
                a.wrong.append(f'{state.value}: the setpoint moved')

    def _on_the_way(self, state: State, here: Point, w) -> None:
        """Within 0.5 m of the way's own line, on along it, never above its start (AC3a, d)."""
        a = self.a
        line = [w.start, *w.legs, (*w.place[:2], 0.0)]
        done, best = 0.0, (math.inf, 0.0, 0)
        for i, (p, q) in enumerate(zip(line, line[1:])):
            d, t = off(here, p, q)
            if done + t >= self.progress - 0.5 - 1e-6 and d < best[0] - 1e-9:
                best = (d, done + t, i)
            done += math.dist(p, q)
        if state != State.BACK_DESCENDING and best[0] > 0.5 + 0.05:
            a.wrong.append(f'{state.value}: {best[0]:.2f} m off way {w.number}')
        self.progress = max(self.progress, best[1]) if best[0] < math.inf else self.progress
        # Legs flown out: the mission turns the corner within half a metre of it.
        if state not in DOWN:
            self.legs_done = min(self.m.emergency.leg, len(w.legs) - 1)
        if here[2] > w.start[2] + 0.5:
            a.wrong.append(f'{here[2] - w.start[2]:.2f} m above the start of way {w.number}')

    def _on_the_way_back(self, now: float, here: Point, sp: Point) -> None:
        """Within 0.5 m of the trail the test kept, in its order (AC3c); no leg said shut."""
        a, pts = self.a, self.legs_back
        # The first piece it is near to, from a little before where it was to a little on:
        # where the trail runs back beside itself, the nearest may be the one after.
        done, best = 0.0, (math.inf, 0.0, 0, 0.0)
        for i, (p, q) in enumerate(zip(pts, pts[1:])):
            d, t = off(here, p, q)
            if self.along - 0.55 <= done + t <= self.along + 2.5 and best[0] > 0.55 \
                    and d < best[0] - 1e-9:
                best = (d, done + t, i, t)
            done += math.dist(p, q)
        if best[0] > 0.5 + 0.05 and self.other:
            self.legs_back, self.other = pts[:-self.tail] + self.other, []
            a.count('just short of where a loop closes')
            return self._on_the_way_back(now, here, sp)
        if best[0] > 0.5 + 0.05 and math.dist(here, pts[-1]) > 0.55:
            a.wrong.append(f'back: {best[0]:.2f} m off the trail at {here}')
            return
        if best[0] < math.inf:
            self.along = max(self.along, best[1])
            self.at_leg, t = best[2], best[3]
            if self.along >= self.first_leg - 0.3:
                self.first_leg = math.inf
                a.count(f'{self.motion}: back along the trail')
        else:
            t = 0.0
        if self.at_leg + 1 >= len(pts):
            return
        p, q = pts[self.at_leg], pts[self.at_leg + 1]
        for when, x in a.places:
            gap, at = off(x, p, q)
            if when < now - 1e-6 and gap < 0.95 and at > t + 0.1 and math.dist(here, sp) > 0.6 \
                    and off(sp, p, q)[1] > t + 0.6:
                a.wrong.append(f'back: on along a leg said occupied at {x}')

    # -- the whole flight --

    def run(self) -> Account:
        """Fly it out, and judge what only the whole flight shows."""
        while self.told is None:
            self.tick()
            if self.v.s.t > 200.0 or self.m.finished:
                self.a.count('no drop in time')
                return self.a
        a, seconds = self.a, 0.0
        while self.m.emergency.state not in ENDS:
            self.tick()
            seconds += DT
            if seconds > 600.0:
                a.wrong.append(f'it does not end: {self.m.emergency.state}')
                return a
        end = self.m.emergency.state
        if end == State.AWAIT_TAKEOVER:
            n = len(self.commanded)
            for _ in range(60):
                self.tick()
            if any(c for _, _, c, _ in self.commanded[n:]):
                a.wrong.append('something was commanded while it waits for a takeover')
            a.count('ends waiting for a takeover')
        else:
            for _ in range(300):
                if self.m.finished:
                    break
                self.tick()
            if not (self.v.s.landed and self.m.finished):
                a.wrong.append('not on the ground')
            a.count({'a way down': 'down by a way', 'the last way down': 'down by a last way'
                     }.get(self.m.emergency.came_by, 'down by the way back'))
        self._whole(seconds)
        return a

    def _whole(self, seconds: float) -> None:
        a, e = self.a, self.m.emergency
        went = [s for _, s in self.states]
        ordinary = [b for b in self.begun if not b[2]]
        last = [b for b in self.begun if b[2]]
        if last:
            a.count('a last way')
        elif State.NO_WAY in went:
            a.count('no way and no last way')
        if len(ordinary) > 3 or len(last) > 1:
            a.wrong.append(f'{len(ordinary)} ways and {len(last)} last ones begun')
        entered = [s for s, p in zip(went, [None] + went) if s != p]
        if entered.count(State.BACK) > 1 + entered.count(State.BACK_DESCENDING) or \
                entered.count(State.BACK_DESCENDING) > 1:
            a.wrong.append('the way back entered twice')
        if entered.count(State.NO_WAY) > 1 or entered.count(State.WAITING) > 1:
            a.wrong.append('no way, or the wait for the keeper, twice')
        if State.BACK in went and any(b[0] > self.states[went.index(State.BACK)][0]
                                      for b in ordinary):
            a.wrong.append('a way begun on the way back')
        for (t0, s), (t1, _) in zip(self.states, self.states[1:]):
            if s == State.NO_WAY and t1 - t0 > 5.0 + 2 * DT:
                a.wrong.append(f'{t1 - t0:.1f} s in no way')
        if self.noise and not (self.boxes or self.silences or e.failed):
            a.count('a map that changes far away')
        if e.failed and not self.boxes and not self.silences and not any(
                'cannot be flown' in w or 'no 0.5 m nearer' in w or 'on a leg of' in w
                or 'off the line' in w for w in e.failed):
            a.wrong.append(f'a way failed with nothing in it: {e.failed}')
        allowed = self._deadline()
        if seconds > allowed:
            a.wrong.append(f'{seconds:.0f} s, at most {allowed:.0f}')
        # Before the drop on the lot; after it anywhere, and in no box.
        for t, p in self.path:
            if t <= self.told and not (self.lot[0][0] - 0.1 <= p[0] <= self.lot[2][0] + 0.1
                                       and self.lot[0][1] - 0.1 <= p[1] <= self.lot[2][1] + 0.1):
                a.wrong.append('off the lot before the drop')
                break
        self._in_no_box()

    def _deadline(self) -> float:
        """Return the seconds section 4.5 allows, of the ways given and the points flown."""
        def leg(p: Point, q: Point, speed: float = 3.0, stop: float = 2.0) -> float:
            return 2 * (math.dist(p, q) / speed + stop) + 5.0

        def whole(w) -> float:
            pts = [w.start, *w.legs]
            return sum(leg(p, q) for p, q in zip(pts, pts[1:])) + leg(
                pts[-1], (*pts[-1][:2], 0.0), 1.0, 0.0)
        out = 5.0 * 3 + 1.0 + 5.0 + sum(whole(w) for _, w, _ in self.begun)
        if any(s == State.BACK for _, s in self.states):
            pts = self.legs_back
            out += sum(1.0 + leg(p, q) for p, q in zip(pts, pts[1:]))
            top = max(p[2] for p in pts)
            out += 2 * leg((0, 0, top), (0, 0, 0), 1.0, 0.0)
        return out + 3 * 1.5 + 2.0           # PX4 asked again each second, three times lost

    def _in_no_box(self) -> None:
        after = [(t, p) for t, p in self.path if t > self.told]
        t = np.array([x[0] for x in after])
        p = np.array([x[1] for x in after])
        n = 4                                # 0.35 m a tick at most: every 0.1 m
        q = np.concatenate([p[:-1] + (p[1:] - p[:-1]) * k / n for k in range(n)] or [p])
        tq = np.concatenate([t[1:]] * n)
        for b in self.boxes:
            hit = b.holds(q) & (tq > b.since + 1e-6)
            if hit.any():
                self.a.wrong.append(f'through a box ({b.what}) at {b.at}')
        for b in self.world.blocks:
            inside = ((q[:, 0] > b.n0) & (q[:, 0] < b.n1) & (q[:, 1] > b.e0) & (q[:, 1] < b.e1)
                      & (q[:, 2] > b.z0) & (q[:, 2] < b.z1))
            if inside.any():
                self.a.wrong.append(f'through {b}')


# -- the worlds, and running them -------------------------------------------------------------


def world_for(seed: int, plan: Sequence[object]) -> World:
    """
    Return a random world: a third with little ground to come down on.

    Without what stands where the plan flies, or where the drone takes off.
    """
    rng = random.Random(seed + 7_000_000)
    blocks = [random_block(rng) for _ in range(rng.choice([1, 2, 3, 5]))]
    if (seed // 6 + seed) % 3 == 0:
        for _ in range(3):
            n, e = half(rng.uniform(-18, 10)), half(rng.uniform(-18, 10))
            blocks.append(dataclasses.replace(
                random_block(rng), n0=n, n1=n + 9.0, e0=e, e1=e + 9.0, z0=0.0, z1=1.0,
                margin=rng.choice([2.0, None])))
    pts = [(0.0, 0.0, 0.5), (0.0, 0.0, plan[0].altitude)]
    pts += [(p.north, p.east, p.altitude) for p in plan if isinstance(p, GoTo)]
    pts.append((0.0, 0.0, pts[-1][2]))
    walk = np.concatenate([np.linspace(p, q, 2 + int(math.dist(p, q) / 0.25))
                           for p, q in zip(pts, pts[1:])])
    keep = [b for b in blocks
            if min(float(b.solid(x[None, :2], float(x[2]))[0]) for x in walk) > 1.6]
    world = World(keep, rng, blind=rng.choice([0, 0, 1, 3]))
    if rng.random() < (0.45 if seed % 6 > 2 else 0.12):
        # Nothing within reach may be landed on, or hardly anything.
        spots = [(rng.uniform(-18, 18), rng.uniform(-18, 18))
                 for _ in range(rng.choice([0, 1, 2]))]
        ground_seen_at(world, spots + [p[:2] for p in pts[1:-1] if rng.random() < 0.12])
    return world


def ground_seen_at(world: World, spots: Sequence[Tuple[float, float]], within: float = 3.0
                   ) -> None:
    """Take what was seen below 1 m out of the map, but within some metres of the spots."""
    x = (np.arange(world.voxels.shape[0]) + 0.5) * 0.25 + world.voxels.origin[0]
    seen = np.zeros((len(x), len(x)), bool)
    for n, e in spots:
        seen |= np.hypot(x[:, None] - n, x[None, :] - e) < within
    low = int(round((1.0 - world.voxels.origin[2]) / 0.25))
    for what in (world.voxels.frees, world.voxels.hits):
        what[:, :, :low][~seen] = 0
    flat, _ = world.voxels.index(world.hits)
    world.hits = world.hits[world.voxels.hits.reshape(-1)[flat] > 0]


def one_flight(seed: int) -> Tuple[Dict[str, int], List[str]]:
    """Fly a seed; return what it counts for, and what was wrong."""
    a = Play(seed).run()
    return a.counts, [f'seed {seed}: {w}' for w in dict.fromkeys(a.wrong)]


def some_flights(seeds: Sequence[int]) -> Tuple[Dict[str, int], List[str]]:
    """Fly several; return the sum of the counts and all that was wrong."""
    total: Dict[str, int] = {}
    wrong: List[str] = []
    for seed in seeds:
        counts, bad = one_flight(seed)
        for k, v in counts.items():
            total[k] = total.get(k, 0) + v
        wrong += bad
    return total, wrong


# What a thousand flights must hold at the least (AC3, AC4, AC21).
ENOUGH: Dict[str, int] = {
    'a box the map forgot': 170,
    'a descent on the way back': 12,
    'a failed descent on the way back': 6,
    'a first leg away': 130,
    'a last way': 50,
    'a leg or more': 480,
    'a leg that cannot be flown': 31,
    'a map that changes far away': 5,
    'a planned return': 110,
    'a planned return: back along the trail': 21,
    'a stop over the edge of what is closed': 4,
    'a way back': 90,
    'a way back that climbs': 120,
    'a way back that comes down': 50,
    'another way after a failure': 330,
    'back: late': 6,
    'back: no list': 39,
    'back: nothing listed': 120,
    'back: third failure': 50,
    'box in a column': 240,
    'box on a leg': 27,
    'box only seen': 22,
    'closed while PX4 is asked': 24,
    'column closed after a silence': 60,
    'column closed before the descent': 50,
    'column closed in a descent': 160,
    'column closed in the descent back': 4,
    'column closed in the last descent': 18,
    'down by a last way': 6,
    'down by a way': 240,
    'down by the way back': 60,
    'ends waiting for a takeover': 150,
    'finishing a leg': 50,
    'finishing a leg: back along the trail': 11,
    'just short of where a loop closes': 2,
    'leg back said occupied before it was reached': 70,
    'leg back said occupied before the way back': 150,
    'leg back said occupied with the drone on it': 16,
    'no drop in time': 27,
    'no way': 160,
    'no way and no last way': 110,
    'off the lot': 46,
    'on the way out': 120,
    'on the way out: back along the trail': 3,
    'retracing': 180,
    'retracing: back along the trail': 27,
    'right below': 260,
    'takeoff column closed by a failed descent': 17,
    'takeoff column said occupied': 130,
    'told on arrival at 1.5 m': 22,
    'told on arrival at 1.5 m by the last way': 4,
    'told on arrival at 1.5 m on the way back': 1,
    'told on arrival at a point of the way back': 50,
    'told on arrival at the end of a leg': 60,
    'told on arrival at the takeoff point': 2,
}


def test_random_flights() -> None:
    """The thousand flights, over the machine's cores."""
    jobs = max(1, min(6, len(os.sched_getaffinity(0))))
    total: Dict[str, int] = {}
    wrong: List[str] = []
    with ProcessPoolExecutor(jobs, mp_context=multiprocessing.get_context('fork')) as pool:
        for counts, bad in pool.map(some_flights, [range(k, min(k + 10, FLIGHTS))
                                                   for k in range(0, FLIGHTS, 10)]):
            wrong += bad
            for k, v in counts.items():
                total[k] = total.get(k, 0) + v
    for k in sorted(total):
        print(f'{total[k]:5d}  {k}')
    assert not wrong, f'{len(wrong)} wrong: ' + '\n'.join(wrong[:20])
    few = {k: total.get(k, 0) for k, n in ENOUGH.items() if total.get(k, 0) < n}
    assert not few, few


# -- nothing found is forgotten (AC21b) -------------------------------------------------------


class Case(Play):
    """A flight made by hand: its plan, where ground was seen, and what is seen when."""

    def __init__(self, points: Sequence[Point], spots: Sequence[Tuple[float, float]],
                 blocks: Sequence[object] = (), alone: str = '') -> None:
        self.hand = points, spots, blocks
        self.alone = alone                   # what remembers: 'memory', 'record', '' for both
        self.lists: List[Tuple[float, object]] = []
        self.shown: List[Box] = []
        self.gone = False                    # the keeper has fallen silent for good
        super().__init__(0)

    def _plan(self) -> Tuple[List[object], float, MissionConfig]:
        points, _, _ = self.hand
        return ([Takeoff(6.0), Hover(13.0), *(GoTo(*p) for p in points), Hover(60.0),
                 ReturnHome()], 0.9, MissionConfig(max_speed=3.0))

    def _world(self) -> World:
        _, spots, blocks = self.hand
        world = World(list(blocks), random.Random(0))
        # Less than twice what a descent needs free round it (1 m): one place each.
        ground_seen_at(world, spots, 1.9)
        return world

    def _script(self) -> None:
        # So little that the budget does not send it home on the first low reading: the
        # drain is always measured by the time a flight has left the takeoff point.
        self.kind, self.much, self.takes, self.drop_in = 'out', 0.12, 0.0, math.inf
        self.phase_, self.late, self.noise, self.arriving = 0.0, 0.0, False, ''
        self.silences, self.events, self.forget, self.route_at = [], [], [], 0.0
        self.quiet_down, self.gone_from_map = False, []

    def _happen(self, now: float) -> None:
        """Nothing by chance: see the tests."""

    def show(self, *at: Point) -> None:
        """Let the keeper see boxes in one round, and the map forget them in the next."""
        now = self.v.s.t
        for p in at:
            box = Box(p, now, 'by hand')
            self.boxes.append(box)
            self._see(box, now)
            self.shown.append(box)
        self._keeper(now, at_once=True)
        assert all(self._on_map(box) for box in self.shown[-len(at):])
        for box in self.shown[-len(at):]:
            self._forget(box)
        voxels = self.world.voxels
        for cam, ends, hit, free in self.site.frames:
            voxels.add_rays(cam, ends, hit, free)
        self.site.frames = []
        self._look_away()                    # gone from the map, or the case shows nothing

    def silent(self, ahead: float = 0.0) -> bool:
        """Return whether the keeper has been told to say nothing more."""
        return self.gone

    def _keeper(self, now: float, at_once: bool = False) -> None:
        """Run a round, with one of the two that remember taken away before it."""
        if self.alone == 'record':
            self.k._kept = None              # what the map says now, and no more
        before = len(self.post)
        super()._keeper(now, at_once)
        self.lists += [(now, x[2]) for x in self.post[before:] if x[1] == 'ways']

    def tick(self) -> None:
        """Fly a tick."""
        super().tick()
        e = self.m.emergency
        if self.alone == 'memory' and e is not None:
            e.record = dataclasses.replace(e.record, columns=())

    def until(self, *states: State, seconds: float = 60.0) -> None:
        """Fly until the emergency is in one of the states."""
        for _ in range(int(seconds / DT)):
            if self.m.emergency is not None and self.m.emergency.state in states:
                return
            if self.told is None and self.m.phase == Phase.RUNNING \
                    and self.m.index >= (len(self.hand[0]) + 2 if self.hand[0] else 1) \
                    and self.drop_in == math.inf and self.v.s.t > 14.5:
                self.drop_in = self.v.s.t + DT
            self.tick()
        got = self.m.emergency and self.m.emergency.state
        raise AssertionError(f'{got}, not one of {states}')

    def fly(self, seconds: float) -> None:
        """Fly on for a while."""
        for _ in range(int(seconds / DT)):
            self.tick()

    def asked_to_land(self) -> bool:
        """Return whether PX4 was ever asked to land."""
        return any(c == Command.LAND for _, _, commands, _ in self.commanded for c in commands)


@pytest.mark.parametrize('alone', ['memory', 'record'])
def test_forgotten_column_of_a_descent(alone: str) -> None:
    """
    A box found in a column during a descent, and then gone from the map (the third review's).

    The column is in no later list and is not the last way's: by the keeper's memory
    with nothing in the record, and by the record with a keeper that forgets.
    """
    p = Case([(12.0, 0.0, 6.0)], [(12.0, 0.0)], alone=alone)
    p.until(State.DESCENDING)
    assert p.lists[-1][1].ways, 'the place is to be listed before the box is seen'
    p.fly(1.5)
    p.show((12.125, 0.125, 0.875), (6.125, 0.125, 5.875))      # and one on the way back
    seen = p.v.s.t
    p.until(State.AWAIT_TAKEOVER, seconds=30.0)
    later = [x for when, x in p.lists if when > seen]
    assert later and all(x.complete and not x.ways for x in later), later[0]
    assert State.NO_WAY in [s for _, s in p.states] and len(p.begun) == 1
    assert not p.asked_to_land() and p.v.at[2] > 2.0


def test_forgotten_takeoff_column_the_keeper_silent() -> None:
    """The same in the takeoff column, the keeper then silent: the record keeps it closed."""
    p = Case([], [(0.0, 0.0)])
    p.until(State.DESCENDING)
    p.fly(1.5)
    p.show((0.125, 0.125, 0.875))
    p.gone = True
    p.until(State.AWAIT_TAKEOVER, seconds=30.0)
    went = [s for _, s in p.states]
    assert State.STOPPING in went and State.NO_WAY in went
    assert not p.asked_to_land() and p.v.at[2] > 2.0


def test_forgotten_box_beside_a_later_leg() -> None:
    """A box seen beside a later leg of the way in use: no later way passes near it."""
    wall = Block(8.0, 16.0, 4.0, 6.0, 0.0, 9.0, 1.0)
    p = Case([(12.0, 0.0, 6.0)], [(12.0, 12.0)], [wall])
    p.until(State.FLYING)
    way = p.m.emergency.way
    assert len(way.legs) >= 2, way
    a, b = np.array(way.legs[-2]), np.array(way.legs[-1])
    u = (b - a) / np.linalg.norm(b - a)
    q = a + (b - a) * 0.5 + 1.5 * np.array([-u[1], u[0], 0.0])
    box = (half(q[0]), half(q[1]), 5.875)

    def past(w) -> float:
        pts = [w.start, *w.legs]
        return min(off(box, *x)[0] for x in zip(pts, pts[1:])) if w.legs else math.inf
    assert past(way) < 2.0
    p.show(box)
    seen = p.v.s.t
    p.until(State.LANDING, State.AWAIT_TAKEOVER, State.NO_WAY, State.BACK, seconds=60.0)
    p.fly(3.0)
    later = [w for when, x in p.lists if when > seen for w in x.ways]
    assert [x for when, x in p.lists if when > seen]
    assert all(past(w) >= 3.0 for w in later), min(past(w) for w in later)
    assert all(past(w) >= 3.0 for _, w, _ in p.begun[1:])


@pytest.mark.parametrize('where', ['leg', 'column', 'both'])
def test_forgotten_on_the_way_back_the_keeper_silent(where: str) -> None:
    """A box seen on a later leg back, or in the takeoff column, the keeper then silent."""
    p = Case([(12.0, 0.0, 6.0), (12.0, 12.0, 6.0)], [])
    p.until(State.BACK)
    p.fly(0.5)
    p.show(*{'leg': [(5.125, 0.125, 5.875)], 'column': [(0.125, 0.125, 1.375)],
             'both': [(5.125, 0.125, 5.875), (0.125, 0.125, 1.375)]}[where])
    p.gone = True
    p.until(State.AWAIT_TAKEOVER, seconds=60.0)
    assert not p.asked_to_land()
    if where == 'column':
        assert math.hypot(*p.v.at[:2]) < 0.6 and p.v.at[2] > 5.0
    else:
        assert math.dist(p.v.at, (12.0, 0.0, 6.0)) < 0.6        # that leg was not begun

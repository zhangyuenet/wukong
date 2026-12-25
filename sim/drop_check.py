# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
Score a flight whose charge fell at once (sim/fault_check.py drop).

docs/designs/sudden-battery-drop.md, 6.1 and AC1, AC2, AC8, AC10, AC14, AC18, AC19. Whether
the charge fell is told by the samples, not by what was asked of the simulator; when the
drop was to be told by expected_drop(), which applies section 4.4 to the samples and shares
nothing with the mission; and where the drone was by its true poses against the scene. Of
the mission's own words (the flight's trace) only what it claims is taken: the ways it
took, where each led and what it closed, to hold the true flight to them.
"""

import bisect
import json
import math
import os
import statistics
from typing import Dict, List, NamedTuple, Optional, Sequence, Tuple

import evaluate
import numpy as np
import raycast
import trees
import turnabout

LOSS, BEFORE, MEASURE, RATE, WAIT = 10.0, 10.0, 20.0, 100.0 / 900.0, 2.0      # section 4.4
FLYING = ('running', 'brake', 'hold', 'emergency')
TOLD_WITHIN = 3.0        # s from the first sample that shows the fall to the rule
SHOWN = 0.7              # of the part asked for, the least the samples must have fallen by
HOUSE_CLEAR = 2.0        # m from every house at any time: the margin (AC14), nothing allowed
LOW = 0.5                # m: what is no higher is ground to come down on
ZONE = {'house': 2.5, 'leaf': 3.5, 'bare': 5.0}      # m: the margin and 1 m, 0.5 m allowed
BESIDE = {k: v + 0.5 for k, v in ZONE.items()}       # ... and with nothing allowed
OVER_START = 0.5         # m
NEARER = 0.7             # m, along the first leg, from what the drone began beside
OFF_LINE = 0.5           # m from the column's line, by the true poses: AC19
STAND = 1.0              # s it may stand for a silent keeper: AC19
DRIFT = 1.0              # m the estimate the mission flies by may be off the truth
CLOSED_RADIUS, LOWER = 2.0, 0.5
GAP, STEP = 0.3, 0.1                     # s: AC8
MEDIAN, LONGEST, LIST_IN = 0.1, 0.4, 1.5     # s: AC10
SLACK = (1.5, 5.0)       # a way may take half as much again, and 5 s
# What evaluate says of any flight and drop() judges itself, by what a drop allows.
JUDGED_THERE = ('OFF THE LOT', 'NOT BACK')


class Trace(NamedTuple):
    """The flight's trace, by kind, and what is wrong with it."""

    kinds: Dict[str, List[dict]]
    problems: List[str]

    def of(self, kind: str, what: str = '') -> List[dict]:
        """Return the records of a kind (and of what they say), in order."""
        return [r for r in self.kinds.get(kind, []) if not what or r.get('what') == what]


def read_trace(path: str) -> Trace:
    """Read flight_trace.jsonl; a missing start, end or record is a problem (AC12c)."""
    kinds: Dict[str, List[dict]] = {}
    if not os.path.isfile(path):
        return Trace(kinds, [f'NO TRACE: {path} is not there'])
    problems, n, last = [], 0, ''
    with open(path, encoding='utf-8') as f:
        for line in f:
            try:
                r = json.loads(line)
            except ValueError:
                problems.append(f'TRACE CUT SHORT: record {n} is not whole')
                break
            if r['n'] != n:
                problems.append(f'TRACE: record {n} is missing')
                n = r['n']
            if n == 0 and r['k'] != 'start':
                problems.append('TRACE: it does not begin with its start')
            kinds.setdefault(r['k'], []).append(r)
            n, last = n + 1, r['k']
    if last != 'end' and 'end' not in kinds:
        problems.append('TRACE CUT SHORT: no end')
    return Trace(kinds, problems)


def samples(trace: Trace) -> List[Tuple[float, float]]:
    """Return the samples received flying: (when, % of a full charge)."""
    return [(r['at'], 100.0 * r['charge']) for r in trace.of('battery')
            if r['phase'] in FLYING and r['armed'] and r['charge'] is not None]


def line_at(got: Sequence[Tuple[float, float]], k: int) -> Optional[float]:
    """Return the charge sample k must be above, by the ones before it; None if too few."""
    t = got[k][0]
    old = [x for x in got[:k] if x[0] <= t - BEFORE + 1e-9]
    if len(old) < 3:
        return None

    def middle(three: Sequence[Tuple[float, float]]) -> Tuple[float, float]:
        charge = statistics.median(c for _, c in three)
        return next(x for x in three if x[1] == charge)
    (tr, qr), (t0, q0) = middle(old[-3:]), middle(got[:3])
    rate = (q0 - qr) / (tr - t0) if tr - t0 >= MEASURE - 1e-9 else RATE
    return qr - rate * (t - tr) - LOSS


def expected_drop(got: Sequence[Tuple[float, float]], until: float
                  ) -> Tuple[Optional[float], Optional[float], float]:
    """
    Return (when a drop is confirmed, the first sample showing it, the closest approach).

    By section 4.4, from the samples alone; until: the flight's last moment. A confirmation
    with no sample after the suspicion comes with the deadline (the mission's next tick).
    """
    closest, k = math.inf, 0
    while k < len(got):
        t, c = got[k]
        limit = line_at(got, k)
        if limit is None:
            k += 1
            continue
        closest = min(closest, c - limit)
        if c <= limit + 1e-9:
            if k + 1 < len(got) and got[k + 1][0] <= t + WAIT + 1e-9:
                if got[k + 1][1] <= limit + 1e-9:
                    return got[k + 1][0], t, closest
            elif t + WAIT <= until:
                return t + WAIT, t, closest
        k += 1
    return None, None, closest


def no_drop(trace: Trace) -> Tuple[List[str], List[str]]:
    """
    Return (what was measured, what failed): no sudden drop in an ordinary flight (AC12c).

    By the samples of the whole flight, and by what the mission told and did.
    """
    if trace.problems:
        return [], list(trace.problems)
    got = samples(trace)
    want, _, closest = expected_drop(got, trace.of('end')[-1]['t'])
    if closest == math.inf:
        return [], ['NO CHARGE to hold to anything: too few readings in the flight']
    gap = max((b[0] - a[0] for a, b in zip(got, got[1:])), default=0.0)
    said = [f'{len(got)} readings, {gap:.1f} s apart at the most; the nearest to a sudden drop '
            f'was {closest:.1f}% of a charge above its line']
    problems = []
    if want is not None:
        problems.append(f'A SUDDEN DROP by the readings, {want - got[0][0]:.0f} s after the '
                        'first: no ordinary flight')
    if trace.of('drop', 'confirmed') or trace.of('emergency'):
        problems.append('THE MISSION TOLD A SUDDEN DROP: no ordinary flight')
    return said, problems


def injected(battery_txt: str, got: Sequence[Tuple[float, float]]
             ) -> Tuple[Optional[float], List[str], List[str]]:
    """Return (when the fall was asked for, what was seen of it, what is wrong) (AC1)."""
    asked = None
    if os.path.isfile(battery_txt):
        with open(battery_txt, encoding='utf-8') as f:
            for line in f:
                w = line.split()
                if len(w) == 3 and w[0] == 'drop':
                    asked = float(w[1]), float(w[2])
    if asked is None:
        return None, [], ['NOT INJECTED: no drop is recorded in battery.txt']
    part, when = asked
    before = [c for t, c in got if t <= when]
    after = [c for t, c in got if when < t <= when + 5.0 * part + 4.0]
    fell = before[-1] - min(after) if before and after else 0.0
    if fell < SHOWN * 100.0 * part:
        return when, [], [f'NOT INJECTED: {100 * part:.0f}% were asked for, and the readings '
                          f'fell by {fell:.1f}%']
    return when, [f'injected: {100 * part:.0f}% asked for, {fell:.1f}% fallen in the readings'], []


class Scene:
    """
    The scene's truth: distances to what stands on it and to the crowns.

    A crown is measured as evaluate.near_trees measures it: to the nearest branch, and
    nothing is left under it (within trees.envelope).
    """

    def __init__(self, truth: dict, world: str) -> None:
        """Read the world's houses, cars and all else higher than LOW, and the truth's trees."""
        self.things = {}
        for name, tris in raycast.load_models(world, skip_debris=True).items():
            # Not the ground slabs of a drive or a deck: nothing to keep from.
            up = tris[tris[:, :, 2].max(axis=1) > LOW]
            if len(up):
                self.things[name] = up
        self.crowns = [(o['name'], 'bare' if o['kind'] == 'deciduous' else 'leaf',
                        trees.envelope(o), raycast.boxes_from(o['boxes']))
                       for o in truth.get('obstacles') or []]

    def gaps(self, p: np.ndarray) -> Dict[str, Tuple[str, np.ndarray]]:
        """Return for each thing and crown (its kind, each point's distance), p (N, 3) NEU."""
        enu, out = p[:, [1, 0, 2]], {}
        for name, tris in self.things.items():
            out[name] = ('house', np.concatenate(
                [raycast.mesh_distance(enu[k:k + 200], tris) for k in range(0, len(enu), 200)]))
        for name, kind, (n, e, radius, top), boxes in self.crowns:
            under = (np.hypot(p[:, 0] - n, p[:, 1] - e) < radius) & (p[:, 2] < top)
            out[name] = (kind, np.where(under, 0.0, np.concatenate(
                [raycast.box_distance(enu[k:k + 200], boxes) for k in range(0, len(enu), 200)])))
        return out

    def edges(self, place: Sequence[float]) -> Dict[str, Tuple[str, float]]:
        """Return the level distance of a place on the ground to each crown's edge."""
        return {name: (kind, max(0.0, math.hypot(place[0] - n, place[1] - e) - radius))
                for name, kind, (n, e, radius, _), _ in self.crowns}


def first_leg(scene: Scene, p: np.ndarray) -> List[str]:
    """
    Return what a way's first leg, flown or to be flown through p (N, 3), comes too near.

    What it began beside, within the margin and 1 m (BESIDE), it may not come nearer to
    (NEARER); of the rest it keeps clear.
    """
    out = []
    for what, (kind, d) in scene.gaps(p).items():
        least, begun = float(d.min()), float(d[0])
        if begun < BESIDE[kind]:
            if least < begun - NEARER:
                out.append(f'went from {begun:.1f} m to {least:.1f} m from {what}')
        elif least < ZONE[kind]:
            out.append(f'came {least:.1f} m from {what} (at least {ZONE[kind]:g} m)')
    return out


def way_on_truth(scene: Scene, start: Sequence[float], legs: Sequence[Sequence[float]]
                 ) -> List[str]:
    """Return what is wrong by the scene's truth with a way down as it is given (AC11)."""
    def line(a: np.ndarray, b: np.ndarray) -> np.ndarray:
        n = max(1, math.ceil(float(np.linalg.norm(b - a)) / 0.2))
        return a + np.linspace(0.0, 1.0, n + 1)[:, None] * (b - a)
    pts = [np.array(p, float) for p in (start, *legs)]
    out = [f'leg {i} is not level' for i, p in enumerate(pts[1:], 1)
           if abs(p[2] - pts[0][2]) > 0.01]
    if legs:
        out += [f'leg 1 {w}' for w in first_leg(scene, line(pts[0], pts[1]))]
    parts = [(f'leg {i}', line(a, b)) for i, (a, b) in enumerate(zip(pts[1:], pts[2:]), 2)]
    parts.append(('the column', line(pts[-1], np.array([*pts[-1][:2], 0.0]))))
    for name, p in parts:
        for what, (kind, d) in scene.gaps(p).items():
            if d.min() < ZONE[kind]:
                out.append(f'{name} comes {d.min():.1f} m from {what} (at least '
                           f'{ZONE[kind]:g} m)')
    return out


def column_gaps(scene: Scene, place: Sequence[float]) -> Dict[str, Tuple[str, float]]:
    """Return the level distance of a place on the ground to each thing and crown's edge."""
    up = np.arange(0.5, 12.01, 0.5)
    pts = np.column_stack([np.full(len(up), place[0]), np.full(len(up), place[1]), up])
    return {**{k: (kind, float(d.min())) for k, (kind, d) in scene.gaps(pts).items()},
            **scene.edges(place)}


def between(rows: Sequence[dict], a: float, b: float) -> np.ndarray:
    """Return the true poses from a to b, (N, 3) north, east, up."""
    t = [r['t'] for r in rows]
    part = rows[bisect.bisect_left(t, a):bisect.bisect_right(t, b)]
    return np.array([(r['n'], r['e'], r['alt']) for r in part]).reshape(-1, 3)


def ways(trace: Trace, rows: Sequence[dict], scene: Scene, end: float
         ) -> Tuple[List[str], List[str]]:
    """Hold every way taken, and what the mission closed, to the true flight (AC14)."""
    said, problems = [], []
    notes = trace.of('emergency')
    taken = [r for r in notes if r['what'] == 'way']
    marks = [r['t'] for r in notes if r['what'] in ('way', 'failed') or (
        r['what'] == 'state' and r['state'] in ('back', 'no way', 'await takeover'))]
    for w in taken:
        name = f'way {w["number"]}'
        t0 = w['t']
        t1 = min([t for t in marks if t > t0], default=end)
        start = np.array(w['start'])
        pts = [tuple(w['start'])] + [tuple(p) for p in w['legs']]
        said.append(f'{name}: {len(w["legs"])} leg(s) to N {pts[-1][0]:.1f} E {pts[-1][1]:.1f}, '
                    f'{w["seconds"]:.0f} s, taken {w["after"]:.1f} s after the stop, of '
                    f'{len(w["listed"])} listed{"" if w["complete"] else ", NOT COMPLETE"}'
                    f'{", off the lot" if w["off_lot"] else ""}')
        if not w['complete']:
            problems.append(f'{name}: taken from a list that was not complete')
        if w['seconds'] > min(w['listed']) + 1e-3:
            problems.append(f'{name}: not the soonest of its list')
        if math.dist(w['position'], start) > 0.5:
            off = math.dist(w['position'], start)
            problems.append(f'{name}: begun {off:.1f} m from its start')
        p0, p = between(rows, t0 - 0.5, t0), between(rows, t0, t1)
        if len(p0) > 1:
            speed = float(np.linalg.norm(p0[-1] - p0[0])) / 0.45
            if speed > 0.8:
                problems.append(f'{name}: begun at {speed:.1f} m/s, not standing')
        if not len(p):
            problems.append(f'{name}: no true pose while it was flown')
            continue
        up = float(p[:, 2].max() - p[0, 2])
        if up > OVER_START:
            problems.append(f'{name}: rose {up:.1f} m above its start')
        if not w['legs']:
            continue
        turn = np.array(w['legs'][0])
        at = int(np.linalg.norm(p[:, :2] - turn[None, :2], axis=1).argmin())
        problems += [f'{name}: its first leg {w}' for w in first_leg(scene, p[:at + 1])]
    for c in [r for r in notes if r['what'] == 'column']:
        p = between(rows, c['t'], end)
        if len(p):
            near = np.hypot(p[:, 0] - c['place'][0], p[:, 1] - c['place'][1]) < CLOSED_RADIUS - (
                DRIFT / 2)
            low = float(p[near, 2].min()) if near.any() else math.inf
            if low < c['below'] - LOWER:
                problems.append(f'WENT ON DOWN: {low:.1f} m up at N {c["place"][0]:.1f} '
                                f'E {c["place"][1]:.1f}, closed below {c["below"]:.1f} m')
    return said, problems


def ending(trace: Trace, rows: Sequence[dict], scene: Scene, end: float, note: str
           ) -> Tuple[List[str], List[str]]:
    """Judge where and how it came down: by a way, or by the way back (AC14)."""
    said, problems = [], []
    notes = trace.of('emergency')
    states = [r['state'] for r in notes if r['what'] == 'state']
    if 'await takeover' in states:
        problems.append('AWAITS TAKEOVER: the autonomous flight failed, wherever it came down')
    if 'taken over' in states:
        problems.append('TAKEN OVER: the emergency did not end the flight')
    if 'landing' not in states:
        return said, problems + ['NO LANDING: PX4 was never seen landing it']
    before = states[:states.index('landing')]
    last, first = rows[-1], rows[0]
    spot = (last['n'], last['e'])
    up = last['alt'] - first['alt']
    if abs(up) > evaluate.GROUND_TOLERANCE:
        problems.append(f'NOT ON THE GROUND: ended {up:.1f} m above where it took off')
    for what, (kind, d) in column_gaps(scene, spot).items():
        if d < ZONE[kind]:
            problems.append(f'TOO CLOSE: came down {d:.1f} m from {what} (at least '
                            f'{ZONE[kind]:g} m)')
    taken = [r for r in notes if r['what'] == 'way']
    if before[-1] in ('descending', 'last descending') and taken:
        w = taken[-1]
        place = ([w['start']] + w['legs'])[-1]
        off = math.dist(spot, place[:2])
        said.append(f'came down by way {w["number"]} at N {spot[0]:.1f} E {spot[1]:.1f}, '
                    f'{off:.1f} m from its place, {end - w["t"]:.0f} s after taking it')
        if off > evaluate.HOME_TOLERANCE:
            problems.append(f'WHERE: {off:.1f} m from the place it named')
        if end - w['t'] > SLACK[0] * w['seconds'] + SLACK[1]:
            problems.append(f'SLOW: {end - w["t"]:.0f} s on a way of {w["seconds"]:.0f} s')
    else:
        home = math.hypot(spot[0] - first['n'], spot[1] - first['e'])
        said.append(f'CAME DOWN BY THE WAY BACK, {home:.1f} m from the takeoff point: name it '
                    'in the pull request')
        stop = [r for r in notes if r['what'] == 'state' and r['state'] == 'back']
        lists = [r for r in trace.of('keeper') if r['want'] == 'stop' and stop
                 and r['at'] <= stop[0]['t'] + 0.1]
        if not lists or not lists[-1]['complete'] or lists[-1]['ways']:
            problems.append('WAY BACK: taken though no complete list for its stop was empty')
        if 'back descending' not in before and home > evaluate.HOME_TOLERANCE:
            problems.append(f'WHERE: {home:.1f} m from the takeoff point')
    if 'sudden battery drop' not in note:
        problems.append(f'NOT HONEST: the report does not say why it ended: {note!r}')
    return said, problems


def rounds_done(trace: Trace) -> List[Tuple[dict, float]]:
    """
    Return the keeper's rounds, each with a time by which it was surely over.

    A round is recorded as it ends, a tick at its own end. So the second tick recorded
    after a round began after the round was over, and its time bounds the round's end from
    above, with whatever the round waited for before it could begin.
    """
    ticks = trace.of('tick')
    numbers, out = [r['n'] for r in ticks], []
    for r in trace.of('keeper'):
        k = min(bisect.bisect_right(numbers, r['n']) + 1, len(ticks) - 1)
        out.append((r, max(r['at'] + r['work'], ticks[k]['t'])))
    return out


def timing(trace: Trace, confirmed: float) -> Tuple[List[str], List[str]]:
    """
    Hold the tick and the keeper to AC8(b) and AC10.

    A round surely over before the drop was confirmed is no part of the emergency: nothing
    uses its list and nothing waits for it. Its time is told and fails nothing. One still
    under way there holds up the first round of the emergency, and is held to the limit.
    """
    said, problems = [], []
    ticks = [r for r in trace.of('tick') if r['t'] >= confirmed - 1e-6]
    notes = trace.of('emergency')
    # From PX4 seen landing on the mission sends no setpoint, as ever.
    handed = min((r['t'] for r in notes if r['what'] == 'state' and r['state'] in (
        'landing', 'taken over')), default=math.inf)
    gaps = [r['gap'] for r in ticks if r['t'] < handed]
    steps = [r['step'] for r in ticks]
    if not gaps:
        return said, ['NO TICKS from the drop on']
    said.append(f'from the drop on: longest between two setpoints {max(gaps):.3f} s (at most '
                f'{GAP:g}), longest step {1000 * max(steps):.0f} ms (at most {1000 * STEP:.0f})')
    if max(gaps) > GAP or max(steps) > STEP:
        problems.append('TIMING: no valid flight, to be flown again')
    rounds = rounds_done(trace)
    work = [r['work'] for r, _ in rounds]
    if not work:
        return said, problems + ['NO KEEPER: not one round is recorded']
    before = [r['work'] for r, done in rounds if done <= confirmed]
    under_way = [r['work'] for r, done in rounds if r['at'] < confirmed < done]
    after = [r['work'] for r, _ in rounds if r['at'] >= confirmed]
    said.append(f'keeper: {len(work)} rounds, median {statistics.median(work):.3f} s (at most '
                f'{MEDIAN:g}); longest over before the drop {max(before, default=0.0):.3f} s '
                f'(no limit), {sum(w > LONGEST for w in before)} over {LONGEST:g}')
    said.append(f'keeper: {len(under_way)} round(s) under way at the drop, longest '
                f'{max(under_way, default=0.0):.3f} s, {len(after)} after it, longest '
                f'{max(after, default=0.0):.3f} s (at most {LONGEST:g})')
    if statistics.median(work) > MEDIAN:
        problems.append(f'KEEPER: median {statistics.median(work):.3f} s')
    if max(under_way + after, default=0.0) > LONGEST:
        problems.append(f'KEEPER: over its time, {max(under_way + after):.3f} s')
    stops = {round(r['t'], 3): r for r in trace.of('drop', 'stopping') + [
        r for r in notes if r['what'] == 'state' and r['state'] == 'stopping']}
    for s in stops.values():
        first, done = next(((r, done) for r, done in rounds
                            if r['want'] == 'stop' and r['at'] >= s['t'] - 1e-3), (None, 0.0))
        if first is None:
            problems.append('KEEPER: no list for a stop')
            continue
        took = done - s['t']
        said.append(f'the list for the stop at {s["t"] - confirmed:.1f} s came within '
                    f'{took:.2f} s, any wait for the round before it included (at most '
                    f'{LIST_IN:g}){"" if first["complete"] else ", not complete"}')
        if took > LIST_IN:
            problems.append(f'KEEPER: the list for a stop took {took:.1f} s')
    return said, problems


def silent_keeper(trace: Trace, rows: Sequence[dict], end: float, note: str,
                  lines: Sequence[str]) -> Tuple[List[str], List[str]]:
    """
    Judge the flight with the keeper stopped at the descent (AC19).

    The stand is timed by the trace's ticks: it ends at the first one STAND after it
    began, or sooner. The line is the one over the place the way named, and the drone is
    held to it by its true poses, from the beginning of the descent to the ground.
    """
    if not any('[keeper] silent from here on' in x for x in lines):
        return [], ['KEEPER NOT STOPPED: the log does not say so']
    notes = trace.of('emergency')
    states = [(r['t'], r['state']) for r in notes if r['what'] == 'state']
    downs = [k for k, (_, x) in enumerate(states) if x in ('descending', 'last descending')]
    taken = [r for r in notes if r['what'] == 'way']
    if not downs or not taken:
        return [], ['NO DESCENT of a way in the trace']
    said, problems, down = [], [], states[downs[-1]][0]
    if [x for _, x in states[downs[-1] + 1:]] != ['landing']:
        problems.append('NOT DOWN THE COLUMN: the descent it fell silent in did not end in '
                        'the landing')
    if not [r for r in notes if r['what'] == 'silent']:
        problems.append('SILENCE: the mission never noticed it')
    stands = [r['t'] for r in notes if r['what'] == 'waiting' and r['t'] >= down]
    if len(stands) > 1:
        problems.append(f'SILENCE: it stood {len(stands)} times')
    for t0 in stands:
        t1 = min((r['t'] for r in notes if r['what'] in ('stood', 'state') and r['t'] > t0),
                 default=end)
        said.append(f'the keeper fell silent: stood {t1 - t0:.2f} s, then on down')
        if [r for r in trace.of('tick') if t0 + STAND + 1e-4 <= r['t'] < t1 - 1e-4]:
            problems.append(f'SILENCE: it stood {t1 - t0:.2f} s (at most {STAND:g}, and the '
                            'tick that ends it)')
    place = ([taken[-1]['start']] + taken[-1]['legs'])[-1]
    p = between(rows, down, end)
    if not len(p):
        return said, problems + ['NO TRUE POSES of the descent']
    off = float(np.hypot(p[:, 0] - place[0], p[:, 1] - place[1]).max())
    said.append(f'down within {off:.2f} m of the line of its column (at most {OFF_LINE:g})')
    if off > OFF_LINE:
        problems.append(f'OFF THE LINE: {off:.2f} m from it in the descent')
    if 'silent' not in note:
        problems.append('NOT HONEST: the report does not say that the keeper fell silent')
    return said, problems


def built(scene: Scene, rows: Sequence[dict]) -> Tuple[List[str], List[str]]:
    """Hold the whole flight, by its true poses, to the margin of every house."""
    air = np.array([(r['n'], r['e'], r['alt']) for r in rows if r['alt'] > 0.3])
    if not len(air):
        return [], []
    d, what = min((float(d.min()), name) for name, (kind, d) in scene.gaps(air).items()
                  if kind == 'house')
    return ([f'never nearer than {d:.1f} m to anything built ({what})'],
            [] if d >= HOUSE_CLEAR else
            [f'TOO CLOSE: {d:.1f} m from {what} (at least {HOUSE_CLEAR:g} m)'])


def drop(run: str, report: dict, truth: dict, poses: Optional[evaluate.TruePoses],
         lines: Sequence[str], world: str, keeper_stop: bool = False, turning: bool = False
         ) -> Tuple[List[str], List[str]]:
    """Return (what was measured, what failed) for a flight with a sudden drop injected."""
    trace = read_trace(os.path.join(run, 'mission', 'flight_trace.jsonl'))
    got = samples(trace)
    asked, said, problems = injected(os.path.join(run, 'battery.txt'), got)
    if asked is None or trace.problems:
        return said, (problems if asked is None else []) + trace.problems
    if problems:
        return said, problems
    assert asked is not None
    end = trace.of('end')[-1]['t']
    want, shown, _ = expected_drop(got, end)
    told = [r['at'] for r in trace.of('drop', 'confirmed')]
    if want is None or shown is None:
        return said, ['NO DROP by the samples: nothing to score' if not told else
                      'FALSE DROP: the mission told one the samples do not show']
    if not told:
        return said, [f'MISSED: the samples show a drop at {want:.1f}, the mission told none']
    said.append(f'told {told[0] - shown:.1f} s after the first reading that shows it, '
                f'{told[0] - asked:.1f} s after the injection; the samples say '
                f'{told[0] - want:+.2f} s off')
    if abs(told[0] - want) > 0.15:
        problems.append(f'TOLD WRONG: {told[0] - want:+.2f} s from when the samples say')
    if told[0] - shown > TOLD_WITHIN:
        problems.append(f'TOLD LATE: {told[0] - shown:.1f} s after the first reading')
    if poses is None or not poses.rows:
        return said, problems + ['NO TRUE POSES']
    rows = poses.rows
    early = [r for r in rows if r['t'] < told[0]]
    part = evaluate.TruePoses.__new__(evaluate.TruePoses)
    part.rows, part.t = early, [r['t'] for r in early]
    problems += evaluate.off_lot(truth, part)
    scene = Scene(truth, world)
    note = report.get('flight_note') or ''
    for s, p in (built(scene, rows), ways(trace, rows, scene, end),
                 ending(trace, rows, scene, end, note),
                 timing(trace, told[0]),
                 silent_keeper(trace, rows, end, note, lines) if keeper_stop else ([], []),
                 turnabout.met(trace, rows, told[0]) if turning else ([], [])):
        said += s
        problems += p
    return said, problems

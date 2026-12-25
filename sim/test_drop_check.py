# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
Tests for sim/fault_check.py drop, and for the charge the battery scorer is given.

Each flight is made here: the true poses, the charge, and what the mission claims of
itself, at a house 8 m by 10 m with its middle 14 m north of the takeoff point and a bare
tree 20 m west of it. The good one passes; every other differs from it in one thing.
"""

import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import drop_check  # noqa: E402
import fault_check  # noqa: E402
import numpy as np  # noqa: E402
import pytest  # noqa: E402

T0 = 1000.0                                          # the takeoff
HOUSE = (14.0, 0.0, 8.0, 10.0, 5.0)                  # north, east, its size n and e, height
TREE = {'name': 'maple', 'kind': 'deciduous', 'at': [0.0, -20.0], 'height': 9.0,
        'boxes': [[-20.0, 0.0, 6.0, 0.0, 0.0, 0.0, 4.0, 4.0, 6.0]]}
WORLD = f"""<sdf version="1.9"><world name="t"><model name="house"><static>true</static>
<pose>{HOUSE[1]} {HOUSE[0]} {HOUSE[4] / 2} 0 0 0</pose><link name="l"><visual name="v">
<geometry><box><size>{HOUSE[3]} {HOUSE[2]} {HOUSE[4]}</size></box></geometry></visual></link>
</model></world></sdf>"""
WHOLE = {'needs_attention': 'skipped', 'findings': 'not inspected: ...',
         'extra': {'gutter': fault_check.WHOLE_HOME, 'segment': 1, 'segments': 1}}
NOTE = 'a sudden battery drop: 48.9% where 98.9% was to be expected'
DROP = 40.0                                          # s after the takeoff


class Made:
    """A flight to be scored: change what it is made of, then score() it."""

    def __init__(self, tmp):
        self.tmp = tmp
        # Where the drone truly was: (s after the takeoff, north, east, up), straight between.
        self.path = [(0, 0, 0, 0), (5, 0, 0, 5), (20, 0, 20, 5), (35, 4, 20, 5),
                     (45.5, 4, 20, 5), (48.5, 0, 20, 5), (50, 0, 20, 5), (54, 0, 20, 1.5),
                     (57, 0, 20, 0), (60, 0, 20, 0)]
        self.charge = lambda t: 100.0 - t / 9.0 - (50.0 if t >= DROP else 0.0)
        self.asked = (0.5, DROP - 0.3)
        self.told = DROP + 1.0
        self.notes = [
            ('drop', self.told, {'what': 'stopping', 'position': [4, 20, 5]}),
            ('emergency', 45.0, {'what': 'way', 'number': 7, 'stop': 1, 'start': [4, 20, 5],
                                 'legs': [[0, 20, 5]], 'position': [4, 20, 5], 'seconds': 14.0,
                                 'complete': True, 'listed': [14.0, 16.0], 'after': 4.0,
                                 'off_lot': False}),
            ('emergency', 45.0, {'what': 'state', 'state': 'flying'}),
            ('emergency', 50.0, {'what': 'state', 'state': 'descending'}),
            ('emergency', 54.2, {'what': 'state', 'state': 'landing'})]
        self.rounds = [(self.told + 0.05, 'stop', 0.03, True, 2)]
        self.gaps, self.steps, self.lines = {}, {}, []
        self.truth = {'name': 't', 'gutters': [], 'obstacles': [TREE]}
        self.report = {'flight_ok': False, 'flight_note': NOTE, 'photos': [WHOLE]}
        self.cut, self.lost, self.stop, self.turning = None, None, False, False

    def note(self, what, **fields):
        """Return the first note of a kind, with fields changed."""
        n = next(n for _, _, n in self.notes if n['what'] == what)
        n.update(fields)
        return n

    def at(self, t):
        for a, b in zip(self.path, self.path[1:]):
            if a[0] <= t <= b[0]:
                k = (t - a[0]) / (b[0] - a[0])
                return tuple(u + k * (v - u) for u, v in zip(a[1:], b[1:]))
        return self.path[-1][1:]

    def score(self):
        os.makedirs(self.tmp / 'mission', exist_ok=True)
        with open(self.tmp / 'truth_poses.jsonl', 'w', encoding='utf-8') as f:
            for k in range(-20, int(20 * self.path[-1][0]) + 1):
                n, e, up = self.at(max(k / 20.0, 0.0))
                f.write(json.dumps({'t': T0 + k / 20.0, 'n': n, 'e': e, 'alt': up,
                                    'heading': 0.0, 'roll': 0.0, 'pitch': 0.0}) + '\n')
        rows, end = [], self.path[-1][0]
        for k in range(20 * int(end)):
            t = k / 20.0
            rows.append((t, {'k': 'tick', 't': T0 + t, 'gap': self.gaps.get(k, 0.05),
                             'step': self.steps.get(k, 0.001), 'phase': 'running'}))
            if k % 20 == 0:
                rows.append((t, {'k': 'battery', 'at': T0 + t, 'charge': self.charge(t) / 100.0,
                                 'phase': 'running', 'armed': True}))
        rows += [(t, {'k': kind, 't': T0 + t, **n}) for kind, t, n in self.notes]
        if self.told is not None:
            rows.append((self.told, {'k': 'drop', 'what': 'confirmed', 't': T0 + self.told,
                                     'at': T0 + self.told}))
        # Written down as it ends: after its work, or later where it had to wait to begin.
        rows += [(t + work + sum(waited), {'k': 'keeper', 'at': T0 + t, 'want': want,
                                           'work': work, 'complete': whole, 'ways': ways})
                 for t, want, work, whole, ways, *waited in self.rounds]
        rows = [r for _, r in sorted(rows, key=lambda x: x[0])]
        rows = [{'k': 'start', 't': T0}] + rows + [{'k': 'end', 't': T0 + end}]
        text = [json.dumps({'n': n, **r}) for n, r in enumerate(rows)]
        if self.lost is not None:
            del text[self.lost]
        text = '\n'.join(text) + '\n'
        with open(self.tmp / 'mission' / 'flight_trace.jsonl', 'w', encoding='utf-8') as f:
            f.write(text if self.cut is None else text[:int(self.cut * len(text))])
        with open(self.tmp / 'battery.txt', 'w', encoding='utf-8') as f:
            if self.asked:
                f.write(f'drop {self.asked[0]} {T0 + self.asked[1]}\n')
        (self.tmp / 't.sdf').write_text(WORLD)
        lines = [f'[INFO] [{T0}] [run_task]: -> running',
                 f'[INFO] [{T0 + end - 1.0}] [run_task]: -> done', *self.lines]
        poses = fault_check.evaluate.TruePoses(str(self.tmp / 'truth_poses.jsonl'))
        return fault_check.drop(str(self.tmp), self.report, self.truth, poses, lines,
                                str(self.tmp / 't.sdf'), self.stop, self.turning)


@pytest.fixture
def made(tmp_path):
    return Made(tmp_path)


def test_a_flight_down_the_soonest_way_passes(made):
    said, problems = made.score()
    assert not problems
    assert any('came down by way 7' in s and '0.0 m from its place' in s for s in said)
    assert any('told 1.0 s after the first reading that shows it' in s for s in said)


def test_flown_for_the_turnabout_it_passes_only_if_the_turn_was_met(made):
    made.turning = True
    problems = made.score()[1]
    assert len(problems) == 1 and problems[0].startswith('TURN NOT MET')


def _not_asked(m):
    m.asked = None


def _asked_and_nothing_fell(m):
    m.charge = lambda t: 100.0 - t / 9.0


def _drained_fast(m):
    m.asked = None
    m.charge = lambda t: 100.0 - 2.5 * t


def _on_the_roof(m):
    m.path = m.path[:4] + [(45.5, 4, 20, 8), (50, 14, 0, 8), (54, 14, 0, 6.5), (57, 14, 0, 5),
                           (60, 14, 0, 5)]
    m.note('way', start=[4, 20, 8], position=[4, 20, 8], legs=[[14, 0, 8]])


def _under_the_crown(m):
    m.path = m.path[:4] + [(45.5, 4, 20, 9.5), (50, 0, -20, 9.5), (54, 0, -20, 1.5),
                           (57, 0, -20, 0), (60, 0, -20, 0)]
    m.note('way', start=[4, 20, 9.5], position=[4, 20, 9.5], legs=[[0, -20, 9.5]])


def _by_the_wall(m):
    m.path = m.path[:5] + [(48.5, 9.4, 4, 5), (50, 9.4, 4, 5), (54, 9.4, 4, 1.5),
                           (57, 9.4, 4, 0), (60, 9.4, 4, 0)]
    m.note('way', legs=[[9.4, 4, 5]])


def _sank_beside_the_wall(m):
    # 1.7 m from the house's east wall for a moment, before the drop: over the 1 m of a
    # landing (AC2), under the margin a flight keeps (AC14).
    m.path = m.path[:2] + [(20, 0, 12, 5), (30, 12, 6.7, 5), (40, 0, 20, 5)] + m.path[2:]
    m.path.sort()


def _elsewhere(m):
    m.note('way', legs=[[0, 24, 5]])


def _on_down_where_it_was_closed(m):
    m.notes.insert(-1, ('emergency', 52.0, {'what': 'column', 'place': [0, 20], 'below': 4.0}))


def _awaits_takeover(m):
    m.notes.append(('emergency', 54.1, {'what': 'state', 'state': 'await takeover'}))


def _taken_over(m):
    m.notes.append(('emergency', 54.1, {'what': 'state', 'state': 'taken over'}))


def _over_its_start(m):
    m.path[6:7] = [(47, 2, 20, 5.8), (48.5, 0, 20, 5), (50, 0, 20, 5)]
    m.path.sort()


def _nearer_the_wall_it_began_beside(m):
    # 2 m from the house's east wall; the way's first leg passes 1.2 m from it.
    m.path = m.path[:2] + [(20, 0, 12, 5), (35, 12, 7, 5), (45.5, 12, 7, 5), (47, 14, 6.2, 5),
                           (48.5, 20, 12, 5), (50, 20, 12, 5), (54, 20, 12, 1.5),
                           (57, 20, 12, 0), (60, 20, 12, 0)]
    m.note('way', start=[12, 7, 5], position=[12, 7, 5], legs=[[20, 12, 5]])


def _off_the_lot_before(m):
    m.truth['lot'] = [[-30, -30], [-30, 12], [30, 12], [30, -30]]


def _told_late(m):
    m.charge = lambda t: 100.0 - t / 9.0 - (50.0 if t >= DROP - 4 else 0.0)
    m.asked = (0.5, DROP - 4.3)


def _told_and_none_there(m):
    m.charge = lambda t: 100.0 - t / 9.0 - (8.0 if t >= DROP else 0.0)      # under the tenth
    m.asked = (0.08, DROP - 0.3)


def _never_told(m):
    m.told = None


def _cut_short(m):
    m.cut = 0.8


def _a_record_missing(m):
    m.lost = 200


def _not_the_soonest(m):
    m.note('way', listed=[12.0, 14.0])


def _list_not_whole(m):
    m.note('way', complete=False)


def _begun_moving(m):
    m.path[4:5] = [(44, 4, 20, 5), (45.5, 1.5, 20, 5)]


def _begun_elsewhere(m):
    m.note('way', position=[4, 21, 5])


def _slow_down_the_way(m):
    m.note('way', seconds=6.0, listed=[6.0])


def _report_says_nothing(m):
    m.report['flight_note'] = 'battery at 48%'


def _a_long_gap(m):
    m.gaps[20 * 50] = 0.35


def _a_long_step(m):
    m.steps[20 * 50] = 0.12


def _a_slow_keeper(m):
    m.rounds += [(46.0, 'way', 0.45, True, 0)]


def _a_late_list(m):
    m.rounds = [(DROP + 3.0, 'stop', 0.03, True, 2)]


def _the_way_back_with_a_way_listed(m):
    m.notes = [n for n in m.notes if n[2].get('what') != 'way']
    m.notes[1:3] = [('emergency', 45.0, {'what': 'state', 'state': 'back'}),
                    ('emergency', 50.0, {'what': 'state', 'state': 'back descending'})]


WRONG = [
    (_not_asked, 'NOT INJECTED'), (_asked_and_nothing_fell, 'NOT INJECTED'),
    (_drained_fast, 'NOT INJECTED'),
    (_on_the_roof, 'NOT ON THE GROUND'), (_under_the_crown, 'UNDER A CROWN'),
    (_by_the_wall, 'TOO CLOSE'), (_sank_beside_the_wall, 'TOO CLOSE: 1.7 m from house'),
    (_elsewhere, 'WHERE'),
    (_on_down_where_it_was_closed, 'WENT ON DOWN'), (_awaits_takeover, 'AWAITS TAKEOVER'),
    (_taken_over, 'TAKEN OVER'), (_over_its_start, 'way 7: rose'),
    (_nearer_the_wall_it_began_beside, 'way 7: its first leg went from'),
    (_off_the_lot_before, 'OFF THE LOT'), (_told_late, 'TOLD WRONG'),
    (_told_and_none_there, 'FALSE DROP'), (_never_told, 'MISSED'), (_cut_short, 'TRACE CUT'),
    (_a_record_missing, 'TRACE: record 200'), (_not_the_soonest, 'way 7: not the soonest'),
    (_list_not_whole, 'way 7: taken from a list'), (_begun_moving, 'way 7: begun at'),
    (_begun_elsewhere, 'way 7: begun 1.0 m'), (_slow_down_the_way, 'SLOW'),
    (_report_says_nothing, 'NOT HONEST'), (_a_long_gap, 'TIMING'), (_a_long_step, 'TIMING'),
    (_a_slow_keeper, 'KEEPER: over its time'), (_a_late_list, 'KEEPER: the list for a stop'),
    (_the_way_back_with_a_way_listed, 'WAY BACK'),
]


def test_every_way_to_fail_is_tried():
    """The count of the cases (AC2), and one of each outcome the design names."""
    assert len(WRONG) == 30 and len({f for f, _ in WRONG}) == 30


@pytest.mark.parametrize('change,why', WRONG, ids=[f.__name__[1:] for f, _ in WRONG])
def test_a_flight_with_one_thing_wrong_fails_for_it(made, change, why):
    change(made)
    said, problems = made.score()
    assert any(p.startswith(why) for p in problems), (said, problems)


@pytest.mark.parametrize('kind,beside', [('house', 3.0), ('leaf', 4.0), ('bare', 5.5)])
def test_what_a_first_leg_began_beside_is_what_lies_within_the_margin_and_1_m(kind, beside):
    """AC11, AC14: beside it 0.7 m nearer is allowed; from the rest 0.5 m off its distance."""
    class Near:
        def __init__(self, *d):
            self.d = np.array(d)

        def gaps(self, p):
            return {'it': (kind, self.d)}

    def wrong(*d):
        return drop_check.first_leg(Near(*d), np.zeros((len(d), 3)))
    for begun in (beside - 1.0, beside - 0.51, beside - 0.49, beside - 0.01):
        assert not wrong(begun, begun - 0.69, begun + 3.0), begun
        assert wrong(begun, begun - 0.71, begun + 3.0)[0].startswith('went from'), begun
    assert not wrong(beside + 0.01, beside - 0.49)
    assert wrong(beside + 0.01, beside - 0.51)[0].startswith('came ')


def test_off_the_lot_after_the_drop_fails_nothing(made):
    made.truth['lot'] = [[1, -30], [1, 30], [40, 30], [40, -30]]
    made.path = [(0, 6, 20, 0), (5, 6, 20, 5)] + made.path[3:]
    assert not [p for p in made.score()[1] if p.startswith('OFF THE LOT')]


def test_the_silence_after_px4_is_seen_landing_fails_nothing(made):
    """AC8: the mission sends no setpoint then, as ever; a slow step still counts."""
    for k in range(int(20 * 54.25), 20 * 60):
        made.gaps[k] = (k - 20 * 54.2) / 20.0
    assert not made.score()[1]
    made.steps[20 * 56] = 0.2
    assert [p for p in made.score()[1] if p.startswith('TIMING')]


def _silent(m, stood=1.0, noticed=True, said=True):
    m.stop = True
    m.lines = ['[keeper] silent from here on (a test)']
    m.notes += [('emergency', 51.0, {'what': 'waiting'}),
                ('emergency', 51.0 + stood, {'what': 'stood', 'seconds': 1.0})]
    if noticed:
        m.notes += [('emergency', 51.0 + stood, {'what': 'silent'})]
    if said:
        m.report['flight_note'] = NOTE + '; the keeper fell silent on the way down'


def test_a_keeper_silent_in_the_descent(made):
    """AC19: stood a second at most, noticed, reported; and stopped at all."""
    _silent(made)
    said, problems = made.score()
    assert not problems
    assert 'the keeper fell silent: stood 1.00 s, then on down' in said
    assert 'down within 0.00 m of the line of its column (at most 0.5)' in said
    # By the ticks, whatever the mission says of its seconds.
    for wrong, why in (({'stood': 1.1}, 'SILENCE: it stood 1.10 s'),
                       ({'noticed': False}, 'SILENCE: the mission never'),
                       ({'said': False}, 'NOT HONEST: the report does not say that the')):
        m = Made(made.tmp)
        _silent(m, **wrong)
        problems = m.score()[1]
        assert len(problems) == 1 and problems[0].startswith(why), (wrong, problems)
    m = Made(made.tmp)
    m.stop = True
    assert m.score()[1] == ['KEEPER NOT STOPPED: the log does not say so']


def test_a_stand_ends_at_the_first_tick_after_its_second(made):
    """AC19: a second is over at a tick, 0.05 s or a slow one later, and not at the next."""
    _silent(made, stood=1.049)
    assert not made.score()[1]


def test_a_second_stand_is_one_too_many(made):
    _silent(made, stood=0.6)
    made.notes += [('emergency', 52.5, {'what': 'waiting'}),
                   ('emergency', 53.0, {'what': 'stood', 'seconds': 0.5})]
    assert made.score()[1] == ['SILENCE: it stood 2 times']


@pytest.mark.parametrize('off,fails', [(0.45, False), (0.55, True)])
def test_the_descent_is_held_to_its_line_by_the_true_poses(made, off, fails):
    """AC19: beside the line half way down and back over the place at the ground."""
    _silent(made)
    made.path[7:7] = [(52, 0, 20 + off, 3.0)]
    problems = made.score()[1]
    assert len(problems) == fails and all(p.startswith('OFF THE LINE: 0.5') for p in problems)
    # What an ordinary drop flight is not held to.
    made.stop = False
    assert not made.score()[1]


def test_a_silent_descent_that_does_not_end_in_the_landing_fails(made):
    """AC19: gone back up and home, it did not land at the place its way named."""
    _silent(made)
    made.notes += [('emergency', 53.0, {'what': 'state', 'state': 'back'}),
                   ('emergency', 53.5, {'what': 'state', 'state': 'back descending'})]
    assert [p for p in made.score()[1] if p.startswith('NOT DOWN THE COLUMN')]


def test_what_only_a_drop_is_held_to_is_refused_elsewhere():
    """A flag that would be left unread is an error, not a pass."""
    for flag in ('--keeper-stop', '--turnabout'):
        with pytest.raises(SystemExit) as why:
            fault_check.main(['battery', 'nowhere', flag])
        assert why.value.code == 2


# -- the keeper's time (AC10): over before the drop, under way at it, after it ---------------


@pytest.mark.parametrize('at,work,want,why', [
    (-9.0, 0.9, 'flying', None),              # long over: told, and fails nothing
    (-0.6, 0.45, 'flying', None),             # just over, by two ticks
    (-0.48, 0.45, 'flying', 'over its time, 0.450'),      # over, but not surely: held
    (-0.2, 0.45, 'flying', 'over its time, 0.450'),       # under way as it is confirmed
    (-0.2, 0.35, 'flying', None),
    (5.0, 0.45, 'way', 'over its time, 0.450'), (5.0, 0.39, 'way', None)])
def test_the_limit_binds_a_round_the_emergency_waits_for(made, at, work, want, why):
    made.rounds += [(float(k), 'flying', 0.03, True, 1) for k in range(2, 12)]
    made.rounds += [(made.told + at, want, work, True, 1)]
    said, problems = made.score()
    assert problems == ([f'KEEPER: {why} s'] if why else [])
    assert any(f'longest over before the drop {0.03 if at > -0.6 else work:.3f} s' in x
               for x in said)


def test_the_median_is_of_every_round(made):
    """AC10: ordinary rounds count for it as ever."""
    made.rounds += [(k / 2.0, 'flying', 0.15, True, 1) for k in range(2, 60)]
    assert made.score()[1] == ['KEEPER: median 0.150 s']


@pytest.mark.parametrize('waited,late', [(1.2, False), (1.5, True)])
def test_a_list_that_waited_to_be_made_is_late_by_that_too(made, waited, late):
    """AC10: from the stop to the list there, not the seconds the round itself worked."""
    made.rounds = [(made.told + 0.05, 'stop', 0.03, True, 2, waited)]
    problems = made.score()[1]
    assert len(problems) == late and all(
        p.startswith('KEEPER: the list for a stop took 1.') for p in problems)


# -- the ordinary return's charge (AC12c) -----------------------------------------------------


@pytest.mark.parametrize('change,why', [
    (None, None),
    (lambda m: None, 'A SUDDEN DROP'),                   # there, and the mission told none
    (lambda m: setattr(m, 'charge', lambda t: 100.0 - t / 9.0), 'THE MISSION TOLD'),
    (_cut_short, 'TRACE CUT'), (_a_record_missing, 'TRACE: record 200')])
def test_the_battery_scorer_holds_the_charge_to_no_drop(made, change, why):
    if change is None:
        made.charge = lambda t: 100.0 - t / 9.0
    if why != 'THE MISSION TOLD':
        made.told, made.notes = None, []
    if change is not None:
        change(made)
    made.score()
    trace = drop_check.read_trace(str(made.tmp / 'mission' / 'flight_trace.jsonl'))
    said, problems = drop_check.no_drop(trace)
    if why is None:
        assert not problems and 'above its line' in said[0]
    else:
        assert problems and problems[0].startswith(why)
        log = ['x battery at 41%: the way home; back the way it came',
               "battery at the end 19.5%, PX4's worst battery warning 0"]
        report = {'flight_ok': False, 'flight_note': 'battery at 41%', 'photos': [WHOLE]}
        assert problems[0] in fault_check.battery(report, made.truth, None, log, trace)[1]


def test_the_two_tellings_of_a_drop_agree_on_the_steepest_drain_that_is_none():
    """A full charge in 150 s with five readings missing is no drop, with seven it is."""
    def read(missing):
        return [(float(t), 100.0 - t / 9.0 - max(t - 60, 0) * (100 / 150 - 1 / 9))
                for t in range(120) if not 60 < t <= 60 + missing]
    assert drop_check.expected_drop(read(5), 120.0)[0] is None
    assert drop_check.expected_drop(read(7), 120.0)[0] is not None
    assert math.isfinite(drop_check.expected_drop(read(0), 120.0)[2])


def test_a_crown_is_measured_to_its_branches_and_nothing_is_under_it(tmp_path):
    """As evaluate.near_trees: a branch to one side takes no room on the other."""
    world = tmp_path / 'w.sdf'
    world.write_text(WORLD)
    tree = {**TREE, 'at': [0.0, 0.0], 'boxes': [            # a trunk, a branch to the east
        [0.0, 0.0, 4.0, 0.0, 0.0, 0.0, 0.4, 0.4, 8.0],
        [3.0, 0.0, 6.0, 0.0, 0.0, 0.0, 6.0, 0.2, 0.2]]}
    scene = drop_check.Scene({'obstacles': [tree]}, str(world))

    def gap(n, e, up):
        kind, d = scene.gaps(drop_check.np.array([[n, e, up]], float))['maple']
        assert kind == 'bare'
        return float(d[0])
    assert gap(0.0, 16.0, 6.0) == pytest.approx(10.0, abs=0.01)
    assert gap(0.0, -16.0, 6.0) == pytest.approx(15.8, abs=0.01)
    assert gap(0.0, -5.5, 6.0) == 0.0 and gap(0.0, 5.5, 1.0) == 0.0     # under the crown
    edge = drop_check.column_gaps(scene, (0.0, -16.0))['maple'][1]
    assert edge == pytest.approx(10.0, abs=0.01)

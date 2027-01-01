# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
A charge that falls at once, told from one that is spent (battery.SuddenDrop).

docs/designs/sudden-battery-drop.md, AC18: the boundary table of section 6.4, one test a
line of it, and the packs of 6.1. What is to be expected of each trace is written down
here, or worked out by expected() from the samples alone: a second telling of the three
steps of section 4.4 that shares nothing with the class.
"""

import math
import random
import statistics
from typing import Callable, Dict, Iterable, List, Optional, Sequence, Tuple

import pytest

from wukong_flight.battery import SuddenDrop

STEADY = 4.0 / 60.0           # % of a full charge a second
TICK = 0.05                   # s

Samples = List[Tuple[float, float]]


def pack(until: int, lost: Callable[[float], float] = lambda t: 0.0,
         rate: Callable[[float], float] = lambda t: STEADY, missing: Iterable[int] = (),
         odd: Optional[Dict[int, float]] = None) -> Samples:
    """
    Return a sample a second, in %: 100 at 0 s, spent at rate(t), and lost(t) besides.

    missing: the seconds with no sample. odd: % added to the sample of a second alone.
    """
    out, spent, gone = [], 0.0, set(missing)
    for t in range(until + 1):
        spent += rate(t) if t else 0.0
        if t not in gone:
            out.append((float(t), 100.0 - spent - lost(t) + (odd or {}).get(t, 0.0)))
    return out


def at_once(when: float, much: float) -> Callable[[float], float]:
    """Return a loss of much from when on."""
    return lambda t: much if t >= when else 0.0


def over(when: float, much: float, seconds: float) -> Callable[[float], float]:
    """Return a loss of much, spread evenly over seconds after when."""
    return lambda t: much * min(1.0, max(0.0, (t - when) / seconds))


def told(samples: Samples, until: float) -> Optional[float]:
    """Return when SuddenDrop confirms a drop, asked every tick as the mission does."""
    d = SuddenDrop()
    left = list(samples)
    n = 0
    while n * TICK <= until + 1e-9:
        now = n * TICK
        while left and left[0][0] <= now + 1e-9:
            at, charge = left.pop(0)
            d.take(at, charge / 100.0)
        d.tick(now)
        if d.confirmed is not None:
            return d.confirmed
        n += 1
    return None


def expected(samples: Samples, until: float) -> Optional[float]:
    """Return when the steps of 4.4 confirm a drop, from the samples alone."""
    def middle(three: Sequence[Tuple[float, float]]) -> Tuple[float, float]:
        charge = statistics.median(c for _, c in three)
        return next(x for x in three if x[1] == charge)
    k = 0
    while k < len(samples):
        t, c = samples[k]
        old = [x for x in samples[:k] if x[0] <= t - 10.0 + 1e-9]
        if len(old) < 3:
            k += 1
            continue
        (tr, qr), (t0, q0) = middle(old[-3:]), middle(samples[:3])
        r = (q0 - qr) / (tr - t0) if tr - t0 >= 20.0 - 1e-9 else 100.0 / 900.0
        limit = qr - r * (t - tr) - 10.0
        if c > limit + 1e-9:
            k += 1
            continue
        if k + 1 < len(samples) and samples[k + 1][0] <= t + 2.0 + 1e-9:
            if samples[k + 1][1] <= limit + 1e-9:
                return samples[k + 1][0]
            k += 1                    # cleared: held to its own line next
            continue
        ends = math.ceil((t + 2.0) / TICK - 1e-6) * TICK
        return ends if ends <= until + 1e-9 else None
    return None


# Each line of the table of 6.4: (what, samples, until when, when it is to be confirmed:
# None never, True whenever expected() says, a pair the seconds between which).
CASES = [
    ('10.5 at once at 70 s', pack(90, at_once(70, 10.5)), (70, 72)),
    ('10.5 at once at 300 s', pack(320, at_once(300, 10.5)), (300, 302)),
    ('10.2 at once at 70 s', pack(90, at_once(70, 10.2)), (70, 72)),
    ('9.5 at 70 s', pack(120, at_once(70, 9.5)), None),
    ('9.5 at 300 s', pack(350, at_once(300, 9.5)), None),
    ('9 at 15 s', pack(60, at_once(15, 9.0)), None),
    ('10.2 at 15 s', pack(60, at_once(15, 10.2)), None),
    ('11 at 15 s', pack(60, at_once(15, 11.0)), (15, 17)),
    ('11 in 2 s after 70 s', pack(100, over(70, 11.0, 2.0)), (71, 75)),
    ('12 in 9 s after 70 s', pack(100, over(70, 12.0, 9.0)), (76, 82)),
    ('12 across a gap of 12 s', pack(140, at_once(106, 12.0), missing=range(101, 112)),
     (112, 114)),
    ('12 over 15 s, alone', pack(180, over(70, 12.0, 15.0)), None),
    ('12 over 15 s, then 11.5 at once 100 s later',
     pack(220, lambda t: over(70, 12.0, 15.0)(t) + at_once(185, 11.5)(t)), (185, 187)),
    ('10.1 inside a gap of 30 s, then two readings',
     pack(345, at_once(315, 10.1), missing=range(301, 330)), (331, 331)),
    ('30 at 8 s', pack(60, at_once(8, 30.0)), (13, 13)),
    ('30 with the second reading', pack(120, at_once(1, 30.0)), None),
    ('one reading 15 too high', pack(330, odd={100: 15.0}), None),
    ('one reading 15 too low', pack(330, odd={100: -15.0}), None),
    ('one 15 too high at 300 s, the next missing', pack(340, odd={300: 15.0}, missing=[301]),
     None),
    ('10.5 at once 100 s after one 15 too low',
     pack(230, at_once(200, 10.5), odd={100: -15.0}), (200, 202)),
    ('10.5 at 70 s, the first reading 15 too high',
     pack(90, at_once(70, 10.5), odd={0: 15.0}), (70, 72)),
    ('ten minutes of steady drain', pack(600), None),
    ('double the drain, every reading',
     pack(300, rate=lambda t: STEADY * (2 if t > 100 else 1)), None),
    ('double the drain across a gap of 40 s',
     pack(300, rate=lambda t: STEADY * (2 if t > 100 else 1), missing=range(101, 140)), None),
    ('0.9 a second from 70 s, every reading',
     pack(160, rate=lambda t: 0.9 if t > 70 else STEADY), None),
    ('0.9 a second from 70 s, two missing at its start',
     pack(160, rate=lambda t: 0.9 if t > 70 else STEADY, missing=[71, 72]), True),
    ('0.9 a second from 70 s, 13 s without readings',
     pack(160, rate=lambda t: 0.9 if t > 70 else STEADY, missing=range(71, 84)), True),
    ('a 150 s pack from 70 s, every reading',
     pack(180, rate=lambda t: 100 / 150 if t > 70 else STEADY), None),
    ('a 150 s pack from 70 s, five missing',
     pack(180, rate=lambda t: 100 / 150 if t > 70 else STEADY, missing=range(71, 76)), None),
    ('a 150 s pack from 70 s, seven missing',
     pack(180, rate=lambda t: 100 / 150 if t > 70 else STEADY, missing=range(71, 78)), True),
    ('a 10 s pack from 40 s', pack(48, rate=lambda t: 10.0 if t > 40 else STEADY), (40, 44)),
    ('a 20 s pack from 40 s', pack(55, rate=lambda t: 5.0 if t > 40 else STEADY), (40, 45)),
    ('a 40 s pack from 40 s', pack(70, rate=lambda t: 2.5 if t > 40 else STEADY), (40, 47)),
    ('5% from 40 s on', [(t, c if t < 40 else 5.0) for t, c in pack(70)], (41, 41)),
    ('a 90 s pack from takeoff', pack(60, rate=lambda t: 100 / 90), (13, 14)),
    ('a 110 s pack from takeoff', pack(90, rate=lambda t: 100 / 110), None),
    ('30 at once, and no reading after', pack(70, at_once(70, 30.0)), (72, 72)),
]


@pytest.mark.parametrize('what,samples,when', CASES, ids=[c[0] for c in CASES])
def test_sudden_drop_table(what: str, samples: Samples, when: object) -> None:
    """Each line of the boundary table, by hand and by the second telling."""
    until = samples[-1][0] + 5.0
    got, want = told(samples, until), expected(samples, until)
    assert (got is None) == (want is None), (what, got, want)
    if got is not None:
        assert abs(got - want) < 1e-6, (what, got, want)
    if when is None:
        # No reading follows the last of a trace: only a suspicion then would confirm.
        assert got is None, (what, got)
    elif when is True:
        assert got is not None, what
    else:
        assert when[0] - 1e-6 <= got <= when[1] + 1e-6, (what, got)


def test_sudden_drop_cases_are_all_there() -> None:
    """The table of 6.4 holds no line that is not tried here."""
    assert len(CASES) == 37 and len({c[0] for c in CASES}) == 37


@pytest.mark.parametrize('back,when', [(42.0, None), (42.2, 42.0)])
def test_sudden_low_reading_and_when_the_next_comes(back: float, when: Optional[float]) -> None:
    """One low reading at 40 s, then the baseline: at the deadline it clears, after not."""
    base = pack(39)
    low = 100.0 - STEADY * 40 - 15.0
    samples = base + [(40.0, low), (back, 100.0 - STEADY * back)]
    samples += [(back + k, 100.0 - STEADY * (back + k)) for k in range(1, 20)]
    got = told(samples, 60.0)
    assert got == (None if when is None else pytest.approx(when))
    if when is not None:                      # and the reading that comes too late undoes nothing
        d = SuddenDrop()
        for at, c in samples:
            d.take(at, c / 100.0)
            d.tick(at)
        assert d.confirmed is not None


def test_sudden_drop_repeats_and_line_stay_fixed() -> None:
    """While a suspicion waits, its line stays as it was, whatever the later samples are."""
    d = SuddenDrop()
    for at, c in pack(70, at_once(70, 10.5)):
        d.take(at, c / 100.0)
    since, line = d.suspect
    assert since == 70.0 and d.confirmed is None
    for k in range(1, 40):
        d.tick(70.0 + k * TICK)
        assert d.suspect == (since, line) and d.confirmed is None, k
    assert d.tick(72.0) and d.confirmed == 72.0
    assert not d.take(73.0, 1.0) and d.confirmed == 72.0


def test_sudden_drop_says_what_it_saw_over_a_gap() -> None:
    """A drop told across missing readings says how long there were none (section 5)."""
    d = SuddenDrop()
    for at, c in pack(160, rate=lambda t: 0.9 if t > 70 else STEADY, missing=range(71, 84)):
        d.take(at, c / 100.0)
        d.tick(at)
        if d.confirmed is not None:
            break
    assert 'no reading for 14 s' in d.why and 's before' in d.why


def test_sudden_drop_by_both_tellings_on_random_traces() -> None:
    """2000 random traces: the class and the second telling agree to the tick."""
    rng = random.Random(1)
    drops = none = 0
    for _ in range(2000):
        rate = rng.choice([STEADY, 0.3, 0.6, 0.9, 1.1])
        at, much = rng.uniform(5, 100), rng.choice([0, 6, 9.5, 10.5, 12, 30])
        long = rng.choice([0.5, 2, 9, 15])
        gap = rng.uniform(0, 110)
        t, samples, c = 0.0, [], 100.0
        while t < 120 and c > 2:
            if not gap < t < gap + rng.choice([0, 0, 4, 12]):
                c = 100 - rate * t - over(at, much, long)(t)
                samples.append((t, c + (rng.choice([-15, 15]) if rng.random() < 0.01 else 0)))
            t = round(t + rng.choice([1.0, 1.0, 1.0, 1.05, 1.2]), 2)
        got, want = told(samples, 125.0), expected(samples, 125.0)
        assert (got is None) == (want is None), (samples, got, want)
        if got is None:
            none += 1
        else:
            drops += 1
            assert abs(got - want) < 1e-6, (samples, got, want)
    assert drops >= 500 and none >= 300, (drops, none)

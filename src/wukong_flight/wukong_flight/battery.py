# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
The battery's charge as the flight is told it, and what is known of it when it is not.

The mission's budget (mission.py, battery_needed) asks one thing of this class: the
charge to budget on now, and whether a reading that has stopped ends the job by
itself. Three parts that share one clock and nothing else (OBSTACLE_AVOIDANCE.md L5):
the sample (the last charge received and when, each taken once), the rate (measured
between the samples received in flight; the highest is kept), and what is done with
no reading (ask). The clock is the caller's, the same for every time given here, and
nothing is ever taken off it.

This is the reference implementation of knowledge/skills/budget-on-a-reading-that-stops,
whose cases scripts/check.sh runs against it.
"""

import math
from typing import List, Optional, Tuple

READING, RECKONED, STOP = 'reading', 'reckoned', 'stop'


class ChargeReading:
    """The last charge received, the rate it is spent at, and what holds without one."""

    def __init__(self, rate: float = 1.0 / 900.0, measure: float = 20.0, window: float = 60.0,
                 fresh: float = 5.0, silent: float = 30.0) -> None:
        """
        Set the rate to go by until one is measured, and the times, all in seconds.

        rate: of a full charge, a second. measure: between two samples for a rate to
        be measured between them. window: the stretch a recent rate is measured over.
        fresh: for which a sample is the reading. silent: after the last sample for
        which a charge reckoned from it is still budgeted on.
        """
        self.default, self.measure, self.window = rate, measure, window
        self.fresh_for, self.silent = fresh, silent
        self.last = math.nan         # the last charge received, 0 to 1
        self.at = -math.inf          # when it was received
        self.top = 0.0               # the highest rate measured in this flight
        self._first: Optional[Tuple[float, float]] = None
        self._samples: List[Tuple[float, float]] = []

    def take(self, at: float, charge: float, flying: bool) -> bool:
        """
        Take a sample received at the time at; return whether it was new.

        A sample given again (a link repeats its last one until the next) is taken
        once: by the time it was received, not the time it is read. flying: whether
        the charge was being spent as in flight, so that a rate may be measured
        from it.
        """
        if not at > self.at:
            return False
        self.last, self.at = charge, at
        if flying:
            if self._first is None:
                self._first = (at, charge)
            self._samples.append((at, charge))
            while at - self._samples[0][0] > self.window:
                self._samples.pop(0)
            self.top = max(self.top, self.measured())
        return True

    def measured(self) -> float:
        """
        Return the rate measured between the samples taken flying, 0.0 if not yet.

        The higher of the rate since the first of them and the rate over the last
        window, each where measure seconds lie between its samples. Once there is one
        there always is: the first sample stays, and the times only grow.
        """
        if not self._samples:
            return 0.0
        t1, c1 = self._samples[-1]
        rates = [(c0 - c1) / (t1 - t0)
                 for t0, c0 in ([self._first] if self._first else []) + self._samples[:1]
                 if t1 - t0 >= self.measure]
        return max(rates, default=0.0)

    def timed(self) -> bool:
        """
        Whether samples of the flight lie measure seconds apart: its rate is its own now.

        Not whether a rate came of them: a charge told in whole percent may not have
        fallen yet, and is then one that is spent slowly.
        """
        return (self._first is not None
                and self._samples[-1][0] - self._first[0] >= self.measure)

    def rate(self) -> float:
        """Return the rate a sample is reckoned on with: the highest there is a reason for."""
        return max(self.top, self.default)

    def fresh(self, now: float) -> bool:
        """Whether there is a reading: a sample received no more than fresh seconds ago."""
        return now - self.at <= self.fresh_for

    def charge(self, now: float) -> float:
        """
        Return the charge to budget on: the last sample, reckoned on to now.

        The last charge received less what the time since has taken at the highest
        rate measured in this flight (the default where none was). The same a second
        after a sample as 20 s after the last one there will be, so a reading that
        stops leaves the budget where it was. NaN where no charge was ever received.
        """
        if math.isnan(self.last):
            return math.nan
        return self.last - self.rate() * max(0.0, now - self.at)

    def lost(self, now: float) -> str:
        """
        Say why, with no reading, there is nothing left to go on; '' where there is.

        No sample for silent seconds: a reckoning is no reading. Or no reading (no
        sample for fresh seconds) and no rate measured in this flight to reckon on
        with: the default is a guess, and a battery of 90 s spends ten times one of
        15 min.
        """
        age = now - self.at
        if age <= self.fresh_for:
            return ''
        last = ('none was received' if math.isnan(self.last)
                else f'the last one {100 * self.last:.0f}%')
        if age > self.silent:
            return f'no battery reading for {self.silent:.0f} s ({last})'
        if not self.top:
            return (f'no battery reading for {self.fresh_for:.0f} s and no rate measured in '
                    f'this flight to reckon the charge with ({last})')
        return ''

    def ask(self, now: float) -> Tuple[float, str]:
        """
        Return the charge to budget on and what it is: a reading, reckoned, or stop.

        Stop: nothing to go on. On the ground, do not take off; in flight, go home.
        """
        if self.lost(now):
            return self.charge(now), STOP
        return self.charge(now), READING if self.fresh(now) else RECKONED


class SuddenDrop:
    """
    Tells a charge that falls away at once from one that is spent.

    docs/designs/sudden-battery-drop.md, 4.4. A sample of the flight is held against what
    the charge of about ten seconds before leads to expect; one that far below it raises
    a suspicion, and the next sample, or none within wait seconds, settles it. Nothing
    here looks at the budget, and nothing the budget does changes what this says.
    """

    def __init__(self, rate: float = 1.0 / 900.0, loss: float = 0.10, before: float = 10.0,
                 measure: float = 20.0, wait: float = 2.0) -> None:
        """
        Set what is a drop: loss, of a full charge, below what was to be expected.

        rate: of a full charge, a second, until the flight has shown its own over measure
        seconds. before: how long before a sample the ones it is held against end. wait:
        s for the sample that settles a suspicion.
        """
        self.default, self.loss = rate, loss
        self.before, self.measure, self.wait = before, measure, wait
        self.confirmed: Optional[float] = None       # when, on the clock of the samples
        # The suspicion: when its sample was received, and the line the next is held to,
        # both as they were then.
        self.suspect: Optional[Tuple[float, float]] = None
        self.why = ''                                # what was seen, for the log
        self.closest = math.inf      # the least any sample lay above its line, of a charge
        self._samples: List[Tuple[float, float]] = []
        self._first: List[Tuple[float, float]] = []

    @staticmethod
    def _middle(three: List[Tuple[float, float]]) -> Tuple[float, float]:
        """Return the sample with the middle charge; of equal ones, by when they came."""
        return sorted(three, key=lambda s: s[1])[1]

    def line(self, at: float) -> Optional[Tuple[float, float]]:
        """Return (the charge a sample at the time at must be above, its reference's time)."""
        old = [s for s in self._samples if at - s[0] >= self.before - 1e-9]
        if len(old) < 3:
            return None
        t, q = self._middle(old[-3:])
        t0, q0 = self._middle(self._first)
        rate = (q0 - q) / (t - t0) if t - t0 >= self.measure - 1e-9 else self.default
        return q - rate * (at - t) - self.loss, t

    def take(self, at: float, charge: float) -> bool:
        """
        Take a new sample of the flight, in the order received; return whether it settles it.

        A sample that settles a suspicion as nothing is then held to its own line.
        """
        if self.confirmed is not None:
            return False
        if self.suspect is not None:
            since, line = self.suspect
            if at > since + self.wait + 1e-9:
                return self.tick(at)            # too late to clear it
            if charge <= line + 1e-9:
                self.confirmed = at
                self.why += f', then {100 * charge:.1f}% after {at - since:.1f} s'
                return True
            self.suspect = None
        last = self._samples[-1][0] if self._samples else at
        if len(self._first) < 3:
            self._first.append((at, charge))
        self._samples.append((at, charge))
        limit = self.line(at)
        if limit is not None:
            self.closest = min(self.closest, charge - limit[0])
            if charge <= limit[0] + 1e-9:
                self.suspect = (at, limit[0])
                self.why = (f'{100 * charge:.1f}% where {100 * (limit[0] + self.loss):.1f}% was '
                            f'to be expected, by the charge of {at - limit[1]:.0f} s before')
                if at - last > 2.0:
                    self.why += f' (no reading for {at - last:.0f} s before it)'
        # What no line needs any more: older than three that are old enough already.
        while len(self._samples) > 3 and at - self._samples[3][0] >= self.before + 1e-6:
            self._samples.pop(0)
        return False

    def tick(self, now: float) -> bool:
        """Return whether a suspicion nothing followed is confirmed now; after take()."""
        if self.confirmed is not None or self.suspect is None:
            return False
        since = self.suspect[0]
        if now < since + self.wait - 1e-9:
            return False
        self.confirmed = now
        self.why += f', then no reading for {now - since:.1f} s'
        return True

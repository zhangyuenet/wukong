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

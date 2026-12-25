#!/usr/bin/env python3
# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
The drop that meets the drone in a turnabout (docs/designs/sudden-battery-drop.md, 6.1).

    python3 sim/turnabout.py <run_task.log>      exit status 0 once the leg has begun

The charge is dropped as the drone flies away on a long leg, facing the way it goes. The
first low reading turns it for home, the way back lies behind it, and the next reading
confirms the drop amid that turn: the three first flights sank there. begun says when to
drop (scripts/eval_m2.sh, BATTERY_STEP=turnabout); met says, from the trace and the true
heading, whether the turn was really met (sim/fault_check.py drop --turnabout).
"""
import bisect
import math
import re
import sys
from typing import List, Optional, Sequence, Tuple

LEG = re.compile(r'skill \d+/\d+: go to N (-?[\d.]+) E (-?[\d.]+) alt -?[\d.]+'
                 r'(?:, facing N (-?[\d.]+) E (-?[\d.]+))?')
PHOTO = re.compile(r'skill \d+/\d+: take photo ".*gutter')
LONG = 6.0             # m, the shortest leg to drop the charge on
AHEAD = math.radians(15)      # the leg faces the way it goes, within this
BEFORE = (0.5, 1.5)    # s from the turn for home to the confirmation
ASKED = 120.0          # deg, the least turn asked for
LEFT = 60.0            # deg of it, the least still to be flown at the confirmation
TURNING = 20.0         # deg/s, the least rate there
SPAN = 0.3             # s to each side, over which that rate is taken


def _facing(m: 're.Match') -> Optional[float]:
    """
    Return the heading a leg's line in the log asks for, or None.

    From points written to 0.1 m: the nearest a way back faces is 0.6 m on, so to about
    10 degrees, where the turns met are 150 and more.
    """
    if m.group(3) is None:
        return None
    n, e, to_n, to_e = map(float, m.groups())
    return math.atan2(to_e - e, to_n - n)


def begun(lines: Sequence[str]) -> bool:
    """Whether a leg of LONG or more, facing the way it goes, has begun among the photos."""
    at, among = None, False
    for line in lines:
        among = among or bool(PHOTO.search(line))
        m = LEG.search(line)
        if m is None:
            continue
        to = float(m.group(1)), float(m.group(2))
        if among and at is not None and math.dist(at, to) >= LONG:
            facing = _facing(m)
            along = math.atan2(to[1] - at[1], to[0] - at[0])
            if facing is not None and abs(math.remainder(facing - along, math.tau)) <= AHEAD:
                return True
        at = to
    return False


def _heading(rows: Sequence[dict], t: float) -> Optional[float]:
    """Return the true heading at t, between the two poses round it; None if none are near."""
    k = bisect.bisect_left([r['t'] for r in rows], t)
    if not 0 < k < len(rows) or rows[k]['t'] - rows[k - 1]['t'] > 1.0:
        return None
    a, b = rows[k - 1], rows[k]
    part = (t - a['t']) / max(b['t'] - a['t'], 1e-6)
    return a['heading'] + part * math.remainder(b['heading'] - a['heading'], math.tau)


def met(trace: 'object', rows: Sequence[dict], confirmed: float
        ) -> Tuple[List[str], List[str]]:
    """Return (the turn's figures, why the drop did not come amid a turnabout for home)."""
    again = ': no valid flight of this case, to be flown again'
    turned = [r['t'] for r in trace.of('budget') if r['t'] <= confirmed]
    legs = [(r['t'], m) for r in trace.of('event') if turned
            and turned[-1] - 1e-6 <= r['t'] < confirmed
            for m in [LEG.search(r['what'])] if m]
    if not legs:
        return [], ['TURN NOT MET: no way home had begun when the drop was confirmed' + again]
    t, m = legs[0]
    want, had, now = _facing(m), _heading(rows, t), _heading(rows, confirmed)
    ends = [_heading(rows, confirmed + s) for s in (-SPAN, SPAN)]
    if want is None or had is None or now is None or None in ends:
        return [], ['TURN NOT MET: no heading asked for, or no true heading there' + again]
    asked = abs(math.degrees(math.remainder(want - had, math.tau)))
    left = abs(math.degrees(math.remainder(want - now, math.tau)))
    rate = abs(math.degrees(math.remainder(ends[1] - ends[0], math.tau))) / (2 * SPAN)
    said = (f'turned for home {confirmed - t:.1f} s before the drop was confirmed, by '
            f'{asked:.0f} deg; {left:.0f} deg left there, turning at {rate:.0f} deg/s')
    good = (BEFORE[0] <= confirmed - t <= BEFORE[1] and asked >= ASKED and left >= LEFT
            and rate >= TURNING)
    return [said], [] if good else [f'TURN NOT MET: {said}{again}']


if __name__ == '__main__':
    with open(sys.argv[1], encoding='utf-8', errors='replace') as log:
        sys.exit(0 if begun(log.read().splitlines()) else 1)

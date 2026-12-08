#!/usr/bin/env python3
# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
Record how the machine is stalled while a scenario flies, for the evaluation.

    python3 sim/system_sampler.py OUT.jsonl     # until SIGTERM; prints a summary

Twice a second it appends one JSON line: wall time, and over the half second
before it the milliseconds some or all tasks waited for the processor, the disk
or memory (Linux pressure stall information, /proc/pressure), the pages swapped
in and out, the major page faults, and the tasks running and blocked on the
disk. On SIGTERM it prints the worst half seconds, to tell a flight that failed
on the machine from one that failed on its own.

Written for the stops of 2026-12-07: the mission node, PX4's status or both
went quiet for 0.5 to 30 s, and the flight landed.
"""

import json
import signal
import sys
import time
from typing import Dict

PERIOD = 0.5        # s
MAX_HOURS = 3.0     # stop by itself after this, in case it is left running


def _pressure() -> Dict[str, int]:
    """Cumulative stall times (us) from /proc/pressure: cpu_some, io_some, io_full, ..."""
    out = {}
    for kind in ('cpu', 'io', 'memory'):
        try:
            with open(f'/proc/pressure/{kind}') as f:
                for line in f:
                    level, *fields = line.split()
                    total = dict(x.split('=') for x in fields)['total']
                    out[f'{kind}_{level}'] = int(total)
        except OSError:
            pass
    return out


def _vmstat() -> Dict[str, int]:
    out = {}
    with open('/proc/vmstat') as f:
        for line in f:
            k, v = line.split()
            if k in ('pswpin', 'pswpout', 'pgmajfault'):
                out[k] = int(v)
    with open('/proc/stat') as f:
        for line in f:
            if line.startswith(('procs_running', 'procs_blocked')):
                k, v = line.split()
                out[k] = int(v)
    return out


def main() -> int:
    path = sys.argv[1]
    stop = []
    signal.signal(signal.SIGTERM, lambda *_: stop.append(1))
    signal.signal(signal.SIGINT, lambda *_: stop.append(1))
    worst: Dict[str, tuple] = {}            # key -> (value, wall time)
    last_p, last_v = _pressure(), _vmstat()
    end = time.monotonic() + MAX_HOURS * 3600
    with open(path, 'w') as out:
        while not stop and time.monotonic() < end:
            time.sleep(PERIOD)
            p, v = _pressure(), _vmstat()
            row = {'t': round(time.time(), 2)}
            for k in p:
                row[k] = round((p[k] - last_p.get(k, p[k])) / 1000)          # ms
            for k in ('pswpin', 'pswpout', 'pgmajfault'):
                row[k] = v.get(k, 0) - last_v.get(k, 0)
            row['running'], row['blocked'] = v.get('procs_running'), v.get('procs_blocked')
            out.write(json.dumps(row) + '\n')
            out.flush()
            for k, x in row.items():
                if k != 't' and x is not None and x > worst.get(k, (0, 0))[0]:
                    worst[k] = (x, row['t'])
            last_p, last_v = p, v
    print('[system] the worst half second: ' + ', '.join(
        f'{k} {x} at {time.strftime("%H:%M:%S", time.localtime(t))}'
        for k, (x, t) in sorted(worst.items())))
    return 0


if __name__ == '__main__':
    sys.exit(main())

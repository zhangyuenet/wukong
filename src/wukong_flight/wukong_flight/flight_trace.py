# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
What a flight's scorer needs and the log does not say, written as the flight goes.

One JSON object a line, numbered from 0 in the order written, from `start` (the
mission begins to fly) to `end` (it has finished): a file that stops before `end`, or
with a number missing, was cut short, and proves nothing about the rest of the flight.
docs/designs/sudden-battery-drop.md, section 6.1 and AC8. The kinds of record (k), each
with the link clock's time t of the tick it belongs to:

    start, end    the flight's two ends; end: phase, failure
    tick          gap: s since the setpoint before was sent (this one's sending, or the
                  tick's end where none is sent); step: s the mission's own step took;
                  phase; sent: whether a setpoint was sent
    battery       a charge the link received, once: at (when), charge, phase, armed
    command       what was sent to PX4
    event         a line of the mission's log
    others        the keeper's rounds, the emergency's states (their own modules say)

Adding a record costs the caller a put on a queue: a thread of its own writes the file.
"""

import json
import math
import queue
import threading
import time
from typing import Optional


class FlightTrace:
    """Write records to a file from a thread of its own; add() never waits for the disk."""

    def __init__(self, path: str) -> None:
        self.path = path
        self._queue: 'queue.SimpleQueue[Optional[dict]]' = queue.SimpleQueue()
        self._written = 0
        self._thread = threading.Thread(target=self._write, name='trace', daemon=True)
        self._thread.start()

    def add(self, kind: str, **fields: object) -> None:
        """Record one thing. From any thread; the order is that of the calls."""
        self._queue.put({'k': kind, **fields})

    def close(self, timeout: float = 10.0) -> None:
        """Write what is waiting and close the file."""
        if self._thread.is_alive():
            self._queue.put(None)
            self._thread.join(timeout)

    def _write(self) -> None:
        with open(self.path, 'w', encoding='utf-8') as f:
            while True:
                record = self._queue.get()
                if record is None:
                    return
                f.write(json.dumps({'n': self._written, **{k: _plain(v) for k, v
                                                           in record.items()}},
                                   separators=(',', ':')) + '\n')
                self._written += 1
                if self._queue.empty():
                    f.flush()


def _plain(v: object) -> object:
    """Return v as JSON holds it: no NaN or infinity, and floats no finer than needed."""
    if isinstance(v, float):
        return round(v, 5) if math.isfinite(v) else None
    if isinstance(v, (list, tuple)):
        return [_plain(x) for x in v]
    if isinstance(v, dict):
        return {str(k): _plain(x) for k, x in v.items()}
    return v


class TickClock:
    """Measure, each tick, the time since the setpoint before and the mission's own step."""

    def __init__(self) -> None:
        self._sent: Optional[float] = None
        self.gap = 0.0
        self.step = 0.0

    def stepped(self, began: float) -> None:
        """Note that the mission's step, begun at began (time.monotonic), is over."""
        self.step = time.monotonic() - began

    def tick(self, sent: bool) -> None:
        """Note the tick's setpoint as sent now, or that none was."""
        now = time.monotonic()
        self.gap = 0.0 if self._sent is None else now - self._sent
        if sent:
            self._sent = now

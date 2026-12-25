# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""The flight's trace: whole, in order, readable, and never a wait for the caller."""

import json
import math
import threading
import time

from wukong_flight.flight_trace import FlightTrace, TickClock


def _read(path):
    with open(path, encoding='utf-8') as f:
        return [json.loads(line) for line in f]


def test_records_are_numbered_in_the_order_they_were_added(tmp_path):
    trace = FlightTrace(str(tmp_path / 't.jsonl'))
    trace.add('start', t=1.0)
    trace.add('tick', gap=0.05, sent=True)
    trace.add('end', phase='done')
    trace.close()
    got = _read(trace.path)
    assert [r['n'] for r in got] == [0, 1, 2]
    assert [r['k'] for r in got] == ['start', 'tick', 'end']


def test_what_json_has_no_word_for_is_left_empty(tmp_path):
    trace = FlightTrace(str(tmp_path / 't.jsonl'))
    trace.add('battery', charge=math.nan, at=-math.inf, place=(1.0, 2.123456789), more={'a': 1})
    trace.close()
    r = _read(trace.path)[0]
    assert r['charge'] is None and r['at'] is None
    assert r['place'] == [1.0, 2.12346] and r['more'] == {'a': 1}


def test_several_threads_lose_nothing(tmp_path):
    trace = FlightTrace(str(tmp_path / 't.jsonl'))

    def write(who):
        for k in range(500):
            trace.add('x', who=who, count=k)
    threads = [threading.Thread(target=write, args=(w,)) for w in range(4)]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    trace.close()
    got = _read(trace.path)
    assert [r['n'] for r in got] == list(range(2000))
    for w in range(4):
        assert [r['count'] for r in got if r['who'] == w] == list(range(500))


def test_the_clock_measures_from_the_setpoint_before(tmp_path):
    clock = TickClock()
    clock.tick(True)
    assert clock.gap == 0.0                       # nothing was sent before it
    time.sleep(0.02)
    clock.tick(False)                             # a tick that sends none
    time.sleep(0.02)
    clock.tick(True)
    assert 0.04 <= clock.gap < 1.0                # still from the last one sent
    began = time.monotonic()
    time.sleep(0.01)
    clock.stepped(began)
    assert 0.01 <= clock.step < 1.0

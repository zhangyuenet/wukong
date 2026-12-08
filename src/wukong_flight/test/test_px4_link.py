# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""PX4's time as the positions tell it, and how messages arrived."""

import pytest

from wukong_flight.px4_link import Arrivals, Pace, POSITION_STEP_MAX_S, Px4Time


def test_px4_time_sums_the_steps_between_positions():
    clock = Px4Time()
    for i in range(51):
        clock.add(1_000_000 + 20_000 * i)           # 50 Hz for 1 s
    assert clock.now == pytest.approx(1.0)


def test_a_jump_of_the_stamps_or_a_lost_position_adds_at_most_a_step():
    """The DDS client's new clock offset moved the stamps on by 3 s between two positions."""
    clock = Px4Time()
    clock.add(1_000_000)
    clock.add(4_020_000)
    assert clock.now == pytest.approx(POSITION_STEP_MAX_S)
    clock.add(3_000_000)                             # and back: never less time
    assert clock.now == pytest.approx(POSITION_STEP_MAX_S)


def test_a_slowed_simulation_leaves_the_status_young_in_px4_time():
    """At a quarter of real time a status every 0.5 s of PX4 time comes every 2 s."""
    clock, status_at = Px4Time(), 0.0
    for i in range(200):                             # 4 s of PX4 time, 16 s of real time
        clock.add(20_000 * i)
        if i % 25 == 0:
            status_at = clock.now
        assert clock.now - status_at <= 0.5 + 1e-9


def test_arrivals_keep_the_longest_wait_and_px4_time_over_it():
    a = Arrivals()
    a.add(10.0, 1.0)
    a.add(10.5, 1.5)
    a.add(12.5, 2.0)                                 # 2 s of waiting, 0.5 s of PX4 time
    a.add(13.0, 2.5)
    assert (a.count, a.longest, a.longest_at, a.longest_px4) == (4, 2.0, 12.5, 0.5)
    assert 'the longest wait 2.00 s' in a.describe()


def test_pace_finds_the_slowest_stretch():
    p = Pace()
    for i in range(41):                              # 4 s at real time, 4 s at a quarter
        now = i * 0.2
        p.add(now, now if now <= 4.0 else 4.0 + (now - 4.0) / 4)
    assert p.slowest[0] == pytest.approx(0.25)
    assert p.describe().startswith('0.62 of real time, 0.25 over the slowest 2 s')

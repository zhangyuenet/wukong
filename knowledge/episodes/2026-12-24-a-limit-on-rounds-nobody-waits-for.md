---
id: 2026-12-24-a-limit-on-rounds-nobody-waits-for
date: 2026-12-24
kind: fix
topic: software-under-load
skills: []
conditions:
  data: simulation
  platform: a planner thread beside a 20 Hz control loop in one Python process, in a virtual machine whose speed varies
  sensor: a voxel map from two depth cameras
  scene: two simulated houses, one with trees
  phase: ordinary flight, minutes before a fault
sources:
  commits: [cc1c9d2]
  runs: [log/eval_m2/20261224-202700/basic, log/eval_m2/20261224-210033/tree_corner]
  cases: []
---

# A limit on rounds nobody waits for

## What happened

A thread searches the map once a second for ways to the ground, so that one is at hand
when a fault comes. The acceptance check held each of its rounds to 0.4 s. During the
acceptance flights two rounds took 0.495 and 0.557 s, both in ordinary flight, about eight
minutes before the fault. All that the fault needed was on time.

## Why

The limit had been written for the time the vehicle waits after a fault, and applied to
every round because that was simpler to say. But the vehicle uses only a list made for the
place where it has stopped. No list from ordinary flight is ever used, so a slow round then
delays nothing, unless it is still under way when the fault comes.

One of the two rounds ran while a large decision was being made in the same process, the
other while the whole machine was slow. That this made them slow is likely, not shown.

## What changed

The limit binds what an emergency depends on: a round under way as the fault is confirmed,
every round after it, and the time from the stop to the first list with any wait for an
earlier round counted in. Rounds over before the fault are measured and told, and fail
nothing. The check was changed after flights had failed it, so the change went to the
reviewer and the owner first, and the failed verdicts stay with the flights.

## Evidence

- 32 flights with a fault: of 15,922 rounds over before it 4 took more than 0.4 s (0.620 s
  at most); of 877 after it none (0.293 s at most); 3 were under way at it (0.063 s at most).
  All 32 first lists came within 0.41 s, of 1.5 s allowed.
- The changed scorer is tried on a round of 0.45 s before the fault (passes), under way at it
  and after it (both fail), and on a list late only because it waited (fails).

## Lesson

Put a time limit on what somebody waits for, from the event to the answer with all queueing
in it, not on every run of the worker that makes the answer. Before loosening a check that
has just failed, show what the old limit protected and which limit protects it now.

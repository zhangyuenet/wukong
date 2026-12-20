---
id: 2026-12-19-scan-100-before-scan-11
date: 2026-12-19
kind: fix
topic: replaying-decisions
skills: []
conditions:
  data: simulation (Gazebo Harmonic, PX4 SITL), the scans each run saved, read again offline
  platform: simulated x500, sensor class A+D
  sensor: a forward and a down depth camera, two scans a station, 102 to 116 scans a survey
  scene: tree_corner mostly; also driveway, tree_front and two_storey
  phase: after the flight, measuring again from what it recorded
sources:
  commits: []
  runs: [log/eval_m2/20261219-171120, log/eval_m2/20261206-030808,
         log/eval_m2/20261218-212141, log/eval_m2/20261218-213813]
  cases: []
---

# Scan 100 came before scan 11

## What happened

A target's outline was measured again from three flights' saved scans. Two came out to the
centimetre as in flight. The third gave a corner fewer, and heights up to 0.15 m off.
Nothing had failed: the scans were read, lined up and measured as always.

## Why

A run saves its scans as `scan00`, `scan01` and so on, and the poses and labels as lists
in the same order. `sim/scan_replay.py` sorted the names as text. With more than 100
scans, `scan100` to `scan109` come before `scan11`, and from there on every scan took
another's pose and label.

When the tool was written a survey had about 40 scans. The down camera doubled that, and
from 2026-12-06 the surveys with many stations passed 100. The result still looked like a
house: lining up turns and shifts each scan onto the others, and hid much of it.

## What changed

`scan_replay.load_run` and the ground skill's `extract_cases.py` sort by the number. The
flight itself never reads these files.

## Evidence

- The 33 kept runs with more than 100 scans, each scan turned by the correction the
  flight saved, against the points the flight saved: before, 74 to 87 scans of each run
  lay more than 2 cm off, the worst 29 to 65 m; now none does, 1.5 mm at most.
- A unit test with 110 scans, which failed before.
- What had been measured through it, measured again:
  - 2026-12-07, the eaves of 53 surveys, one of them with over 100 scans: one missed eave
    fewer, before that day's change and after it alike.
  - 2026-12-19, the trials behind the outline's heights, on flights nearly all over 100
    scans: the rules and the decision stand, some figures change.
  - The ground skill's cases come from runs of 39 to 41 scans: unchanged.
  Both episodes have a Correction.

## Lesson

Data read again in the wrong order can still give a likely answer, above all when a later
step corrects errors. Before trusting a replay, compare it with something the robot worked
out and saved from the same data, and do so again when the amount of data grows. Sort
numbered names by the number: a fixed width runs out.

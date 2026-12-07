---
id: 2026-12-07-lining-up-grew-with-the-square-of-the-scans
date: 2026-12-07
kind: fix
topic: software-under-load
skills: []
conditions:
  data: simulation (Gazebo flights' recorded decisions, replayed offline)
  platform: X500 quadcopter with PX4's gimbal, a forward and a down-looking depth camera
    (class A+D), PX4 SITL, Gazebo; the mission node in Python, its decisions in a worker
    thread, Mission waiting 30 s for each
  sensor: the survey's depth scans, forward and down, lined up with each other
    (register.align_scans)
  scene: two_storey_below_lip, two_storey, tree_front, tree_corner, basic,
    close_neighbours_prior
  phase: the survey's last decision (lining the scans up, measuring the eaves,
    planning the photos)
sources:
  commits: []
  runs: [log/eval_m2/20261206-160703/two_storey_below_lip,
    log/eval_m2/20261206-171648/two_storey]
  cases: []
---

# Lining up grew with the square of the scans

## What happened

In Gazebo, two_storey_below_lip surveyed the house, 28 stations, and then hovered for
30 s: "decide "survey step" timed out, going on with the plan". The rest of the plan was
the way home. Two seconds later the decision's answer came, 7 eaves and the photos
planned, too late: it flew home and photographed nothing.

That decision, the survey's last, had taken 2 to 5 s in Gazebo until 2026-12-05. From
PR 19 on it took 10 to 24 s, once 30.1 s, in every scene with a sizeable house. No flight
had failed on it before, so it went unnoticed.

## Why

PR 19 added the down-looking depth camera. Each survey station now scans twice, forward
and down, and a survey that lined up about 20 scans lines up about 46.

Lining up turns each scan onto the planes of all the others (`register.align_scans`):
four passes, each scan in turn, at two or three voxel sizes. The planes of "all the
others" were made afresh from their points every time: 46 scans x 11 models, each from
some 130,000 points. The cost grows with the square of the number of scans; with 46 it
was 9 of the 13 s the decision took offline. In flight the same work, beside Gazebo and
PX4 on the same machine, takes about 1.6 times as long.

## What changed

A voxel's plane depends only on its points' count, their sum and the sum of their outer
products, and those add up. So the sums of all the scans are kept, one scan's taken away
where it has points to get the planes of the others, and a scan that moves takes its sums
away from where it was and adds them where it is (`register._Together`). Elsewhere the
planes are those of all the scans. The planes are the same as made from the points, to
1e-9 m (a unit test checks it, after moves).

On the way a second fault showed. Voxels whose points lie in a row have both smaller
spreads at rounding's size, 1e-13 m^2 and under. The old test (smallest spread under a
fifth of the middle one) passed or failed them by rounding, and gave them a normal at
random. In two_storey's survey, 17 of the 2595 planes at 1 m were such rows, and summing
in another order changed which. A plane now needs a spread of a millimetre or more across
it (`register.SPREAD`); the next least spread there was 1.1 mm.

## Evidence

- The recorded decisions of `log/eval_m2/20261206-171648/two_storey`, replayed: the
  last decision took 13.1 s, 9.1 s of it in `align_scans`, 8.0 s of that making planes
  (561 of them).
- Six recorded surveys (68 to 98 scans, 46 to 60 lined up): `align_scans` took 1.4 to
  9.3 s before, 0.4 to 1.7 s now. With the same floor on both, the results are the same
  to 1.5e-9 m.
- Against the truth (`sim/scan_replay.py`'s fit of each scan to the scene), in 22 Gazebo
  surveys of 2026-12-05 and -06, 529 scans that fit it: the heading left after lining up
  was 0.49 deg rms before, 0.50 now; over 3 deg 3 and 3; worst 4.02 and 3.98 deg.
- The eaves measured from 53 such surveys: 55 missed and 6 extra before, 54 and 7 now.
  Three surveys differ, each an eave already near the edge of being found: basic's
  south gutter (2026-12-05), already 0.40 m off its line, broke into two, an extra;
  two_storey (2026-12-06), one extra; close_neighbours (2026-12-06), one missed and one
  extra fewer. In basic the scans' headings moved less than 0.05 deg; main's code with
  the same floor gives the same eaves as now.
- The survey's last decision, replayed (offline, before / now): two_storey_below_lip
  10.7 / 4.8 s (30.1 s in Gazebo, timed out); two_storey 11.6 / 4.7 s (20.8 s);
  tree_front 9.1 / 7.4 s (23.9 s), most of what is left checking the photo routes
  through the voxel map (`VoxelMap.first_blocked`), which grows with the house, not with
  the square of the scans. In Gazebo the same decisions took 2 to 3 times as long.

## Lesson

A step that runs once per flight is still on the clock: its cost grows with the data,
and the data grows with each sensor added. Time it when a sensor is added, and keep work
that pairs every item with every other out of a decision with a deadline: keep sums
that add up, and take one item away.

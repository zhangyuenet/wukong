---
id: 2026-11-30-scan-alignment-robust-kernel
date: 2026-11-30
kind: fix
topic: scan-alignment
skills: []
conditions:
  data: simulation (Gazebo runs replayed offline)
  platform: X500 quadcopter, PX4 SITL; heading estimate off by -6 deg after takeoff, then
    within about 2.5 deg, differently for each scan
  sensor: forward-looking depth camera, level, 640x480, 73 deg horizontal field of view,
    10 m and 18.5 m depth range, every 4th pixel
  scene: two_storey (two-storey detached house with a garage and a porch); all six scenes
    for the regression
  phase: survey, lining up the scans before the eaves are measured
sources:
  commits: []
  runs: [log/eval_m2/20261129-133955/two_storey, log/eval_m2/20261130-175102]
  cases: []
---

# A scan with few walls turned the wrong way

## What happened

wukong lines up the scans of a survey before it measures the eaves
(`register.align_scans`). Each scan is turned about the vehicle's position and shifted a
little, onto the planes (walls, roofs, ground) of all the other scans, point to plane.

At a 10 m depth range, in Gazebo, `two_storey` failed: the last low-ring station, which
saw the porch, the ground and little wall, was turned +8.2 deg where -1.5 deg was needed.
The merged map got a false 11.9 m eave, and four gutter sections were not inspected.
Replaying the run's scans with other random samples, 2 of 6 replays turned some scan
about 7 deg the wrong way. At 18.5 m none did.

## Why

The heading was refined by least squares on every point within a gate of 0.5 m of a
plane in its voxel. A point 0.4 m off its plane (a wall seen in the wrong voxel, a porch
post, an eave over the ground) pulled as hard as a point on one.

For a scan with many walls, the good points outweigh the others. For a scan with few,
the least-squares minimum lay far from the heading that put the most points on walls.
For the failing scan, the count of points within 0.15 m of a wall peaked at +2 deg. The
refinement went to +5 deg, where the count was a third of the peak. Each plane size (1 m,
0.6 m, 0.3 m) gave another minimum, and the scan swung several degrees between them. The
0.3 m planes matched almost nothing at 10 m.

## What changed

Each point is weighted by its distance `r` from its plane with a Geman-McClure kernel,
`w = (k² / (k² + r²))²`, with `k = 0.15 m`. A point 0.15 m off counts a quarter, 0.3 m
off 1/25. Nothing else changed.

Tried and not adopted, all measured with the replay below:
- After the refinement, refuse a move that puts fewer points on the other scans' walls
  (2026-11-29). Better at 10 m, worse on older 18.5 m runs: false eaves 3 → 13.
- Search the heading again in every pass and refine only within 1 deg of the search.
  Worse: the search itself is unreliable at 10 m and walks away over the passes (worst
  error 16 deg, false eaves 3 → 23).
- A prior that pulls the heading towards zero, or towards the neighbouring scans'
  corrections. The results did not change steadily with the prior's weight. Worse, a
  -6 deg error was no longer corrected at all. The reason: the cost counts only the
  points inside the gate. A point pushed out of the gate stops costing anything, so the
  prior can always win.
- Freeze the heading when fewer than 30 wall points match. Worse at both ranges: early in
  a refinement, few points match yet, and freezing then stops the scan converging.
- A kernel width of 0.1 m. It lost the far walls at 18.5 m: worst 9.5 deg. A width of
  0.25 m was worse at 10 m. Widening it with each point's distance was no better than
  0.15 m.

## Evidence

Replayed offline, against each scan fitted to the true world (`sim/scan_replay.py`):
- 13 runs at 10 m, with 6 sampling seeds;
- 77 runs at 18.5 m, with 2 seeds.

"With walls" means a scan whose own points form at least five wall planes of 0.6 m.
Scans with no walls (only ground) have no heading to find.

| Range | Version | Scans with walls: rms | over 3 deg | worst | Eaves missed / extra |
|---|---|---|---|---|---|
| 10 m | before | 0.44 deg | 2 | 7.2 deg | 20 / 3 |
| 10 m | kernel | 0.25 deg | 0 | 1.0 deg | 24 / 1 |
| 18.5 m | before | 0.25 deg | 0 | 1.9 deg | 2 / 9 |
| 18.5 m | kernel | 0.23 deg | 0 | 2.0 deg | 0 / 10 |

How to read the eave columns:
- Aligned to the truth, the same scans give 18 missed / 0 extra at 10 m and 0 / 4 at
  18.5 m.
- At 10 m, the four more missed are two `two_storey` eaves seen only in part. Whether
  such an eave is found flips with differences of a few tenths of a degree in one scan.
  Putting either of two scans at its true pose brings it back.

Scans with no walls were still turned more than 3 deg 6 times (23 before). This is
harmless: turned level ground is still level ground.

The time is unchanged: a median of 1.7 s at 10 m and 7.7 s at 18.5 m.

A unit test reproduces the mechanism on a synthetic house. A camera 9 m in front of a
wall sees a hedge 0.25–0.3 m in front of the wall, and no other scan saw it. The old fit
came out 1.2 deg off; the kernel stays within 0.2 deg.

Gazebo, with Claude judging the photos:
- At 10 m (`log/eval_m2/20261130-175102`): basic 8/8, clean 10/10, rotated 10/10,
  row_end 11/11 and row_middle 8/8 passed.
- `two_storey` failed 26/29, this time with no scan turned wrong (corrections -2.4 to
  +0.2 deg). The false eave there had another cause: episode
  `2026-11-30-eave-with-nothing-behind`. With that fixed too, `two_storey` passed twice
  at 10 m, and all six scenarios passed at 18.5 m.

## Lesson

Point-to-plane alignment with a hard gate trusts every point inside it equally. When a
scan has few points that pin its rotation, the wrong points inside the gate decide the
answer, and each change of plane size gives a different one. Weight the points by their
distance from the plane, and check the result against a measure that counts points
lying on planes. A prior does not fix this when the cost ignores the points pushed out of
the gate.

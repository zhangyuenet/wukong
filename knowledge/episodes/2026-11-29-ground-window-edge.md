---
id: 2026-11-29-ground-window-edge
date: 2026-11-29
kind: fix
topic: ground-height
skills: [ground-height-from-histogram]
conditions:
  data: simulation (Gazebo Harmonic, PX4 SITL)
  platform: X500 quadcopter
  sensor: forward-looking depth camera, level, vertical half field of view about 27 deg, 10 m depth range, every 4th pixel
  scene: clean (single-storey detached house), flat ground at the takeoff level
  phase: the look-around and high ring at 6 m, before the descent to the low ring
sources:
  commits: [09ee837]
  runs: [log/eval_m2/20261129-212155/clean]
  cases: [10m-clean-wall-band, 10m-clean-first-scan]
---

# The ground found on walls at a 10 m depth range

## What happened

This was the first Gazebo evaluation with the depth range cut from 18.5 m to 10 m.

In `clean`:
- The ground came out at 1.48 m instead of about 0.
- The low ring was planned from that ground and flown 1.5 m too high.
- No eave was found, so nothing was inspected.

That run's directory was not kept. The same mechanism shows in a later kept run of the
same scene (`20261129-212155`, flown with the fix): replaying its scans with the old rule
gives 1.48 m at scans 22–25.

## Why

The rule then was: the tallest 0.05 m bin of the height histogram within ±1.5 m is the
ground if it holds at least 4 times the mean of the non-empty bins.

At 10 m the camera, level at 6 m, cannot see the ground at all. A level camera sees the
ground only below `R · tan θ`. Here that is 10 × tan 27–29° ≈ 5.1–5.5 m: the vertical half
field of view is 29° by the camera's specification, and the lowest points returned are
at 27°.

The few points below 1.5 m are the lowest parts of walls seen at the bottom of the image:
- the top bin's points are 9–11 m away, at elevation −22° to −27°;
- the count rises with height up to the window's edge, so the top bin (1.45–1.50 m) is
  the tallest;
- only about six bins hold any points, so their mean is small, and the top bin passed:
  73 points against a bar of 67 (92 against 89 in the lost run).

## What changed

Commit 09ee837: a candidate also needs at least 300 points (`min_points`).

The threshold came from replaying 93 Gazebo runs at every moment of the flight:
- every peak taken as the ground had at least 426 points;
- the wrong ones had 140 or fewer.

Gazebo at 10 m, after the change: `basic`, `clean` and `rotated` pass.

## Correction (2026-11-30)

The docstring of `ground_height` (09ee837) gave the cause as "a strip of ground at the
bottom of the first scan, its pose 1.45 m off". The replay does not support this:
- no scan of the kept run sees any ground;
- the points come from three different scans with different poses.

The cause is the window edge described above.

## Evidence

Replay of 3369 moments of 101 saved Gazebo runs (88 at 18.5 m, 13 at 10 m):

| Rule | Wrong by more than 0.4 m |
|---|---|
| spike only (before 09ee837) | 5: 4 window-edge, 1 takeoff altitude error |
| spike + `min_points` 300 (09ee837) | 1: the takeoff altitude error |
| spike + reject the window's first and last bins | 1: the takeoff altitude error |

- No rule lost a true ground peak.
- All 13 runs at 10 m first saw the ground on the low ring, at 4.5 m.

## Lesson

When a histogram peak stands for a physical surface, check that it is a real peak and not
the edge of the window you cut. Do not rely on a test that is only relative to the other
bins: with few points in the window, a relative test passes on almost anything. Before
looking for the surface at all, ask whether the sensor can see it from where it is.

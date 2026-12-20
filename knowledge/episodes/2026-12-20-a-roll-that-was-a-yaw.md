---
id: 2026-12-20-a-roll-that-was-a-yaw
date: 2026-12-20
kind: fix
topic: what-a-view-shows
skills: []
conditions:
  data: simulation (Gazebo Harmonic, PX4 SITL), photos of nine flights placed again offline
  platform: simulated x500, sensor class A+D
  sensor: a gimbal photo camera, 1920x1080, looking nearly straight down
  scene: tree_corner, gutters photographed from 4 to 14 m above the lip
  phase: after a photo, cutting out the part of it that shows the gutter to judge
sources:
  commits: []
  runs: [log/eval_m2/20261220-005547, log/eval_m2/20261220-011336,
         log/eval_m2/20261220-013123]
  cases: []
---

# A roll that was a yaw

## What happened

Photos of a gutter taken from beside it, further along the eave, came back judged to hold
something where the gutter was clean. The photos themselves were good. The part cut out of
them to be judged was not: it lay up to 1.9 m beside the gutter, on the spruce or on the
ground. The same cutting had been right on every photo taken from straight out.

## Why

The gimbal reports its attitude as roll, pitch and yaw. Near straight down, roll and yaw
turn the camera about nearly the same axis: half a degree of sideways tilt reads as about
10 degrees of roll, with a yaw of about as much against it. The mission took the roll and
left the yaw out, since the yaw drifts and the vehicle's heading is known better. Half of
a pair that cancels out is a turn of the picture that never took place.

A turn about the middle of the picture leaves the middle in place. From straight out the
gutter lies there, so nothing showed. From beside, it lies metres aside.

## What changed

`geometry.gimbal_view` no longer keeps the roll as reported. What follows the vehicle's
heading is the picture's right side, so the view is turned until its right side lies
level in that direction, and the tilt alone is kept.

## Evidence

- The white gutter found in the pictures against where the view places it, on the 218
  photos from above of nine flights: at most 0.06 m apart now, up to 1.9 m before.
- The photos of the three flights cut again and judged again: 28 of 29 and 27 of 27
  segments right where it had been 26 of 29 and 25 of 27; the third stayed at 26 of 30,
  for other reasons (a tree's shadow in the channel, and one segment not photographed).
- A unit test: near straight down, a small tilt does not turn the picture.

## Lesson

Near straight down, roll and yaw mean nothing one without the other. Use both or neither,
and fix the picture's turn by something known by itself, here the heading. And an error
that turns a view about its middle does not show while the target is kept in the middle:
check the placing on targets near the edge before using views that put them there.

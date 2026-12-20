---
id: 2026-12-20-predicted-whole-and-showing-a-tree
date: 2026-12-20
kind: fix
topic: what-a-view-shows
skills: []
conditions:
  data: simulation (Gazebo Harmonic, PX4 SITL), and the same scene planned offline
  platform: simulated x500, sensor class A+D
  sensor: depth cameras with 10 m of range; a level photo past a tree, 5 to 10 m from the gutter
  scene: tree_corner, the south gutter beside a spruce and behind a conifer 0.9 m wide
  phase: choosing where to photograph from what the survey saw
sources:
  commits: []
  runs: [log/eval_m2/20261219-232021, log/eval_m2/20261220-101026,
         log/eval_m2/20261220-102811]
  cases: []
---

# Predicted whole, and showing a tree

## What happened

Where no viewpoint above a gutter is free, the drone looks for one from the side and
predicts, from the points the survey saw, how much of the gutter it would show. In three
kinds of case the photo then showed a tree:

- a conifer against the gutter was predicted to hide nothing;
- another stretch was predicted to show 4 points of 7, and showed a short piece on either
  side of the conifer, neither long enough to judge;
- a stretch beside the spruce was predicted to show whole. Half of it did, with two
  branches across the rest, and the model took the branches for debris. Offline, from the
  viewpoint chosen for the same stretch, nothing of it showed.

## Why

1. The last 0.6 m before the gutter was not looked at, so that the gutter's own points
   would not block the view of it. The conifer stood in that stretch.
2. The points that showed were counted, not whether they lay together.
3. Only the survey's scans were asked. They are few, from set places, and miss branches
   that stand apart. The frames taken in flight had seen them, and were used for keeping
   clear of the tree, but not for what it hides.

## What changed

The last 0.3 m is looked at 0.3 m above the line of sight. A side view must show 0.5 m in
one piece, or all of a shorter stretch. What the frames in flight saw of trees counts too,
from 0.5 m out from the eave on.

## Evidence

- All points of the frames in flight would not do: they are not lined up as the scans are,
  and the gutter's own stood in its way. On 602 level photos of earlier flights with
  nothing in front of the gutter, 56 looked blocked. With only those 0.5 m out, 5 did.
- `tree_corner` offline: one side photo fewer. Of the 66 places free to stand, none truly
  shows half a metre of that stretch, and the one chosen before showed none of it.
- The other 14 scenes offline: as many photos as before.

## Lesson

A prediction of what a view shows needs three things: to look all the way to the target,
to ask for a piece large enough to judge and not for a share, and to use everything seen,
not only what was seen on purpose. Test it against the scene's truth, not only against
whether a photo was taken: a photo of a tree counts as a photo.

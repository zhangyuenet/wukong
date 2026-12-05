---
id: 2026-12-02-moved-to-the-edge-of-a-tree
date: 2026-12-02
kind: fix
topic: planning-on-a-changing-map
skills: []
conditions:
  data: simulation (offline raycast runs, Gazebo runs and their decisions replayed)
  platform: X500 quadcopter, PX4 SITL
  sensor: forward-looking depth camera, level, 10 m depth range, every 4th pixel; 2 m
    kept from buildings, 3 m from everything else seen, crowns filled to their outline
  scene: tree_front (a two-storey detached house; a bare deciduous tree 9 m in front of
    the garage, its crown 5.2 m round; a street light 12 m in front)
  phase: survey, choosing ring stations
sources:
  commits: []
  runs: [log/eval_m2/20261202-120732/tree_front, log/eval_m2/20261202-152746]
  cases: []
---

# Moved to the edge of a tree

## What happened

With 3 m kept from trees, every ring station in front of `tree_front`'s house fell in the
tree's no-fly zone or the street light's. The rings went round the sides and back only,
and in Gazebo 10.5 m of the 13 m south gutter was never found. About 3.8 m of the low ring
was free between the two zones, but the stations, 9 m apart, did not fall in it.

## What changed

A ring station in a no-fly zone moves to the nearest free spot within half the spacing,
no further out than its ring and at most 3 m nearer the house, facing the house
(`HouseTask._station_near`).

The first offline run with that rule moved the high ring's south-east corner station to
6.8 m from the bare tree's trunk, on the side of the crown the ring had never seen. The
drone came 1.8 m from twigs there. The nearest free spot is, by construction, at the edge
of a margin, and a margin is kept from what was seen. Past what was seen of a bare crown
may be twigs. So a moved station keeps 1.5 m more from what is not a building; buildings
are seen whole.

Tried and dropped: filling a crown as a circle round its top, out to its farthest branch
seen, so that its unseen side would count. The circle grew suddenly as more was seen,
took in where the drone already was, and every plan from there was refused.

## Evidence

- Unit test: a tree's margin over the next station in front; the station moves along the
  front, 5.5 m or more from the tree. It fails without the move, and without the extra
  1.5 m.
- Offline, the house scenes fly exactly as before, at both depth ranges. Every recorded
  house flight makes the same decisions.
- Offline, `tree_front` now finds the whole south eave and the porch.
- Gazebo at 10 m (`20261202-152746`): `tree_front` measured 7.6 m of the south eave (2.4 m
  before), 22 of 22 right, never within 3 m of a branch. The east part of the south gutter,
  towards the tree, was still missed. `tree_corner` 22 of 27, as before.

## Lesson

Moving a waypoint out of an obstacle's margin puts it exactly on the margin's edge. That is
safe only if the obstacle is known whole. Things seen in part, such as a bare crown from
one side, need a further allowance at a moved point. Spending the allowance only where
points are moved keeps the tighter margin elsewhere, where it is what the planner can
afford.

## Correction (2026-12-03)

The last sentence of the lesson was wrong. A station that was never moved can lie at the
edge of a margin too: the ring puts stations every 9 m whatever stands there. In a Gazebo
flight of `tree_front` (`log/eval_m2/20261202-235457`), high ring station 11 lay 3.3 m
from what had been seen of the bare crown, so it stayed where the ring put it, and
hovered 2.7 m from twigs 2 cm thick. The allowance is for a crown seen in part, and a
bare crown is seen in part all through the survey: now the survey keeps it from a bare
crown everywhere, not only at a moved station. See
[2026-12-03-twigs-by-a-ring-station](2026-12-03-twigs-by-a-ring-station.md).

---
id: 2026-12-06-the-roof-ring-stopped-at-the-back-corner
date: 2026-12-06
kind: fix
topic: planning-on-a-changing-map
skills: []
conditions:
  data: simulation
  platform: X500 quadcopter with PX4's gimbal, a forward and a down-looking depth camera
    (class A+D), PX4 SITL, Gazebo
  sensor: both depth cameras, 10 m depth range; the voxel map from scans and frames in
    flight
  scene: close_neighbours, woods 5 m behind the house's back corner, the east neighbour's
    roof 2 m past the east eave
  phase: surveying from above the roof (the roof ring)
sources:
  commits: []
  runs: [log/eval_m2/20261206-000742/close_neighbours]
  cases: []
---

# The roof ring stopped at the back corner

## What happened

The roof ring went along the west eave and the back, and at the back corner of the east
side went no further: "low ring: station 11; backing out of the margin of what was seen
here". The east gutter was measured over 2.6 m of 14, and neither of its sections had a
viewpoint. Offline, with no pose errors, the same ring had gone round.

## Why

Three things, each enough to stop it (found by making the flight's decisions again from
its record, `sim/decision_replay.py`, and tracing them):

1. At the back corner the drone saw more of the woods' bare twigs, and their margin (4.5
   m while surveying) now reached it. The way out of a margin was back along the trail
   to its first point clear of every margin: 15 m back round the roof, to the west eave.
   A step of under a metre away from the woods was out.
2. From there, or from the corner, the stations ahead stood over the far side of the
   roof, behind the ridge, never seen: the planner takes such cells as tall as the
   tallest house allowed. A roof look is taken short of the unseen part; the drone was
   nearer than that already, so it neither looked nor went on.
3. The unseen part of the house reaches a metre past its outline, here over the gap to
   the neighbour. Three of those cells, their columns never seen above 12 m, stayed 12 m
   tall, and with the house's margin they reached the stations over the east eave.

## What changed

1. Out of a margin the shorter way: back along the trail, or a straight step out
   (`HouseTask._out_of_margin`); both must be seen free and pass the plan check.
2. Already as near and at the height of a roof look, the drone looks from where it is
   (`HouseTask._roof_look`).
3. The unseen part of the house is on the owner's lot (`HouseTask._unknown_cells`): past
   it lies the gap, and what is there counts as it was seen.

Replayed with all three, the decision at the corner went on to the next station above
the east eave.

## Evidence

- `log/eval_m2/20261206-000742/close_neighbours` (kept for replay): roof ring stations 6
  to 10, then the low ring; "upper east gutter (2.6 m at 5.4 m)"; 7 of 9 reported
  sections right, the east gutter not inspected.
- The replay at that decision: the way out of the margin ended at N 19.1 E -5.1 (the
  west eave); after change 1 at N 24.4 E 5.3; the station at N 19.1 E 4.9 blocked by
  "house (not seen yet)" cells at N 17.5 to 17.9, E 5.6 to 6.0, 12.0 m, off the lot.

## Lesson

A survey that goes round a roof meets each problem at a corner: something new comes into
view, and what was planned on the way there no longer holds. Make each way out short and
local, and keep every assumption about unseen space within what is known (the lot), so
that one surprise at a corner does not end the whole ring.

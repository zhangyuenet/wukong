---
id: 2026-12-06-a-building-measured-in-part-is-placed-by-itself
date: 2026-12-06
kind: fix
topic: scan-alignment
skills: []
conditions:
  data: simulation, a Gazebo flight replayed offline
  platform: class A+D (forward and down-looking depth cameras), PX4 SITL, Gazebo
  sensor: the depth scans; a site prior placed by them
  scene: close_neighbours_prior, neighbours 3 m from the house's long sides
  phase: planning the photos of the gutters from above
sources:
  commits: []
  runs: [log/eval_m2/20261206-205309/close_neighbours_prior]
  cases: []
---

# A building measured in part is placed by itself

## What happened

In Gazebo, close_neighbours_prior photographed 8 of its 12 sections: the house's east
gutter had "no safe viewpoint that can see it" for 4 of its 5. In two earlier flights
with the same prior it had all 12.

## Why

The whole prior was placed within 1.04 m: in Gazebo the heights fit worse (0.73 m apart
on average), and the error it claims grows with that, to hold. The east neighbour's
cells the drone had measured as the prior gives them were left to the measured zones
(135 of the 150 along the gap), but the rest of the neighbour, its far side, kept its
margin grown by the whole prior's 1.04 m: 3.04 m, from 2.4 m across the gap and up to
its roof's height, which covered every viewpoint over the gap.

## What changed

Each building of the prior other than the house is placed by itself as well, near where
the whole prior lies, by its own cells only (`prior.place_each`), and kept where that
narrows the error: the drone measured its near side, and a building is rigid. The east
neighbour came out within 0.75 m, and the same decision, replayed, planned all 12
sections.

## Evidence

- The decision replayed: "8 gutter segment(s) to photograph, 4 skipped" in flight, "12
  gutter segment(s) to photograph" with each building placed; "site prior buildings
  placed each by itself: -1.25 m north, +1.50 m east within 0.75 m".

## Lesson

An error that holds for a whole map is the largest any part of it can have. Where a
part has been measured, place that part by itself.

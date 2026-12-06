---
id: 2026-12-06-a-station-moved-over-the-roof-faced-nothing
date: 2026-12-06
kind: fix
topic: what-a-view-shows
skills: []
conditions:
  data: simulation, offline (sim/mission_check.py), a recorded flight replayed
  platform: class A+D (forward and down-looking depth cameras), ray-cast depth, no pose
    error
  sensor: the survey's depth scans, forward and down
  scene: close_neighbours with a site prior, exact or with errors (close_neighbours_prior)
  phase: surveying, the roof ring after the high ring
sources:
  commits: []
  runs: []
  cases: []
---

# A station moved over the roof faced nothing

## What happened

With a site prior, close_neighbours lost 5 m of its west gutter, its middle (2.7 to
7.6 m from the front end): not measured as one eave, not photographed. 11 of 12
sections, where without a prior all 12 are. The same with an exact prior and with
close_neighbours_prior's errors.

## Why

The roof ring goes above the roof's edge only where no high ring station faced it: a
stretch of edge within 4.5 m (`roof_cover`) of the point a high ring station faced counts
as surveyed from there. High ring station 2 was planned on the west side, facing the
west eave's middle. There is no room for it there between the close neighbours, and
`_station_near` moved it along the ring and inwards, to (21.9, -4.3) at 11.5 m: over the
roof's back west corner. It still counted as facing the eave's middle, 7 m away along
the eave, which its scan along the roof hardly showed, and the roof ring left that
stretch out. Without a prior the station had been skipped (no way there), so the roof
ring covered the stretch; the prior's zones, with margins of their own, moved the
station's spot to where a way existed.

## What changed

A high ring station counts as having faced the edge only if it stood at least half the
high ring's offset (5 m) out from the house's outline (`HouseTask._roof_stations`).
close_neighbours_prior and close_neighbours with an exact prior then measure the west
eave whole and photograph 12 of 12; without a prior nothing changes.

## Evidence

- close_neighbours_prior recorded offline: high ring station 2 flown to
  (21.9, -4.3, 10.0); the roof ring's stations from 132 deg round, the first at
  (19.3, -4.3); none on the west edge south of it. Eaves: upper west gutter 5.8 m and
  2.2 m.
- With the fix: close_neighbours_prior 12 photos planned, all from above, 336 m flown;
  close_neighbours with an exact prior 12 of 12, 338 m; without a prior 12 of 12, 307 m,
  as before.

## Lesson

Count a view for what it can show from where it was taken, not for what it was planned
to face. A viewpoint moved to make room is a different view.

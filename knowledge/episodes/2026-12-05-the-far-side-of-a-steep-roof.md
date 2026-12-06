---
id: 2026-12-05-the-far-side-of-a-steep-roof
date: 2026-12-05
kind: fix
topic: planning-on-a-changing-map
skills: []
conditions:
  data: simulation, offline (sim/mission_check.py, depth ray cast from the scene)
  platform: X500 quadcopter with a forward and a down-looking depth camera (class A+D)
  sensor: both depth cameras, 10 m depth range; scans at stations, frames in flight for the
    voxel map
  scene: close_neighbours, a gable roof at 40 deg, ridge 9 m up, neighbours 3 m off both
    long sides
  phase: surveying from above the roof (the roof ring)
sources:
  commits: []
  runs: []
  cases: []
---

# The far side of a steep roof

## What happened

The roof ring went along the west eave and the back, then stopped at the back corner of
the east side. Its stations above the east eave stood "within house (not seen yet) with
its margin", and the ring ended: "roof ring done after 8 stations". The east gutter was
measured over 2.4 m of its 14 m, and no photo of it was planned.

## Why

The building's cells not seen yet are a no-fly zone as tall as the tallest house the map
allows (12 m), capped only where a scan's ray crossed the cell. From above the west
eave, 2.5 m over the ridge, a line of sight over the ridge descends at about 29 deg, and
the east face falls away at 40 deg: it stays below every line of sight, so no scan saw
it, and no scan's ray crossed the space above it. The frames the forward camera took on
the way along the back did cross that space, level with the drone, and the voxel map held
it free; but only scans capped the unseen cells.

## What changed

An unseen cell of the building is capped also where the voxel map has its column seen
free, unbroken, from as high as anything may stand (or up to 2 m above) down
(`HouseTask._unknown_cells`, `VoxelMap.open_down_from`). The run must start above the
tallest house allowed and be unbroken: rays through a window, crossing a room under a
roof not seen, start lower and do not count. With it the roof ring went on down the east
side, and both long gutters were measured over 13.6 m.

## Evidence

- `python3 sim/mission_check.py close_neighbours` before the change: "roof ring done after
  8 stations", upper east gutter 2.4 m long; after it (with the roof stations moved
  towards the ridge, 2026-12-05-a-neighbours-roof-taken-for-a-bare-crown): 11 roof ring
  stations, upper east and west gutters 13.6 m each, 12 of 12 sections photographed from
  above.

## Lesson

Use all the evidence of free space for what the planner assumes about unseen space, not
only the kind first written for it. Frames taken on the way see what the stations
cannot, behind a ridge or past a corner; leaving them out made a roof the drone had
flown along look as tall as the tallest house allowed.

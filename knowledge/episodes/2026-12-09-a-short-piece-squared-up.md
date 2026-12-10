---
id: 2026-12-09-a-short-piece-squared-up
date: 2026-12-09
kind: fix
topic: eave-measurement
skills: []
conditions:
  data: simulation, Gazebo (driveway, the survey's data replayed to its end) and offline
    (sim/mission_check.py) on the public scenes and the owner's private scene
  platform: ideal vehicle, sensor class A+D
  sensor: forward and down-looking depth cameras, 10 m range, no noise; a ray without
    a return counts as free for 10 m (in Gazebo, nothing within the clip range)
  scene: driveway (two_storey's house; the main block's east eave, 10.4 m long and 5.6 m
    up, over a garage roof 2.6 to 4.4 m up)
  phase: the survey's end, measuring the eaves
sources:
  commits: []
  runs: [log/eval_m2/20261209-150158/driveway, log/eval_m2/20261209-122845/driveway,
    log/eval_m2/20261209-153449/driveway, log/eval_m2/20261209-183909]
  cases: []
---

# A short piece squared up

## What happened

In one Gazebo driveway run (`log/eval_m2/20261209-150158`) the main block's east eave
came out as two pieces: 3.7 m square to the house, and 2.9 m at its north end turned
18 deg, its south end 0.8 m inside the first piece's line. They were not joined. Its
gutter was photographed whole all the same, from the two pieces' viewpoints.

## Why

Replayed to the end of the survey, before the pieces were extended and joined, the
north piece was 0.8 m long and ran 18 deg off the house. Its direction rested on a few
edge cells. The roof beside it had been seen through scans whose headings differed by
about 5 deg, and where the roof by the eave is not seen, the cells step inwards along
it. Extended along that direction to 2.9 m, its south end stood 0.8 m inside the line
of the other piece, too far for the two to be one eave.

The same run's data after landing, the photo flight's rays added, gave a 4.4 m piece
15 deg off: the garage's roof seen under the overhang made a staircase of edge cells,
and the eave came out three times, an eave inside the eave. The first Gazebo run of
the day (`log/eval_m2/20261209-122845`), its data after landing, gave two pieces, the
longer 6 deg off.

Every eave of the house is square to the others. A short piece is not evidence
against that; its direction is the least measured thing about it.

## What changed

- `heightmap._square_up`, before the pieces are merged, extended and joined: the
  house's square comes from its eaves at least 5 m long, if they are square to each
  other within a few degrees (their directions averaged with their lengths as weights,
  modulo 90 deg). A piece shorter than 5 m within 25 deg of that square is turned to it about
  its middle, its length and height kept. A piece further off, or a house whose long
  eaves are not square, is left as it was.

## Evidence

- Replayed to the end of the survey, the Gazebo run gives one east eave, 10.4 m at
  90.5 deg, its line 2.0 to 2.1 m east (the model's about 2.1). Its data after landing,
  and the first run's, also give one, 10.4 m, square within 0.5 deg. The second run of
  the edge ring (`log/eval_m2/20261209-153449`), whose east eave was whole, is
  unchanged at the end of its survey.
- Unit test: a 0.8 m piece 18 deg off is turned square about its middle, keeping its
  length and its way; one 30 deg off and the long eaves are kept; a house turned 30 deg
  squares to itself; with no long eave, or long eaves not square to each other, nothing
  changes.
- Offline, the 15 public scenes and the owner's: 15 fly exactly as before. tree_corner's
  east eave, two pieces on main (2.3 m, and 2.8 m 11 deg off; neither scored as the
  eave, 4.8 m of its gutter not photographed), is one, 10.5 m, and photographed whole.
  The scene still fails on its west gutter by the tree, as before.
- Gazebo (`log/eval_m2/20261209-183909`): driveway passes, 26 of 26 right, the east
  eave one, 10.4 m. tree_corner's east eave is one, 10.4 m, photographed whole (two of
  its six runs since 12-06 left 5.7 and 7.2 m of that gutter unphotographed); it fails,
  23 of 25, on the west gutter by the tree and the south gutter's west end behind it, as
  in every run since 12-06.

## Lesson

A line fitted to a few cells has a position worth keeping and a direction that is
not. Where the building gives its directions, from the long edges measured well, a
short piece takes its direction from them and keeps only where it lies.

This rests on houses being square. A bay window or a corner cut at 45 deg is further
off than 25 deg and keeps its own direction; a part turned 10 to 20 deg from the rest
would be squared wrongly, and none of the scenes has one.

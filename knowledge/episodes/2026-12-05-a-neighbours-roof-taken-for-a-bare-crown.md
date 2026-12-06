---
id: 2026-12-05-a-neighbours-roof-taken-for-a-bare-crown
date: 2026-12-05
kind: fix
topic: telling-things-apart
skills: []
conditions:
  data: simulation, offline (sim/mission_check.py, depth ray cast from the scene)
  platform: X500 quadcopter with a forward and a down-looking depth camera (class A+D)
  sensor: the forward depth camera, level, 10 m depth range, looking along the roof from a
    back corner 2.5 m above the ridge
  scene: close_neighbours, the east neighbour's roof 2 m past the house's east eave
  phase: surveying from above the roof (the roof ring)
sources:
  commits: []
  runs: []
  cases: []
---

# A neighbour's roof taken for a bare crown

## What happened

From the back corner of the roof, looking along the east side, the next roof ring
station above the east eave was refused: "bare crowns (seen) with its margin, at N 19.2
E 4.5 alt 11.5". Nothing in the scene was a bare tree there; the nearest trees stood
8 m further back.

## Why

The forward camera saw the east neighbour's roof from the corner at a grazing angle and
at the edge of its range: a few scattered pieces. They were too small to be a building
(heightmap.buildings), so they went with what is not, and their outline held points in
under 40% of its cells, which is how a bare crown is told (heightmap.bare_crowns,
written for tree_front's deciduous tree). A bare crown keeps the tree margin and 1.5 m
more while surveying, 4.5 m, and that reached over the house's own east eave. The rule
is frozen since 2026-12-04 (docs/OBSTACLE_AVOIDANCE.md, decision 18): no rule is
changed or added to tell such pieces from a tree.

## What changed

A roof ring station that is not free moves up to 3 m towards the ridge, still facing out
(`SurveyConfig.roof_inward`, `HouseTask._roof_spot`). The down camera's wider side, 73
deg, then lies across the eave: from 6 m above it, it covers some 4.6 m either way, so
the eave is still in view. Moved 0.5 m, the station stood clear, and the ring went on
down the east side. The margin itself was left as it is: wrongly kept, it costs a view,
not safety.

## Evidence

- `python3 sim/mission_check.py close_neighbours`, traced: at the decision after the
  roof look from N 23.2 E 3.4, the station at N 19.2 E 4.5 was blocked by the bare crown,
  the one moved to E 4.0 was free; with the stations allowed to move, the east side was
  surveyed and photographed (12 of 12 sections).

## Lesson

A rule that tells things apart from how much of them was seen depends on where they were
seen from: the same roof is solid from above and sparse from a far corner. When such a
rule may not change, change the viewpoint so that what matters stays in view, and let the
cautious reading stand.

---
id: 2026-12-15-a-neighbour-taken-for-a-crown-with-no-prior-shown-to-a-model
date: 2026-12-15
kind: fix
topic: telling-things-apart
skills: []
conditions:
  data: simulation (Gazebo flights' recorded decisions, replayed; then flown), and offline
    (sim/mission_check.py) on the public scenes and the owner's scene
  platform: X500 quadcopter, a forward and a down-looking depth camera and a gimbal camera
    (class A+D), PX4 SITL, Gazebo; the model claude-opus-5-5
  sensor: depth scans and frames in flight, 10 m range, no noise, 0.2 m height-map
    cells; no site prior; the gimbal camera's photo
  scene: tree_corner (a neighbour 3.5 m west of the house, a 16 m spruce in front of the
    gap, no site prior); close_neighbours; the owner's house (private)
  phase: surveying (the rings, the ways between them, the way home)
sources:
  commits: []
  runs: [log/eval_m2/20261214-201128/tree_corner, log/eval_m2/20261214-203051/tree_corner,
    log/eval_m2/20261215-000249/tree_corner, log/eval_m2/20261215-001743/tree_corner,
    log/eval_m2/20261215-121449/tree_corner, log/eval_m2/20261215-152155/tree_corner,
    log/eval_m2/20261215-154031/tree_corner, log/eval_m2/20261215-160012/close_neighbours,
    log/eval_m2/20261215-160934/owner_home, log/eval_m2/20261215-162349/owner_home,
    log/eval_m2/20261215-162755/owner_home, log/eval_m2/20261215-164005/owner_home]
  cases: []
---

# A neighbour taken for a crown, with no site prior, shown to a model

## What happened

tree_corner has no site prior. Its house faces a neighbour across a 3.5 m gap, a 16 m
spruce in front of the gap. Two things went wrong there, both from what the frozen rules
took for a crown on the neighbour's house.

- **A survey ended with no photo** (`20261214-201128`). Two rows of cells along the
  neighbour's north eave, 2 m long, seen past the edge of what the scans had measured of
  its roof, were taken for a crown: 3 m of margin instead of a building's 2 m. At
  decision 9 the drone backed out of that margin. At decision 21 the way home along the
  trail went through it, the step was rejected, and the drone flew home with no gutter
  photographed: 19 problems.
- **0.9 m of the west gutter was left** offline (and in one of two flights). The
  previous episode put this on the neighbour's eave beside the spruce. It is not: it is
  a piece of the neighbour's east wall, under its roof, 6 cells (0.24 m²) 0.85 m to
  1.6 m up, joined into the spruce's crown (`heightmap.crowns` joins pieces up to 2 m
  apart). The crown's convex outline, filled to its top, took in the gap, and its margin
  reached 1.6 m further along the gutter. In Gazebo the same piece measured 6 cells
  once and 1.6 m² once.

## Why

The drone already asks the model about such pieces (2026-12-13), but only where the site
prior has a building: the model's word is the positive support the prior needs
(`prior.agreed_pieces`). With no prior there was nothing to agree with, and no look.

And the look wanted half a square metre of a piece in the picture, wherever the drone
was. The eave strip measured 0.36 m² when the drone was 1.6 m from it; it measured
0.76 m² only from 20 m, too far to look and, by then, in the way home.

## What changed

- **With no prior, the neighbours the scans measured stand in for its buildings**
  (`house_task.measured_pieces`). A neighbour is a building `heightmap.buildings` tells
  by its roof, every cell of it more than 1 m outside the house's outline as measured so
  far (`HouseTask._neighbours`): the house's own crowns, by which its photos are flown,
  are told by the frozen rules alone. A piece is a neighbour's when the model has called
  most of its cells a building and 90% of it lies within 0.5 m of that neighbour's convex
  outline, no higher than 0.5 m over the highest point measured of it. That is how
  `sim/evaluate.py` scores a look against a footprint. A piece holding roof would have
  been told a building by its roof already, so the model's word is the only support it
  can have; the word still narrows nothing by itself.
- **Nearer, smaller** (`HouseTask._look_need`): a look needs as much of the piece in the
  picture as half a square metre is at 10 m, scaled by the square of the distance, and
  no less than 0.2 m² (5 cells).
- **No bridge from a crown's top** (`heightmap.buildings`). Offline, the looks made the
  neighbour's wall pieces buildings with 2 m of margin, so an edge ring station near the
  spruce, skipped before, was flown. Its scans saw a whorl of the
  spruce at the house's corner as a flat roof, inside the crown. Pieces with only unseen
  cells between them join (`unseen_gap`, for a deep roof whose ridge is never in range),
  a roof growing only up its slope, and any way from a flat one: this flat whorl grew
  across the gap, which was never seen, to the neighbour's eave. The house to inspect
  became both houses: four of the neighbour's gutters photographed (`INTRUDED`) and
  three of its eaves reported. Now a roof cell inside a crown does not grow across unseen
  cells. The rules that tell what a thing is are frozen (decision 18); this one adds no
  new test, it keeps an old one ("from roofs only: the twigs of a bare tree are no
  bridge") from being met by a tree.

## Evidence

- Unit tests: with no prior, a neighbour's wall piece is a look and, called a building,
  keeps 2 m (`test_prior.py`); a nearer piece may be smaller, down to 0.2 m²; a flat
  whorl inside a crown does not join two houses across a gap never seen
  (`test_heightmap.py`, failing without the change).
- Replays of the four tree_corner flights of 2026-12-14 and -15, each look answered at
  once from the scene's truth: in `20261214-201128` the drone no longer backs out at
  decision 9, and the step home at decision 21 is no longer rejected; in
  `20261214-203051` the photo plan goes from 23 segments and 3 skipped to 25 and 1. Every
  look in them lay on a building.
- Offline, 17 scenes: tree_corner goes from NOT OK (0.90 m of the west gutter missed) to
  OK, with three looks, all at the neighbour, each answered building. The other 16 plan
  line for line as before.
- In Gazebo, three tree_corner flights (`20261215-121449`, `-152155`, `-154031`): eight
  looks, at the neighbour's roof, eaves and walls (its east wall, facing the house, three
  times, once the piece beside the spruce) and once at the house's own north wall, every
  answer right. Nothing of the west
  gutter was missed in the last two; no station, hold or segment was lost to a
  neighbour taken for a crown, each checked by replay; no margin was broken, and each
  flight ended at the takeoff point. What was lost had other causes:
  - `121449`: 1.62 m of the west gutter. One cell of the gap, never seen, lay within a
    metre of the house's outline as measured, and was taken as tall as the house may be
    (`HouseTask._unknown_cells`). Replayed without the tall unseen cells west of the
    eave, the segment is photographed.
  - `152155`: four high ring stations, all inside a building's margin: the ring was laid
    out by the house as first seen, a strip 4 m deep, and put two stations over the
    neighbour's roof and two too near the house's own north eave. A flight of the code
    before this change, `20261215-000249`, skipped three the same way.
  - `154031`: a south gutter segment whose viewpoint lay in a pocket at the spruce's own
    margin, which no path reached, and the porch's debris, the porch eave carried on
    under the columnar crown past its gutter.
- close_neighbours (`20261215-160012`), no prior: 12 of 12 right, no look taken.
- The owner's house, which has a prior, four flights:
  - `20261215-160934`: one look answered tree, with low confidence, at a wall. A tree
    keeps the crown's margin, so the wrong answer narrowed nothing. Replayed with the
    code before this change, all 25 decisions are the same.
  - `20261215-162349`: from the overview photos the model took the house for a
    townhouse's end unit, and nothing was surveyed.
  - `20261215-162755` and `-164005`: 3 and 5 looks, every answer right, one of them at
    a piece of 0.4 m², shown only because it was near. 3 and 4 problems, as in the best
    flights before.
  - None of the four broke a margin, and each ended at the takeoff point.

## Lesson

A rule that needs something to agree with fails quietly where there is nothing: with no
prior, the looks never ran, and the neighbour's wall stayed a tree. What the drone
measured of the neighbour is enough to agree with. And a fix that lets the drone go
somewhere new shows it things no flight had shown it before: the first station flown
near the spruce saw a whorl's flat top, and an old rule, meant for roofs, joined two
houses across it. Run the whole check again after a fix that opens new ground, not only
the scene it was for.

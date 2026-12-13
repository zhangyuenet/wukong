---
id: 2026-12-11-pieces-of-eave-left-out
date: 2026-12-11
kind: fix
topic: eave-measurement
skills: []
conditions:
  data: simulation (Gazebo flights' recorded decisions, replayed; the scene's truth
    regenerated)
  platform: X500 quadcopter, a forward and a down-looking depth camera and a gimbal camera
    (class A+D), PX4 SITL, Gazebo
  sensor: forward and down-looking depth cameras, 10 m range, no noise; a 0.2 m height
    map and a 0.25 m voxel map of the survey's scans
  scene: the owner's house (private), two wings joined by a taller cross block, a corner
    1.8 m wide between the wings at each end of it, a canopy over a door at a gable end,
    and a pavilion with a gentle roof in the back yard
  phase: the survey's end, measuring the eaves and planning the photos
sources:
  commits: []
  runs: [log/eval_m2/20261211-104054/owner_home, log/eval_m2/20261211-151521/owner_home,
    log/eval_m2/20261211-151007/owner_home, log/eval_m2/20261211-154116/owner_home]
  cases: []
---

# Pieces of eave left out of the report

## What happened

In the owner's scene in Gazebo (`log/eval_m2/20261211-104054`) the drone measured three
eaves, photographed them, and was scored 10 of 12 reported segments right with 13
problems. All 13 were stretches of gutter the report did not mention: in the corners
between the wings, on the pavilion, over the canopy, and the north-west gutter's far
end. The scene's truth said no viewpoint could photograph any of them, and the plan
recorded that as the next item: say in the report that they could not be inspected.

## Why

Three things, two of them in the simulation.

- The truth was wrong. One block of the private scene was drawn 0 m wide, and its
  walls gave the mesh 8 triangles with no area. `sim/raycast.mesh_distance` normalised
  each triangle's normal by its area; with no area every point fell "inside" such a
  triangle at 0 m. So every viewpoint was 0 m from the buildings, the truth marked
  every gutter of the house as one no viewpoint can photograph (since 2026-12-10), and
  `sim/mission_check.py` said every leg passed 0.0 m from the house. Measured by the
  edges of such a triangle instead, most of those gutters can be photographed from
  above or from the side; a few ends cannot.
- The scene left gutters out. Where a taller block crosses an eave, the eave shows on
  both sides of it, but the generator gave a gutter only to the longer stretch. The
  corners between the wings had a gutter on one side only.
- The drone did not see them as eaves. `heightmap.eave_lines` keeps a straight line of
  edge cells 2 m long or more, and under 3 m only where the roof is seen to rise behind
  it by 0.08 m. Replayed, 11 lines were found and 8 dropped. A corner 1.8 m wide turns
  its cells three ways, none of them 2 m long. The pavilion's roof rises 0.04 m in the
  distance tested (an 8 deg pitch): its two real eaves, 2.9 m, were dropped, while its
  gable end, 4.4 m and so not tested, was kept as a false "lower southwest gutter"
  (telling a gable end from an eave is under the frozen rules, decision 18). What was
  left of the roof's lower edge did not go anywhere: not into a photo, not into the
  report.

## What changed

- `raycast.mesh_distance` measures a triangle with no area by its edges. Only the
  owner's scene had any; every other scene's truth is the same.
- `sim/buildings.py` gives a gutter to every stretch of an eave on the outside of a
  taller block, at least 0.5 m long (`_outside_stretches`); the longest keeps the old
  name, the others are numbered. The 15 public scenes generate byte for byte as before.
- `heightmap.eave_pieces`: the eave cells more than 0.6 m from every eave planned,
  grouped by touching (within 0.5 m) and height (within 0.35 m), not by the way they
  face, at least 0.5 m long. A piece is dropped where at least half its cells have the
  roof falling away behind them, 0.25 to 1 m lower within 1 m (a gable's apex, a
  ridge's end: water does not run there), or where fewer than half of them have the
  air over them seen free from 2 m above down to within 0.6 m (`clear_below`, the
  voxel map; see the evidence).
- `heightmap.short_eaves`: `eave_lines` on the pieces' own cells, from 0.5 m and
  without the rise test, turned square to the house (`_square_up`) and named
  "short ...". The house task photographs them as the other eaves, or sets them aside
  with a reason. What is left of the pieces goes into the report as not inspected, by
  side and height ("1.0 m of the roof's lower edge, 2.7 m up, on the northeast side of
  the house: ... a gutter may hang there"), with its cells, so the evaluator can tell
  what it lies along (`evaluate.along_edge`). Not for a unit of a row, nor when only
  some sides were asked for.

## Evidence

- Replayed, `-104054`'s photo decision is "16 gutter segment(s) to photograph, 4
  skipped; 2 piece(s) of eave not measured, not inspected" (10 and 2 recorded). Six
  short eaves, all along gutters: the two sides of each corner between the wings,
  1.1 to 1.4 m, and the pavilion's two eaves. The two pieces left lie on the cross
  block's south-west gutter, which no viewpoint can photograph, and over the canopy.
- Gazebo, flown three times with the change, by mistake without the scene's site prior
  (docs/PLAN_LOG.md, "Still before landing"). `log/eval_m2/20261211-151007` and
  `-154116` ended their surveys at high ring station 1 with no photo; main's code
  replays both flights' decisions the same (the back yard's bare trees, seen whole
  only from high ring station 0, put it within their margin, and a piece of the
  neighbour's roof taken for a bare crown closed the way back out). `-151521` went
  through: 17 of 28 reported segments right, 22 problems. In the corners between the
  wings three short eaves were measured and three gutters there scored right (a
  fourth, 2.5 m, was not photographed); the pavilion's two eaves were measured as
  short eaves, its south-east gutter photographed and right, its north-west gutter set
  aside with no safe viewpoint and said so. Its report also had a piece 1.3 m long,
  4.3 m up, where no gutter hangs: the down camera at roof ring station 10 had seen
  under the eave between the wings to the wall below, 1.6 to 4.3 m up, and the roof over
  it, 6.3 m up, was never in the survey's scans. Those cells' top was the wall's.
  Every piece of both flights was tested against the voxel map: over the cells of
  every piece along a gutter the air was seen free from 2 m above (from 3 m, too; the
  canopy's from 4 m in 7 of 10), and over that piece's cells in none of 11; of all 202
  eave cells of that flight, the 11 failing were that piece's. With the test the
  piece is gone and nothing else changes (17 of 27 right); `-104054` replays exactly
  as without it.
- Unit tests: a corner 1.8 m wide is one piece and three short eaves, and nothing is
  left with them; a cross gable's apex over a lower roof is no piece; an edge with no
  open air seen over it is no piece; a piece is reported by side and height with its
  cells; the evaluator places a piece given cell by cell along the gutters it lies on.

## Lesson

A scorer that says nothing can be done is worth checking before the drone is taught
to say so too: here the truth was a 0-wide box's artefact, and most of what looked
impossible was only not measured.

What the measuring leaves out is still information. A line kept only from 2 m keeps
the eaves well, and what it drops is not noise: it is where a gutter may hang that
nobody photographed. Pieces of it can be measured as short eaves, and what cannot
still belongs in the report, where it is.

A cell's top is the highest point seen in it, which is the top only where the air
over it was seen. A camera at the roof's height looking under an eave sees the wall
below and not the roof above, and the wall's top then looks like a roof's edge. The
voxel map knows the difference: the air over a roof's edge is seen free, the space
over the wall's top is the roof, never seen.

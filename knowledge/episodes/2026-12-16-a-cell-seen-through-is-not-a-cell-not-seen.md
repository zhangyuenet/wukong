---
id: 2026-12-16-a-cell-seen-through-is-not-a-cell-not-seen
date: 2026-12-16
kind: fix
topic: eave-measurement
skills: []
conditions:
  data: simulation (Gazebo Harmonic); four kept flights replayed offline, decision by
    decision; the 15 public scenes offline
  platform: X500 quadcopter of class A+D (forward and down-looking depth cameras, gimbal
    camera), PX4 SITL
  sensor: stereo depth without noise, 10 m range; PX4's position from simulation
  scene: tree_corner, a two-storey house with a porch, a spruce at its front corner and a
    neighbour 3.5 m off its west side
  phase: after the survey, carrying each eave on past its measured ends before the photos
    are planned
sources:
  commits: []
  runs: [log/eval_m2/20261216-201359/tree_corner, log/eval_m2/20261216-203147/tree_corner,
    log/eval_m2/20261216-204747/tree_corner, log/eval_m2/20261216-210249/tree_corner,
    log/eval_m2/20261216-222558/tree_corner, log/eval_m2/20261216-224221/tree_corner,
    log/eval_m2/20261216-230137/tree_corner]
  cases: []
---

# A cell seen through is not a cell not seen

## What happened

In four Gazebo flights of tree_corner out of four, the report held two segments of a
gutter that is not there. The porch's south eave, 4 m long and measured as 3.6 to 4.0 m,
was carried on 4.6 to 5.2 m west along the front of the house, "hidden under what stands
over it". The photos of the two added segments showed the wall and the spruce; the model
answered "unclear", and the score counted both wrong.

## Why

An eave is carried on past a measured end where a crown stands over its line: under a
crown a gutter cannot be seen, so it may be there (`heightmap.runs_on`, from the owner's
scene, where a spruce hides a wing's corner). A crown is filled out to its convex outline,
and the spruce's outline, 3.5 m round a trunk 5.75 m from the porch, reached to 0.7 m from
the porch's end.

On the porch's line under that outline the height map held nothing for 2 m: no point in
those cells. The height map keeps the highest point of each cell. A cell with none was
either never seen, or seen through, and the map cannot tell which. Here it was seen
through: the camera had looked under the crown's edge to the wall behind, and the voxel
map, which keeps what every ray passed through, had the air at the eave's height free on
the line and just inside it, row after row.

Two guesses made before looking at the cells were both wrong, and both changes did
nothing: that the ground was seen before the crown began, and that the cells under the
outline held points lower than the eave. Printing the height map and the voxel map along
the line showed the answer at once.

## What changed

- `runs_on` takes `free`: whether the air at given points was seen free. Where no roof is
  seen at the eave's height, and the air on the line and just inside it is seen free at
  that height and 0.2 m above and below, no roof is there, and the walk stops: under a
  crown's outline, in a gap not seen in the height map, or where a site prior has the
  house. `HouseTask` gives it the voxel map.
- Where the height map sees the roof at the eave's height, the test is not asked: a thin
  edge seen from many sides has more rays past it than on it, and its voxels read free
  (the main roof's south-west corner did, in one of the flights).
- The plan of the photos may now put two ways of dividing an eave together
  (`inspection._together`). Offline, the west eave, now 0.6 m shorter, had no viewpoint
  from above over its first 6.7 m. Divided in equal parts it had the second part from the
  side and the last two from above; divided around what is closed, the last three from
  above and none from the side. The plan took one or the other, by the length
  photographed, and left 2.1 m of the gutter out that the other way photographed.

## Evidence

- The four flights replayed with the change: the porch's eave is carried on in none; the
  main roof's south and west eaves, hidden by the spruce at their corner, still are.
- The 15 public scenes offline: 15 of 15 OK.
- Three Gazebo flights of tree_corner in a row, none with a segment of a gutter that is
  not there:
  - 20261216-222558: 27 of 27 reported segments right, PASS, the scene's first.
  - 20261216-224221: 26 of 27, FAIL. A clean segment of the south gutter judged to hold
    something ("a small dark lump on the gutter's outer lip"), beside the columnar
    conifer.
  - 20261216-230137: 26 of 27, FAIL. The third segment of the west gutter not inspected:
    no viewpoint from above over its first 8.1 m, closed by the margins of what was seen
    beside it, and none from the side.

## Lesson

- A map of highest points cannot say "nothing is here". Before reading an empty cell as
  hidden, ask a map that keeps the rays.
- A rule that fills in what cannot be seen ("the gutter may run on under a crown") needs
  the other half: where it can be seen that nothing is there, it must not fill in.
- After two guesses that change nothing, stop guessing and print the data along the line
  in question.

---
id: 2026-12-03-past-the-neighbour
date: 2026-12-03
kind: fix
topic: what-a-view-shows
skills: []
conditions:
  data: simulation (Gazebo runs and their decisions replayed, offline raycast runs, the
    eaves of 175 kept Gazebo runs measured again from their scans)
  platform: X500 quadcopter, PX4 SITL
  sensor: forward-looking depth camera, level, 73 deg wide, 10 m depth range; scans at
    stations every 4th pixel, frames in flight every 8th pixel into a voxel map of
    0.25 m; 2 m kept from buildings, 3 m from everything else seen; a move flown only
    where its 1.5 m swept cylinder was seen free; photo camera level, 69 deg wide
  scene: tree_corner (a two-storey detached house; a neighbour as tall, its walls 3.5 m
    from the house's west wall; a spruce twice the ridge's height in front of the gap,
    trimmed to both houses; a narrow conifer against the front wall)
  phase: survey (the high ring past the neighbour), backing out of a margin, side views
    of the gutter facing the neighbour, measuring the eaves
sources:
  commits: []
  runs: [log/eval_m2/20261203-030739/tree_corner, log/eval_m2/20261203-110350/tree_corner,
    log/eval_m2/20261203-213647/tree_corner, log/eval_m2/20261203-230117,
    log/eval_m2/20261203-235016/tree_corner, log/eval_m2/20261204-000232/tree_corner]
  cases: []
---

# Past the neighbour

## What happened

In two Gazebo flights of `tree_corner` with main's code (`20261203-030739`,
`20261203-110350`) the way to a high ring station went over the neighbour's front roof
and stopped there for a look, 1.6 and 1.7 m from the roof by the true poses, inside the
2 m kept from buildings. And the west gutter, facing the neighbour across the 3.5 m gap,
was never photographed at either end: every viewpoint for it was given up.

## Why

The neighbour's front roof was seen only by the depth frames taken in flight. The no-fly
zones are made of the scans (the frames in flight only tell what is empty), and the
scans there faced the house. The day before, taking in what the frames in flight saw
had been tried and dropped for this neighbour: the ring went round the neighbour's far
side, more of it seen there put the drone within 2 m of it, the way back along its trail
passed nearer the neighbour's corner, seen since, the plan check refused every plan, and
the drone landed.

The gutter: in front of it is the neighbour; further along, a side view was taken only
if every line of sight kept 2 m from every other building. That rule stood for another:
the part of the photo that is judged must not hold the neighbour's gutter, which a view
along the gap had put there, nearer the camera than ours, and it was judged as ours.
Lines of sight along a 3.5 m gap always pass within 2 m of the neighbour.

## What changed

- What the frames in flight saw of a building more than 1 m outside the house's outline
  keeps 2 m, as a bare crown's keeps its margin (`HouseTask._seen_in_flight`).
- From within a margin, when the way back along the trail fails the plan check, the
  drone moves straight out: the shortest level move that leaves every margin, comes
  nowhere nearer and sweeps only space seen free (`HouseTask._step_out`).
- A side view is given up when the crop the judge gets would hold a point of another
  building's roof edge, each taken 0.45 m higher and lower too, the altitude error seen
  in Gazebo (`pathplan.shows_others`), not for its lines of sight. A crown within the
  tree margin of another building counts as that building's edge, at its eave height
  (`HouseTask._against`): in Gazebo the spruce, trimmed to the neighbour, hid the
  neighbour's front corner, and a view from before the neighbour held their gutter in
  the part judged, nearer than ours.
- Pieces of one eave are joined when the shorter lies near the longer one's line (before,
  near the line of whichever came first): a 2 m piece turned 12 degrees at a corner of
  tree_front's east eave lay 0.2 m from the eave's line, 1.0 m from its own, and stayed
  a false eave. The joined line weights the pieces' directions by length squared and
  their places by length, and faces the way it runs: a bearing mixed by length with the
  line along one piece had skewed the next join by up to 4 degrees.

- The zones seen in flight are worked out again from the scans' zones at each move, and
  a zone unchanged since the last decision is the same object. The first Gazebo flight
  of this change took 3 s per decision at the median (main 0.8 to 1.5 s): the zones were
  worked out on top of the last ones and the planner inflated new 0.25 m zones each
  time; the vehicle's state went stale 13 times and PX4 left offboard mode
  (`20261203-213647`).

## Evidence

- Unit tests, each failing on the code before: the neighbour's front seen only in flight
  keeps 2 m and the house's roof within a metre of it nothing new; a corner seen on
  arrival with the way back passing nearer it: straight out, under a metre; a view from
  before a neighbour 3.5 m away, low, holds their gutter in the part judged, higher not,
  and the planned view has lines of sight within 2 m of the neighbour; a 2 m piece
  turned 12 degrees joins its eave either way round.
- Replayed, 18 of 55 recorded flights make the same decisions; every tree_corner flight
  changes at the ring station by the neighbour; the house flights only in the photo plan
  (the eave merge), basic, clean and rotated not at all.
- Offline, the six house scenes at both depth ranges make the same decisions; tree_front
  passes (it failed on main on the false eave); tree_corner keeps 2 m from every building
  and photographs the west gutter's north end, its south end left as on main.
- Measured again from the scans of the 175 kept Gazebo runs, the eave merge changes 71
  runs' eaves: 44 missed become 39, 26 extra 12, the worst offsets 3.2 m smaller in all.
- Gazebo at 10 m with Claude judging, after the speed-up: in four tree_corner flights
  the drone never came within 2.27 m of the neighbour by the true poses (main 1.61 and
  1.70 m), nor within 3.89 m of a tree, and judged 21 of 21, 26 of 26, 23 of 24 and 21 of
  22 right; the west gutter's north end was photographed in all four. In the second
  (`20261203-230117`) the south end was photographed from before the neighbour and its
  gutter was in the part judged: replayed with the crown rule, that view is given up,
  and the last two flights left the south end unphotographed. tree_front passed (26 of
  26), two_storey, row_middle and row_end passed. Twice the vehicle state went stale in
  flight with decisions short, a tree_front and a row_end flight landed early
  (`20261203-220943`).

## Not fixed

- The west gutter's south end: from before the neighbour, its gutter is in the part
  judged once the altitude is 0.45 m off; the scene's check of what can be photographed
  does not ask what else the photo holds, and counts it missed.
- The east eave above the garage roof was measured 3.6 m, 3.0 m or not at all in three of
  the four tree_corner flights, when the high ring passed 17 m east rather than 20 m
  (main: 4 of its last 11 flights).
- The ring goes round the neighbour's far side, a long and narrow way; the trail home
  within 4.5 m of a bare crown seen since (next).

## Lesson

A rule that stands for another gives up what the other would allow. "Lines of sight keep
2 m from other buildings" stood for "the judged part of the photo holds no other gutter";
along a narrow gap the first gives up every view and the second only some. Where the
real requirement can be computed (here, the crop the judge gets), check that. And a
safety change that widens what is in the way needs a way out when the drone finds itself
inside it: the way it came may be what is now too near.

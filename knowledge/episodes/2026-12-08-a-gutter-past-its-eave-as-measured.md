---
id: 2026-12-08-a-gutter-past-its-eave-as-measured
date: 2026-12-08
kind: fix
topic: eave-measurement
skills: []
conditions:
  data: simulation (Gazebo flights' recorded decisions, replayed; offline flights)
  platform: X500 quadcopter, a forward and a down-looking depth camera and a gimbal camera
    (class A+D), PX4 SITL, Gazebo
  sensor: the survey's depth scans, merged into a height map of 0.2 m cells
  scene: tree_front and tree_front_prior (a garage behind a bare tree, against the
    house's taller wall)
  phase: measuring the eaves after the survey, and the report
sources:
  commits: []
  runs: [log/eval_m2/20261207-210725/tree_front_prior,
    log/eval_m2/20261208-112333]
  cases: []
---

# A gutter past its eave as measured

## What happened

In tree_front and tree_front_prior the garage's south gutter runs along the garage's front
from the house's wall to the garage's corner, 5.3 m of it in view, behind a bare tree. No
viewpoint keeps clear of the tree and shows it, so the scene expects it set aside and the
report to say so. The survey measured its eave 2.6 m long, from the corner westwards (in
`20261207-210725` from 9.1 m east; the garage meets the house at 6 m). The measured part
was set aside and said so; the 2.4 m to the west was in no eave, so in no segment, and
the report said nothing of it. The evaluation counted it unexplained in 20 of the 37
tree_front and tree_front_prior flights kept since 2026-12-01.

## Why

Behind the tree the survey saw the garage's roof in pieces. In `20261207-210725` west of
the measured eave 1.4 m of it was not seen at all, then 0.8 m of roof at the eave's
height, then the house's wall. An eave is measured where its edge is seen, the roof
dropping away outside it; there, the ground in front was not seen either. The eave's
west end was where the data stopped, not where the roof did.

## What changed

After the eaves are measured, each end is followed along the eave's line
(`heightmap.runs_on`): while on the line or just inside it the roof goes on at the
eave's height, or is not seen for up to 2 m between pieces of it, the gutter may go on.
It stops where what is seen there is not that roof (the ground past a corner or a gable, a taller
part), where the roof goes on outwards too, 1 m out (a wing in front), or on another
building. A run of 1 m or more is set aside as a part of the gutter "past its west end",
not measured and so not inspected (`inspection.unmeasured_parts`), less what the segments
reported already reach past the end (0.3 m, or 1.2 m by a taller wall; Codex, PR 24), and
the report names it: "Not measured, so not inspected: lower south gutter past its west
end (2.1 m)." Not in a townhouse row, whose eaves end at the party walls on purpose.

The report also lists segments it set aside as "Not inspected" rather than "Could not
tell", and as "1 of 2" rather than "1 of 1".

## Evidence

- The flight's decisions replayed (`20261207-210725/tree_front_prior`): the eaves as
  measured in flight, and the gutter's west 2.4 m, from 9.1 to 6.7 m east, set aside.
  With it the report scores 26 of 26 and no problem; it scored 25 of 25 and the 3.2 m
  unexplained.
- On the maps two earlier flights saved (all their scans, not only the survey's) the
  garage roof's edge west of the eave lay up to 0.6 m further out, as scans not quite
  lined up spread an edge. Looked for 0.6 m out, that spread edge read as
  the roof going on outwards and stopped the walk after 1.0 m; 1 m out, it is followed
  1.8 and 2.2 m. The same maps show the porch's roof spread 1.2 to 1.4 m past its end,
  which the survey's own map, the one measured on, does not: a roof spread like that in
  the survey's map would be set aside as unmeasured, the report then saying less was
  inspected than was.
- Offline, all 14 scenes (`sim/mission_check.py`): every plan as before. tree_front_prior
  now passes, its garage gutter's 2.4 m set aside, the only part set aside in any scene;
  tree_corner fails as before.
- Eight other Gazebo flights replayed with no decision different (basic, close_neighbours,
  close_neighbours_prior, rotated, tree_corner, tree_front, two_storey,
  two_storey_below_lip): no part set aside, every score as before.
- Gazebo (`20261208-112333`): tree_front_prior passes, 26 of 26, its report naming the
  garage gutter's west 2.6 m not measured. tree_front names that gutter's 2.4 m and
  judges 25 of 25 right, but its house's south eave was measured 2.8 m short of its
  corner, and those 2.55 m of gutter were not photographed. There just inside the edge
  only the ground under the overhang had been seen, the roof above it not, so the walk
  stopped at once; the edge itself had been seen, on the line. With the line's own cell
  counted, the replayed flight names that part too (3.0 m past its east end, the corner
  0.2 m short of that), and the other flights and scenes above come out the same. The
  evaluation still fails tree_front there: that part could have been photographed.

## Lesson

An eave's measured end is where the measurement stopped. Before the report says what
the gutters hold, look past each end: where the roof goes on, the gutter does, and what
was not measured there was not inspected either. Saying so is the least; where the part
could be photographed, photographing it is the next step.

---
id: 2026-12-08-photographing-a-gutter-past-its-eave-as-measured
date: 2026-12-08
kind: fix
topic: eave-measurement
skills: []
conditions:
  data: simulation (Gazebo flights, and Gazebo flights' recorded decisions replayed;
    offline flights)
  platform: X500 quadcopter, a forward and a down-looking depth camera and a gimbal camera
    (class A+D), PX4 SITL, Gazebo
  sensor: the survey's depth scans, merged into a height map of 0.2 m cells
  scene: tree_front and tree_front_prior (a two-storey house and its garage, a bare tree
    in front of the garage)
  phase: measuring the eaves after the survey, and planning the photos
sources:
  commits: []
  runs: [log/eval_m2/20261208-112333, log/eval_m2/20261208-153131,
    log/eval_m2/20261208-161138, log/eval_m2/20261208-164020]
  cases: []
---

# Photographing a gutter past its eave as measured

## What happened

Since PR 24 the report has named the part of a gutter that lies past its eave's measured
end, where the roof runs on at the eave's height, as not measured and so not inspected
(episode 2026-12-08-a-gutter-past-its-eave-as-measured). In the Gazebo tree_front flight
`20261208-112333`, the house's south eave was measured 2.8 m short of its corner. Nothing
hides the east 2.55 m of that gutter. The evaluation failed the flight because that
stretch could have been photographed and was not. Naming the part was right; leaving it
without a photo was not.

## Why

The plan photographs eaves segment by segment. What lies past an eave's measured end
belongs to no segment, so it never got a viewpoint, however clear the view of it. The
run past the end (`heightmap.runs_on`) was found only to be reported.

## What changed

Before the photos are planned, each eave is carried on past its measured ends by the
run `runs_on` finds there, when the run is 1 m or more (`inspection.lengthened`). The
plan then photographs that stretch like the rest of the gutter, or sets it aside segment
by segment with the reason. The run stops at another of the house's eaves at about the
same height (within 0.4 m):

- where that eave's line crosses the run, within 1.5 m of that eave: a corner. In
  tree_front the walk went 0.3 m past the corner, onto the corner's edge spread by scans
  that were not quite lined up.
- at that eave's near end, if it lies along the same line: another piece of the same
  eave.

This is not done in a townhouse row, whose eaves end at the party walls on purpose. The
report's separate parts ("Not measured, so not inspected") are gone: such a part is now
in a segment, which is either photographed or set aside.

A segment set aside now gives its eave's height in the report, as a photo's claim
already did. Carried on to the house's wall, the garage's gutter lies, seen from above,
along the same line as the house's south gutter, which runs on above it. In the first
Gazebo flight with this change (`20261208-153131`, tree_front_prior), the garage gutter's
west segment, set aside, reached 0.3 m past the house's corner along that line. Without
a height, the evaluation counted that stretch as the house's gutter, which can be
photographed, and marked the row wrong. With the height, the same report scores 25 of
25 with no problem.

## Evidence

- The tree_front flight `20261208-112333`, its decisions replayed:
  - The house's south eave is carried on 2.7 m east, to the east eave's line. It now has
    5 segments, the last from 4.0 m to 6.7 m east, photographed from the side.
  - The garage's gutter is carried on 2.4 m west, to the house's wall, in 2 segments:
    the west one photographed from the side, the east one set aside.
- The same flight's tree_front_prior, and `20261207-210725/tree_front_prior`, replayed:
  the garage gutter is carried on 2.6 m and 2.4 m.
- Fourteen other Gazebo flights replayed (`20261207-180531`, `-192639`, `-195928`,
  `-210725`: basic, close_neighbours, close_neighbours_prior, rotated, row_end,
  row_middle, tree_corner, tree_front, two_storey, two_storey_below_lip): no eave
  carried on and no decision different. In one, two survey decisions took depth frames a
  different number of times, as they do with the code before this change.
- Offline, all 14 scenes (`sim/mission_check.py`):
  - Every flight is the same as before, except in tree_front_prior. There the garage's
    gutter is carried on 2.6 m west, in 3 segments with the middle one set aside, and
    the scene passes.
  - tree_corner fails as before. Its east eave above the garage was not measured at all,
    so there is no eave to carry on.
- Gazebo, three rounds of tree_front and tree_front_prior with this change:
  - `20261208-153131`: tree_front scored 26 of 26, nothing carried on. tree_front_prior
    carried the garage's gutter on 2.6 m to the house's wall and set aside both its
    segments. Its one wrong row came from the missing height (above); rescored with the
    height, it scores 25 of 25.
  - `20261208-161138`, with the height: tree_front scored 26 of 26, nothing carried on.
    In tree_front_prior the garage's north eave was measured 14.6 degrees askew, and
    1.05 m of that gutter was not photographed. Nothing was carried on there: this is a
    separate open problem: that eave was measured askew in 2 of the 22 tree_front and
    tree_front_prior flights kept since 2026-12-05 that measured it (the other, 16.9
    degrees, `20261207-150105`).
  - `20261208-164020`: tree_front carried the garage's gutter on 2.6 m west and passes,
    26 of 26. tree_front_prior stopped during the survey, before any eave was measured,
    on a leg rejected 4.5 m from a bare crown.
  - In none of these six flights was the house's front eave measured short. The photo
    past its measured end is shown by the replay above, not yet in flight.

## Lesson

Finding what was not measured is half the job. The plan must then take that stretch in
as it takes in the rest of the gutter, or say segment by segment why it cannot. Where
the roof runs on past a measured end, carry the eave on, and photograph the gutter as
far as the roof goes.

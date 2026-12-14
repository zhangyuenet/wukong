---
id: 2026-12-14-a-gutter-carried-on-where-the-roof-was-not-seen
date: 2026-12-14
kind: fix
topic: eave-measurement
skills: []
conditions:
  data: simulation (Gazebo flights' recorded decisions and scans, replayed; then flown),
    and offline (sim/mission_check.py) on the public scenes
  platform: X500 quadcopter, a forward and a down-looking depth camera and a gimbal camera
    (class A+D), PX4 SITL, Gazebo
  sensor: depth scans, 10 m range, no noise, 0.2 m height-map cells; a site prior from
    the town's open lidar, 0.5 m cells, placed by the buildings measured, within 1.3 to
    1.8 m
  scene: the owner's house (private); a wing whose long side runs 17.5 m, 2.3 m from a
    neighbour, a spruce at its front corner; the lot's line 0.7 m past its gutter; a
    steep roof
  phase: measuring the eaves after the survey, and planning the photos
sources:
  commits: []
  runs: [log/eval_m2/20261213-152512/owner_home, log/eval_m2/20261213-155315/owner_home,
    log/eval_m2/20261213-173855/owner_home, log/eval_m2/20261213-175136/owner_home,
    log/eval_m2/20261213-181249/owner_home, log/eval_m2/20261213-183124/owner_home,
    log/eval_m2/20261213-184558/owner_home, log/eval_m2/20261213-222237/owner_home,
    log/eval_m2/20261213-224113/owner_home, log/eval_m2/20261213-232223/owner_home,
    log/eval_m2/20261213-233419/owner_home, log/eval_m2/20261213-234453/owner_home,
    log/eval_m2/20261214-124659/owner_home, log/eval_m2/20261214-125937/owner_home,
    log/eval_m2/20261214-130622/owner_home, log/eval_m2/20261214-133413/owner_home,
    log/eval_m2/20261214-134501/owner_home]
  cases: []
---

# A gutter carried on where the roof was not seen

## What happened

The owner's house has a wing whose north-west side runs 17.5 m, 2.3 m from a neighbour,
with a spruce at the wing's front corner. The lot's line is 0.7 m past the gutter. No
drone may stand outside that side, so its roof is seen only from above, by survey
stations standing over it.

In the 24 Gazebo flights of 2026-12-13 its eave was measured to one of three lengths:
- to 14 m, 12 flights;
- to 10.5 to 11.6 m, 7 flights;
- to 5 to 6.5 m, or barely at all, 5 flights.

Past 14 m, the walk under the crown (2026-12-10) carries the gutter on to the corner, and
the report sets aside what no viewpoint can photograph. Past a shorter eave the roof
was not seen for more than the 2 m that walk crosses. The rest of the gutter, 7 m to
12 m of it, was in no report. The evaluator flagged the part no viewpoint can
photograph (10.5 to 17.5 m) as UNEXPLAINED. In the shortest cases it also flagged the
part it could photograph as MISSED.

## Why

Two survey stations decide it.

- The roof ring's station about 7.7 m along the side. Its spot was free but for the part
  of the house not seen yet. Over that part the planner takes the house as tall as it
  may be, capped by the rays that passed over it: 9.45 m here, so with its 2 m margin
  it is 0.15 m above the roof ring. The way there crossed nothing unseen, so no look
  across the roof was made first. The way also started at the edge of the 4.7 m margin
  of a single 0.5 m cell the prior has, 8.1 m high, on the neighbour's roof edge (a
  chimney or a vent; the scene has nothing there). The planner found no way, the ring
  went on round the house, and the edge ring's stations along that side lay behind its
  one turn.
- The station about 11 m along. The spruce's margin (the prior's 3 m and its error of
  1.3 to 1.8 m) moved it 2 m along the edge and 2.5 to 3 m in; from there the down
  camera saw the eave to 14 m. Where no spot within those 2 m was free, it stood 4.7 m
  in or nowhere, and the eave stopped at 10.5 m.

## What changed

The survey is left as it is: the report no longer depends on it reaching that side.

- `heightmap.runs_on` is given where the placed site prior has the house, and how high
  (`house`), and its error (`house_in`). Where nothing is seen on the eave's line, and
  the prior's edge there (its first house cell inward within its error) stands at the
  eave's height (within 0.75 m), the walk goes on however far, and the run reaches as
  far as that. A lower roof there (the pavilion past the wing's end) or a taller block
  belongs to another gutter, not this one: the walk stops.
- What the prior has that is not a building, higher than the eave over its line, hides
  the gutter as a crown that was seen does (`HouseTask._prior_on`, `_over`).
- `lengthened` looks as far past an end as the house's rectangle is long when the prior
  is placed (10 m before).
- The first flights with this found one more stop. An eave measured to 5.6 m and 1.3°
  askew was carried on until, 7.6 m past its end, its line ran 0.24 m inside the real
  edge. There it met the stretch of roof that one station had seen, 0.6 to 0.7 m above
  the eave on the steep roof, and took it for a higher roof ahead. Where the prior
  has the house's edge at the eave's height, what is seen higher there is now taken
  for the roof rising inward of the line, and the walk goes on.

## Evidence

- Replayed with both changes, the flights of 2026-12-13 from 15:25 on and the first
  three below: 15 replay as flown (two more differ in many decisions and are not
  compared). Scored with the flown photos and the replayed set-aside segments, none
  gains a WRONG, UNEXPLAINED, TOO CLOSE, UNDER A CROWN, OFF THE LOT or NOT BACK line;
  10 lose this gutter's UNEXPLAINED lines (one or two each). In five, the plan
  photographs 1 to 3 more segments of this gutter, which were not flown and so cannot
  be scored. Of the 13 replayed before the second change, it alters none.
- Offline, the 15 public scenes give main's result: 14 OK, `tree_corner` NOT OK. The
  two scenes with a prior plan exactly as on main, with and without the second change.
- Flown with the first change, three flights in Gazebo (2026-12-14):
  - 124659: the eave was measured to 5.6 m and carried 7.4 m, then stopped as above;
    14 to 17.5 m was UNEXPLAINED. Replayed with the second change, it reaches the
    corner, and that line goes.
  - 125937: the survey ended after 5 stations, held at the takeoff point between the
    driveway's crowns. That side was never measured, and the gutter was not reported.
    This has nothing to do with the change, which acts after the survey.
  - 130622: measured to 14 m and carried 4.4 m to the corner; no UNEXPLAINED. One
    segment that could have been photographed was set aside: the way to it was steeper
    than the camera sees ahead.
- Flown with both changes, three flights in a row (2026-12-14), each back at the
  takeoff point, none with TOO CLOSE, UNDER A CROWN, OFF THE LOT or NOT BACK:

  | Flight | Eave measured | Carried on | This gutter's 7 segments | All reported sections |
  |---|---|---|---|---|
  | 133413 | 12.3 m | 6.0 m | all right: 1 to 4 photographed, 5 to 7 not inspected | 22 of 26 right |
  | 134501 | 14.6 m | 3.8 m | all right | 21 of 27 right |
  | 135621 | 10.0 m | 8.2 m | all right | 21 of 26 right |

  Before, an eave measured to 10.5 to 11.6 m left 6 to 7 m of this gutter out of the
  report.

## Lesson

A gutter a survey did not see is not a gutter that is not there. Where the drone cannot
see the roof, a site prior can still say the house goes on, and how high its edge is;
the report then says the gutter there was not inspected, and the plan photographs what
it can of it. A walk along a measured line must allow for the line being a little
askew: far from where it was measured, its probes land on the roof beside the edge.

---
id: 2026-12-11-a-prior-placed-again-closed-the-trail-home
date: 2026-12-11
kind: fix
topic: planning-on-a-changing-map
skills: []
conditions:
  data: simulation (Gazebo flights' recorded decisions, replayed)
  platform: X500 quadcopter, a forward and a down-looking depth camera and a gimbal camera
    (class A+D), PX4 SITL, Gazebo
  sensor: forward depth camera, 10 m range, frames in flight into a 0.25 m voxel map; a
    site prior from the town's open airborne lidar, positions within 3.5 m
  scene: the owner's house (private), a neighbour's chimney 4 to 5 m from the way to the
    roof ring
  phase: the roof ring, after the prior was placed again
sources:
  commits: []
  runs: [log/eval_m2/20261210-234640/owner_home, log/eval_m2/20261211-104054/owner_home]
  cases: []
---

# A prior placed again closed the trail home

## What happened

The owner's scene in Gazebo. On its way to the roof ring the drone flew a leg past a
neighbour's chimney. The open lidar classes a chimney with the trees and the rest, so
the site prior keeps a tree's margin from it, 3 m, grown by how far off the prior may
still be. When the leg was flown the prior was placed within 1.37 m, and the leg was
clear. Some stations later the prior had been placed again, by more of what was
measured: 0.5 m further west, and within 1.75 m. The leg now lay 4.3 m from where the
prior put the chimney, inside its 4.75 m. Two stations on, the decision had no planned
way home that class A may fly (its climb was not seen free), so the way home went back
along the trail, and that leg failed the plan check. The ways round it crossed other
margins. Mission refused the decision's plan, the drone flew home on the plan it had,
and landed without a photo.

## Why

The prior is placed afresh at every decision, by all the scans, and its stated error is
the spread of the shifts that fit nearly as well. Where the site's heights fit the
prior worse (here 0.7 m apart on average), measuring more of it widens that spread
rather than narrowing it: 1.37 m by 68 m^2 of buildings, 1.75 m by 249 m^2. So a
prior's margins both move and grow during a flight.

The plan check held every leg of the way home to the latest map, as it should for what
was seen since: on row_end a corner seen later is really there (2026-11-30). A prior's
zone is not that. Placing the prior again tells nothing new about the chimney; it is a
new estimate of where the whole grid lies. Each placement claims the prior lies within
its error of its shift, and those claims hold (no placement in 147 replayed was further
off than it claimed). The leg was checked against the earlier claim, so it is clear of
the prior wherever both claims say it may lie. And the drone had flown it.

## What changed

`check_plan` takes the points flown (`flown`). A leg along them all the way, within
0.1 m, is not held to the zones known before the flight (`HeightField.prior`, set on
every zone of the site prior), only to the rest. `Mission` keeps the points itself, each
takeoff and go-to reached, so the check does not depend on the task's own record;
`HouseTask` checks its ways home the same way with its trail, which holds the same
points.

## Evidence

- Replayed, the failing decision's plan passes the check with the trail and fails
  without it, with the error the flight logged.
- Unit tests: a leg back along the path flown passes a prior zone that closes it
  otherwise; a leg 1 m off the path, a corner cut, or a zone measured rather than known
  before the flight still fails. In `Mission`, a decision whose way home goes back
  along a go-to flown is taken; the same way 1 m off is refused.
- Offline, the six scenes with a site prior decide exactly as before; the other eleven
  have no zone the rule touches.
- In Gazebo (`log/eval_m2/20261211-104054`), the margin of the same chimney came over the
  same leg twice (4.93 m, later 4.60 m, the prior within 1.93 and 1.60 m). Both plans
  would have been refused before; `Mission` took them by the points it had flown. The
  flight went through, 10 of 12 reported segments right.

## Lesson

A prior's margins are claims about where known things may lie, and they move whenever
the prior is placed again. Hold them against the ways the drone has not flown, not
against the ones it has: a leg flown was checked against an earlier claim that still
holds, and the drone itself has been through it. What was measured since is different:
it is new knowledge, and it counts on every leg.

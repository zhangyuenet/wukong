---
id: 2026-12-07-a-margin-rounded-to-cells-closed-the-way-home
date: 2026-12-07
kind: fix
topic: planning-on-a-changing-map
skills: []
conditions:
  data: simulation (a Gazebo flight's recorded decisions, replayed)
  platform: X500 quadcopter, a forward and a down-looking depth camera and a gimbal camera
    (class A+D), PX4 SITL, Gazebo
  sensor: the site prior's heights on 0.5 m cells, placed by the buildings measured
  scene: tree_front_prior (the prior 1.3 m off, the trees grown 1 m since)
  phase: the survey's first stations, after the prior was placed again
sources:
  commits: []
  runs: [log/eval_m2/20261207-160712/tree_front_prior,
    log/eval_m2/20261207-210725/tree_front_prior]
  cases: []
---

# A margin rounded to cells closed the way home

## What happened

In tree_front_prior the drone had reached the first station of its high ring when the
site prior was placed again by what had been measured: 0.5 m further west than before,
within 0.809 m where it had been within 0.75 m. The trees' no-fly zone moved with it and
its margin grew to 3.809 m. The next plan was refused by Mission's check, and so was the
rest of the plan already flying: the way home's last leg, back along the trail to the
takeoff point, "comes within 3.809 m of no-fly box trees and the rest (site prior)". No
other way home passed either. The drone held for 60 s and landed where it was, without a
photo.

## Why

The leg kept 4.47 m from the nearest cell of the prior's crown. The check grows a height
field by whole cells (`HeightField.inflated`): a cell is blocked if any point of it is
within the margin, so a point up to a cell's diagonal further out, 0.7 m at 0.5 m cells,
counts as within. The 0.5 m move of the prior took the leg over that edge. Every leg
refused in that decision kept 4.25 to 4.47 m. The message said 3.809 m; the test was
about 4.5 m.

## What changed

Mission's check measures a height field's margin (`skills.Within`): a point is within if
it is within the margin of a cell sideways and below its top plus the margin. The zone
itself still reaches the cells next to what was seen, as before, and the cells' test
stays a quick first look. Planning keeps the cells' slack (`Planner`): its plans keep
some room beyond the margin, so a plan made on one placement of the prior is less often
refused when the next one moves the zones a little.

## Evidence

- The flight's decision replayed (`decision_replay.py`): the way home no longer fails,
  and the decision's plan passes Mission's check from where the drone was.
- All 14 scenes offline (`sim/mission_check.py`): nine plan and fly exactly as before. In
  five a leg the check refused before passes now, and the plans differ after it:
  close_neighbours_prior, row_end and tree_corner end as before; tree_front skips one
  gutter segment that no viewpoint shows, and says so; tree_front_prior, from a low-ring
  station 4 deg further round, measures the garage's south gutter behind the tree 2.6 m
  long, not 5.0 m, and the 3.2 m of it that no viewpoint shows is left out of the report:
  the open problem of that gutter, met offline now.
- The decisions of a whole Gazebo flight (close_neighbours, `20261207-195928`) replayed
  in 21.1 s, 20.6 s before: the measuring costs little, as only points within the cells'
  margin are measured.
- In Gazebo (`20261207-210725`) tree_front_prior flew to the end twice and came home,
  25 of 25 sections judged right each time; both reports left out the 3.2 m of the
  garage's south gutter that no viewpoint shows. In the same evaluation tree_front's
  decisions replay the same with the old check: its two skipped sections are not this
  change's.

## Lesson

A check that says "within 3.8 m" must measure 3.8 m. Rounding to cells is a fine way to
plan with slack; in the check that decides whether anything may fly, the slack became a
wall that a half-metre correction of a map could move onto the way home.

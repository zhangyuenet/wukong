---
id: 2026-11-30-way-home-on-the-latest-map
date: 2026-11-30
kind: fix
topic: planning-on-a-changing-map
skills: []
conditions:
  data: simulation (Gazebo run, offline mission check)
  platform: X500 quadcopter, PX4 SITL; sensor class A (one level, forward-looking camera)
  sensor: forward-looking depth camera, level, 10 m depth range
  scene: row_end (end unit of a four-unit townhouse row)
  phase: survey, low ring; the way home planned with every decision
sources:
  commits: []
  runs: [log/eval_m2/20261130-202300/row_end]
  cases: []
---

# A trail flown once was flown again without a check

## What happened

Every decision ends with a way home. A drone that sees only ahead (class A) takes the
planned way home only if all of it has been seen free. Otherwise it goes back along the
trail it flew, with corners cut where a straight leg is seen free and clear.

On `row_end` at 10 m, the way back included a slope flown earlier from the high ring
down to the low ring. A corner of the end unit, seen after that slope was flown, now
came within the 2 m margin of it. The plan check rejected the whole survey step, and
the survey ended with no photos (episode `2026-11-30-fallback-plan-on-an-old-map`).

## Why

Cut legs were checked on the latest map; legs of the trail itself were not. "Flown
once" was taken to mean "clear", but the map behind that judgement had changed. Also,
the only shortcuts tried were to later points of the trail. Those were all high up, and
too steep to reach from the low ring. A level leg straight to above the takeoff point
was never tried, though the open column there is the way down anyway.

## What changed

Going back along the trail, from each point:
1. First try a level leg to above the takeoff point. It must be seen free and clear on
   the planner's map, and a level leg is never too steep.
2. Otherwise cut corners as before.
3. A leg of the trail itself is kept only if it passes the plan check on its own,
   against the same limits the mission state machine checks. If it fails, take the
   planned way home from there, if class A may fly it. If that also fails, keep the leg
   and let the check decide; the mission then holds for the safety pilot.

## Evidence

A unit test sets up a trail back up a slope that is now too near a corner seen since.
The old code kept the slope; the new code goes level to the open column.

Offline, all six scenarios pass at 10 m and at 18.5 m, with the same distances except
`row_middle` at 10 m, 452 m to 435 m: its way home levels to the column sooner.

On the first version of the per-leg check, many legs failed offline that the state
machine accepted. That version tested the legs against stricter limits than the state
machine uses, and it counted the check's closing landing as part of the leg. A check
that decides whether a plan may fly has to be the same check, on the same limits.

Gazebo, with Claude judging the photos: no plan was rejected and the drone never held
in any run.
- At the default 10 m, five scenarios passed (`log/eval_m2/20261130-230746`). `row_end`
  failed for an unrelated reason: the photo was judged a middle unit.
- At 18.5 m all six passed (`log/eval_m2/20261201-000439`).

## Lesson

What was safe on an old map is not known to be safe on the new one. Recheck a path
built from history, the way back along a trail, against the latest map, using exactly
the check that will judge it. Offer the simplest safe alternative too: here, a level
leg to the point where a vertical descent is known to be clear.

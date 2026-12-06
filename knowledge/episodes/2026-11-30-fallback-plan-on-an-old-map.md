---
id: 2026-11-30-fallback-plan-on-an-old-map
date: 2026-11-30
kind: fix
topic: planning-on-a-changing-map
skills: []
conditions:
  data: simulation (Gazebo run)
  platform: X500 quadcopter, PX4 SITL, offboard control by wukong's mission state machine
  sensor: forward-looking depth camera, level, 10 m depth range
  scene: row_end (end unit of a four-unit townhouse row)
  phase: survey, low ring; replanning in flight after each scan
sources:
  commits: []
  runs: [log/eval_m2/20261130-202300/row_end]
  cases: []
---

# The fallback plan flew the leg the check had just rejected

## What happened

In flight, each decision hands wukong's mission state machine new skills and, often,
new limits: the no-fly zones of the latest map. The state machine checks the new plan
before it takes it. If the check fails, the old plan goes on.

On `row_end` at 10 m, a survey step was rejected. Its way home followed the trail back
up a slope flown earlier, and that leg now came within the 2 m margin of the end unit's
corner, seen since. The old plan's way home had the same leg. The state machine went on
with the old plan and flew it. The leg was 3.1 m from the true house, so nothing was
hit. The survey ended there, with no photos.

## Why

The old plan had been checked on the map of its time. Keeping it after a rejection
trusted that older check over the newer one. The newer map was right that the leg was
too close; the fallback used the older map anyway.

## What changed

When a decision comes with new limits and is rejected, what is left of the old plan is
checked on those limits too:
- If it passes, the mission goes on with it, on the new limits.
- If it fails, neither plan is a way out. The drone hovers where it is and waits for
  the safety pilot. If nobody takes over within 60 s, it lands there, the last resort.

The offline mission check applies the same rule.

## Evidence

Two unit tests of the state machine:
- Both plans share a leg that the latest map blocks. The drone hovers 2 s (as
  configured for the test), lands, and never goes north towards the leg.
- An old plan that still passes on the new limits goes on, and the new limits stay.

Offline, all six scenarios at 10 m and at 18.5 m give the same results and distances
as before.

The rejection itself (a way home that no longer passes on the latest map) is not fixed
here. It is the next task.

## Lesson

A fallback is only as safe as the latest check it passes. When the knowledge behind a
check changes, check the plan you fall back to again, and have a defined action when no
plan passes: here, hover for the safety pilot, then land. Do not keep a plan because it
passed under what was known before.

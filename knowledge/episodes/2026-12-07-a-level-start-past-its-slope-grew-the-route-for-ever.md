---
id: 2026-12-07-a-level-start-past-its-slope-grew-the-route-for-ever
date: 2026-12-07
kind: fix
topic: planning-on-a-changing-map
skills: []
conditions:
  data: simulation (a Gazebo flight's recorded decisions, replayed with its depth frames)
  platform: X500 quadcopter, a forward and a down-looking depth camera and a gimbal camera
    (class A+D), PX4 SITL, Gazebo; decisions in a worker thread, Mission waiting 30 s
  sensor: the voxel map, growing with every depth frame in flight
  scene: two_storey_below_lip
  phase: flying between the gutter photos (the decision "continue")
sources:
  commits: []
  runs: [log/eval_m2/20261207-160712/two_storey_below_lip]
  cases: []
---

# A level start past its slope grew the route for ever

## What happened

In Gazebo, two_storey_below_lip had taken 5 of its gutter photos when a decision,
"continue", started and never returned. After 30 s Mission went on with the plan, the way
home, and the flight ended with 5 of 24 segments right. The decision's thread was still
running when the drone landed, 93 s later.

## Why

`explore.sloped` makes a route's climbs and descents fly as class A may: no steeper than
the camera sees under, and, where the slope's space is not seen free yet, after a level
start straight on (`lead_in`, 3.5 m). Here the leg was 2.75 m long and 0.5 m down. The
first loop gave the slope its run by backing off; the second inserts the level starts.
It put the start 3.5 m on from the back-off point, which is past the slope's end; the
leg after it then pointed back, had no level run before it in its own direction, and
asked for a start of its own; that one went past again, and so on. The route alternated
between two points, growing by one each step, and the loop had no bound.

The replay did not show it at first: given no depth frames during the decision, the map
did not change and the route came out otherwise, in 0.2 s. With the frames the flight
had taken, as recorded (27,568 calls for frames during the decision), it hung the same
way, and so did the bare call with every space free.

## What changed

A level start lies inside its leg, ending at least 5 cm before the slope does, and once
it is inserted the slope after it is not looked at again (`explore.MIN_LEAD`). The node
now logs where a decision's thread is when Mission stops waiting for it (`mission_node`),
so that a hang names its line in flight.

## Evidence

- The call from the flight, with every space free: never returned before; now a route of
  three points, no leg steeper than allowed.
- 300 random routes (seed 3) with a 3.5 m level start: the old code hung on 1, the new
  one finishes all, each well within 2 s.
- The flight's decision replayed with its frames: stuck in `sloped`'s level-start loop
  (`lead`, then `sloped`), the route grown to 4,104 points within 4 s.
- All 14 scenes offline: the same results as before, routes a few metres different.

## Lesson

Every loop that inserts into what it walks needs a bound, or a proof that each insertion
ends a need. And a replay that leaves out what changes during a decision, here the depth
frames still arriving, can make a hang vanish: replay with all the inputs the flight had.

---
id: 2026-12-11-landed-with-the-momentum-of-the-last-leg
date: 2026-12-11
kind: fix
topic: handing-over-to-the-autopilot
skills: []
conditions:
  data: simulation (Gazebo flights, the vehicle's true poses recorded alongside)
  platform: X500 quadcopter, a forward and a down-looking depth camera and a gimbal camera
    (class A+D), PX4 SITL, Gazebo
  sensor: none involved; PX4's local position and the simulator's true pose
  scene: the owner's house (private), taken off from a driveway between two crowns, an
    open column 2.5 m in radius confirmed by the operator
  phase: the end of the mission, back above the takeoff point and landing
sources:
  commits: []
  runs: [log/eval_m2/20261211-221132/owner_home, log/eval_m2/20261211-151521/owner_home,
    log/eval_m2/20261211-223011/owner_home, log/eval_m2/20261211-104054/owner_home]
  cases: []
---

# Landed with the momentum of the last leg

## What happened

In the owner's scene the drone takes off from a driveway between two crowns, in an open
column 2.5 m in radius. In `log/eval_m2/20261211-221132` it flew the whole mission, came
back to the takeoff point and landed 2.1 m from it, passing 1.9 m from the tree beside
the driveway (margin 3 m): the evaluator scored it TOO CLOSE. In `-151521` it landed
1.4 m off and passed 2.2 m from the same tree.

## Why

`Mission` ends a plan with ReturnHome: fly to above the home point, and once there
(within 0.5 m) ask PX4 to land. In both flights the last leg came level into the column
at 3 m/s; within 0.5 m of the point the drone counted as there, and PX4 was asked to
land at once. PX4's land mode descends where the vehicle is, keeping its momentum: in
221132 the log shows it 0.7 m short of the point at 3.0 m/s when landing was asked
for, then 2.1 m past it, along the direction of the last leg, from 9.6 m down to the
ground. In `-223011` and `-104054` the last leg came down the column, the horizontal
speed was near zero, and the drone landed within 0.2 m of the point.

The flight layer already knew this: a land request in flight (`Mission._brake`) holds
the position until the vehicle is slower than 0.3 m/s, written after a stop at 7 m/s
drifted 30 m. The normal end of a plan did not go through it.

## What changed

ReturnHome and Land hand the vehicle to PX4 only once it is over the landing point and
slower than `MissionConfig.brake_speed` (0.3 m/s), or, still moving, `brake_timeout`
(5 s) after it first got there (`Mission._to_land`). Land holds where the plan was
going, as ReturnHome holds the home point.

## Evidence

- Four Gazebo flights of the owner's scene: the two whose last leg was level at 3 m/s
  landed 1.4 and 2.1 m on, in the leg's direction; the two that came down the column
  landed within 0.2 m.
- Unit tests: over the point at 3 m/s, neither ReturnHome nor Land asks PX4 to land
  until the vehicle has slowed; a vehicle that never slows is landed after the brake
  timeout. Both fail on the old code.
- Gazebo with the change: see docs/PLAN_LOG.md, "Still before landing".

## Lesson

Handing the vehicle to an autopilot mode hands over its state as well as the command:
a land mode lands where the momentum takes it. Before a handover that fixes where the
vehicle ends up, bring it to rest at the point first, and bound the wait, so that a
vehicle that cannot settle is still landed.

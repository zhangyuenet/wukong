---
id: 2026-12-06-the-whole-simulation-paused
date: 2026-12-06
kind: fix
topic: software-under-load
skills: []
conditions:
  data: simulation
  platform: X500 quadcopter with PX4's gimbal, a forward and a down-looking depth camera
    (class A+D), PX4 SITL, Gazebo, ROS 2 Jazzy; all in one VMware virtual machine on an
    Apple Silicon laptop
  sensor: the mission node's vehicle state; the true poses recorded by sim/truth_pose.py,
    a process of its own reading Gazebo
  scene: close_neighbours (2026-12-05), tree_front_prior (2026-12-06)
  phase: in flight, between decisions or photos
sources:
  commits: []
  runs: [log/eval_m2/20261205-235629/close_neighbours,
    log/eval_m2/20261206-160703/tree_front_prior,
    log/eval_m2/20261206-171648/tree_front_prior]
  cases: []
---

# The whole simulation paused

## What happened

Twice in Gazebo the mission node's 10 Hz tick stopped: for 13.7 s right after a
decision (close_neighbours, 2026-12-05), and for 6.7 s right after a photo
(tree_front_prior, 2026-12-06). Its vehicle state went stale, PX4 left offboard mode,
and the node landed where the drone was: the flight ended, every section not yet
photographed reported "not inspected" (11 of 26 right in tree_front_prior). The cause of
the first was not found then; the node has logged stalled ticks and long garbage
collections since, and no garbage collection was long.

## Why

Not the node: everything stopped. The true poses, recorded by a separate process from
Gazebo, have a gap as long at the same moment, 13.8 and 7.7 s, the only gaps over 1 s
in their runs, and the drone's true altitude is the same either side of them (11.55 and
11.60 m; 8.42 and 8.23 m): the simulation did not run either. The virtual machine, or
the laptop under it, paused them all; on resuming, the node's clock had moved on and its
last vehicle state was seconds old.

## What changed

Nothing in the mission: on a real drone a stall of the onboard computer is as real, and
landing on lost vehicle state is the right answer to it. The run is flown again, and the
stall is told apart from a fault of the mission's by the gap in the true poses:
tree_front_prior, flown again, passed (25 of 25).

## Evidence

- tree_front_prior: "no tick for 6.7 s", then "no fresh vehicle state: status 7.07 s,
  position 6.87 s old", "-> land (lost vehicle state)"; true poses 2754, one gap over 1 s:
  7.7 s from 1796592470.0.
- close_neighbours: true poses 1284, one gap over 1 s: 13.8 s from 1796533302.7.

## Lesson

When one process stalls, look at a clock that runs elsewhere before blaming it: a gap
in another process's record at the same moment means the machine stopped, not the code.

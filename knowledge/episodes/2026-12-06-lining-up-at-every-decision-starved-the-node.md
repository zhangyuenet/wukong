---
id: 2026-12-06-lining-up-at-every-decision-starved-the-node
date: 2026-12-06
kind: fix
topic: software-under-load
skills: []
conditions:
  data: simulation
  platform: X500 quadcopter with PX4's gimbal, a forward and a down-looking depth camera
    (class A+D), PX4 SITL, Gazebo; the mission node in Python (rclpy), its decisions in
    a worker thread of the same process
  sensor: the depth scans; the vehicle status from PX4
  scene: tree_front_prior
  phase: surveying, placing the site prior at every decision
sources:
  commits: []
  runs: [log/eval_m2/20261206-191729/tree_front_prior]
  cases: []
---

# Lining the scans up at every decision starved the node

## What happened

To place the site prior better, it was placed by the scans lined up as the survey's
are (`HouseTask._lined_up`, register.align_scans) at every decision with new scans. In
Gazebo, tree_front_prior then landed where it was during the survey: "no fresh vehicle
state: status 2.07 s ... old", "-> land (lost vehicle state)". 0 of 26 sections.

## Why

Lining up a survey's scans takes a few seconds of Python for 30 scans. It used to run
once, when the eaves are measured; placed at every decision, it ran over and over in
the decision's worker thread, in the node's process, and the node's own callbacks
waited their turn: PX4's vehicle status, sent twice a second, was taken 2 s late. The
log has it right before the landing: "14 scan(s) lined up", the prior placed, then the
stale status. The true poses have no long gap: the simulation ran on, the node did not.

## What changed

The prior is placed by the scans as they are. Replayed from five Gazebo flights, the
placements claimed no less than they were off without lining up (147 placements).

## Evidence

- `log/eval_m2/20261206-191729/tree_front_prior/run_task.log`: the placement lines,
  "14 scan(s) lined up: heading corrected by -1.8..+1.8 deg", "no fresh vehicle state:
  status 2.07 s, position 0.11 s old", a 0.3 s garbage collection, then the landing.
- Its true poses: two gaps of 1.2 s, none longer.

## Lesson

Work done in a decision shares the node's process: something cheap once is not cheap
at every decision. Measure what a new call costs where it now runs, against the
deadlines of the callbacks beside it.

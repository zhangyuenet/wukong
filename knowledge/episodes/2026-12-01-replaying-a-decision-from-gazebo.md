---
id: 2026-12-01-replaying-a-decision-from-gazebo
date: 2026-12-01
kind: validation
topic: replaying-decisions
skills: []
conditions:
  data: simulation (Gazebo runs, offline mission check)
  platform: X500 quadcopter, PX4 SITL; sensor class A (one level, forward-looking camera)
  sensor: forward-looking depth camera, level, 640x480, 10 m depth range
  scene: row_middle (middle unit of a five-unit townhouse row)
  phase: survey, the way to the far side's low ring; decisions planned in flight
sources:
  commits: []
  runs: [log/eval_m2/20261130-202300/row_middle, log/eval_m2/20261201-114002/row_middle]
  cases: []
---

# A decision met only in Gazebo could not be looked into

## What happened

In one of seven Gazebo runs at 10 m, `row_middle` skipped the three stations of its far
low ring. It had to come down 9 m behind the row, and found "no room for a slope". The
other six runs flew those stations. So did the offline mission check, at the defaults
and with pose drift over six seeds.

The run kept each scan's points and a sample of each frame's points. That was not
enough to find out what stopped every slope.

## Why

Whether the drone may fly somewhere depends on space it has seen empty. A ray that came
back with nothing is what proves that space empty, and the run kept no such rays. The
voxel map of that moment could not be rebuilt, so the decision could not be made again.

## What changed

Every run now records each decision's inputs:
- the decision's label and pose;
- how many scans had come in;
- the house-type answer;
- the depth pixels behind every frame, as many as the conversion reads (every 4th of a
  scan, every 8th in flight), with the pose each frame was converted with;
- which frames the voxel map took at each decision.

`sim/decision_replay.py` gives these inputs, in the same order, to a new task with the
code as it is now, and lists each decision as the same as recorded or not. When a station
is skipped for want of a slope, the log now also says each way tried and what stopped it:
which no-fly zone and where, an altitude limit, or the distance from home.

## Evidence

Every decision came out the same, recorded and replayed:
- offline: `basic` 36 of 36, `row_middle` 38 of 38, `row_end` 36 of 36;
- from Gazebo: `row_middle` at 10 m, 32 of 32. The record was 3.8 MB (659 frames).

To replay offline records the same way, the offline depth stand-in had to give its rays
as float32, as the camera does. That alone changed one of twelve offline runs: one
voxel more or less is enough to change a decision.

## Lesson

When a failure shows only in the full simulation, or on the robot, keep enough to make
the decision again: every input, in the order it came. For free space this includes
the measurements that found nothing, not only the points that hit something. Check the
replay on a run that made no mistake first: every decision must come out the same, to
the bit. A replay that is almost the same misleads.

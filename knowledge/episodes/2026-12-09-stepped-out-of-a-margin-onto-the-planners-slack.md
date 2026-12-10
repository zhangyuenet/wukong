---
id: 2026-12-09-stepped-out-of-a-margin-onto-the-planners-slack
date: 2026-12-09
kind: fix
topic: planning-on-a-changing-map
skills: []
conditions:
  data: simulation (a Gazebo flight's recorded decisions, replayed)
  platform: X500 quadcopter, a forward and a down-looking depth camera and a gimbal camera
    (class A+D), PX4 SITL, Gazebo
  sensor: forward depth camera, 10 m range, frames in flight into a 0.25 m voxel map
  scene: the owner's house (private), a neighbour's gable end 2.7 m past its long side
  phase: the roof ring above the roof's edge, at its back corner
sources:
  commits: []
  runs: [log/eval_m2/20261209-220132/owner_home, log/eval_m2/20261209-233355/owner_home]
  cases: []
---

# Stepped out of a margin onto the planner's slack

## What happened

The owner's scene in Gazebo, its third flight. The roof ring's first station stood above
the back corner of the roof, 11.4 m up. The scan there saw the neighbour's gable end and
the back of the neighbour's house in pieces; they were taken for a bare crown (the frozen
rules, decision 18), and the station was 3.1 m from it, within its 4.5 m margin. The
decision backed the drone out: a level step of 2 m to the west, the nearest point clear
of every margin (`_step_out`). The way home from there went back along the trail, whose
next point was the station itself, within the margin. No other way was found: "the way
home fails the check, and no other way is seen free". Mission's check refused the plan,
the drone flew home on the plan before it, and landed without a photo.

## Why

From the point just stepped out to, the straight leg back to the trail's point before
the corner (6.5 m) was seen free in the voxel map and passed Mission's check: it kept
4.5 m and more from the cells taken for a crown. The planner refused it. Its grid keeps
up to a cell's diagonal more than a margin (`HeightField.inflated`), and the step out
had stopped where the planner's grid ended, 0.25 m clear: a leg along the margin's edge
entered the slack at once. The way round the planner chose went 1.3 m north first, and
its leg from there swept space over the roof beside the trail where no camera had looked
(the frames on the way in faced ahead, the scan at the corner faced out, to the south). `_rejoin` took only the planner's ways,
so every way it tried was refused, and the climb home the planner offered was not seen
free either.

The check has measured margins since 2026-12-07; planning kept the slack on purpose, so
that a plan made on one map is less often refused on the next. A step out of a margin
stops at the planner's edge, the one place where that slack stands between the drone and
every way it came.

## What changed

`_rejoin` tries the straight leg to each later point of the trail before the planner's
way round, on the same terms: seen free, flown as class A may, passing the check.

## Evidence

- Replayed, the decision's way home leaves the step out straight back to the trail and
  climbs home from there; the decision's plan passes Mission's check from where the drone
  was. Before, the same replay gave the recorded refusal.
- A unit test with the same shape (a margin seen beside the trail's last leg, a step out
  just clear, no way round seen free) fails before and passes now.
- All 16 scenes offline (`sim/mission_check.py`) decide and fly exactly as on main: no
  offline flight meets a way home that only the check allows.
- Flown again in Gazebo (`log/eval_m2/20261209-233355`), the owner's scene went through
  for the first time: survey, 10 photos, home. Its decisions replay the same on main,
  plan for plan, so that flight did not need the change: the frames came in otherwise,
  and it backed out at the same corner 1.2 m higher, on the way to a roof look, where
  the way home the planner found was seen free.

The fix rests on the replay and the unit test; no Gazebo flight has used it yet.

## Lesson

Slack in planning is a preference, not a limit. Where a drone stands on the edge of the
slack, as it does after stepping just out of a margin, every way the planner finds goes
round, often through space not seen; the ways the check allows have to be tried as well,
or the slack closes the way home after all.

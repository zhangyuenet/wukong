---
id: 2026-12-09-a-late-scan-answered-a-decision
date: 2026-12-09
kind: fix
topic: software-under-load
skills: []
conditions:
  data: simulation, Gazebo, the owner's private scene (never committed)
  platform: X500 quadcopter, PX4 SITL, Gazebo, sensor class A+D, one virtual machine
  sensor: forward and down-looking depth cameras, 10 m range
  scene: the owner's house, flown in Gazebo for the first time
  phase: the survey, a way check before a decision
sources:
  commits: []
  runs: [log/eval_m2/20261209-215715/owner_home, log/eval_m2/20261209-220132/owner_home]
  cases: []
---

# A late scan answered a decision

## What happened

The owner's scene, flown in Gazebo for the first time, ended in the survey: the node
failed with "cannot unpack non-iterable bool object" in `Mission._apply_decision`, and
took no photo.

## Why

A way check, a depth scan before a decision, waited 5 s for its frames and timed out
("scan "way check 2" timed out, continuing"); PX4's status had been 2.7 s late just
before. The mission went on to the decision after it and asked for it. 0.1 s later
the scan ended: its down camera's frame came, converted with the pose at the request,
and the scan's callback told the mission `scan_done(True)`. That set the one answer the
mission keeps for the skill it waits on, and the decision took True for its answer.

A photo has had this guard since 2026-12-05 (`photo_pending`: a frame that comes after
its photo timed out is dropped); a scan's answer went straight to the mission.

## What changed

- `Mission.scan_pending(label)`, as `photo_pending`: whether the mission is waiting for
  that scan right now.
- `MissionNode._scan` answers the mission only while it waits for that scan. A scan
  that ends after its time is not an answer; what it saw is kept all the same.

## Evidence

- `run_task.log`: "scan "way check 2" timed out, continuing" at 1585.61, the decision
  asked at 1585.66, the scan's down frame converted at 1585.71, the failure right after.
- Unit tests: a scan is pending only while the mission waits for it, not once it has
  timed out and a decision waits; the node's answer to a scan that ended after its time
  is dropped, with a warning, and fails without the change.
- Gazebo, the owner's scene flown again (`log/eval_m2/20261209-220132`): no failure; its
  survey stopped on another problem (a way home refused near what was taken for a bare
  crown) and it landed.

## Lesson

Any answer that can come after its time must say what it answers. One slot for "the
current skill's answer" holds whatever arrives first: a late scan's bool, as well as the
decision's plan. The photo's guard was written for its own case; the scan, which
times out less often, had none.

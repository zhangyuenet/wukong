---
id: 2026-12-12-a-hold-nobody-took-over-landed-on-the-roof
date: 2026-12-12
kind: fix
topic: planning-on-a-changing-map
skills: []
conditions:
  data: simulation (Gazebo flights, the vehicle's true poses recorded alongside; the
    flights kept since 2026-11-23)
  platform: X500 quadcopter, a forward and a down-looking depth camera and a gimbal camera
    (class A+D), PX4 SITL, Gazebo
  sensor: the depth cameras' map, through the plan check; PX4's local position
  scene: the owner's house (private), neighbours close on both long sides
  phase: surveying, a hold for the safety pilot that nobody takes over
sources:
  commits: []
  runs: [log/eval_m2/20261212-165651/owner_home, log/eval_m2/20261212-212754/owner_home,
    log/eval_m2/20261212-213531/owner_home, log/eval_m2/20261212-214553/owner_home]
  cases: []
---

# A hold nobody took over landed on the roof

## What happened

In `log/eval_m2/20261212-165651` the drone flew to a survey station above the back of
the owner's house, 11.3 m up, and scanned there. The next decision found no way on and
no way home that passed the plan check: the 4.5 m margin of a bare crown seen in that
scan lay over the leg it had just come along. `Mission` held for the safety pilot. After
60 s with nobody taking over, it landed where it was: on the house's roof, 7.4 m up.

The score did not show it. The evaluator checked the photos, the distance to trees and
the lot, not where the flight ended; only the log said "landing here". Checked against
the 372 flights kept by then, 33 had ended more than 2 m (level) or 0.5 m (in height)
from where they took off:
- six after such a hold, five of them on the ground and one on that roof;
- 19 when the simulator stalled and PX4, with no position to brake to, landed where it was;
- four when PX4 took over;
- three back above the takeoff point, but landed 2.1 m to 3.0 m off.

## Why

Landing in place was the hold's last resort, written down as a gap to close before the
real drone (`docs/OBSTACLE_AVOIDANCE.md`, L5). Above a house, "where it is" is a roof.

The bare crown was not a tree. Its cells by the leg were a neighbour's roof edge, flat at
6.1 m, seen from the side; the rules that tell a roof from a crown are frozen (decision
18). That is why it held, and a separate problem. Whatever closes the way, the flight
layer already holds what it needs to leave: `Mission.flown`, the points it has flown
through in order, each leg between two of them flown straight.

## What changed

- After `handover_wait`, `Mission._back_out` flies back through the points flown, last
  to first, and lands at the takeoff point:
  - a loop the trail flew between two visits to one point is left out;
  - each leg faces the way it goes, so the forward camera looks along it;
  - it lands from the first point above the takeoff point for the rest of the way,
    because every height below it there was flown through, taking off and going up and
    down.
  The way back is not checked against the latest map, which is what refused it. Something
  moved into the way since cannot be guarded against. That risk is accepted, as it already
  was for a depth failure (L5).
- `sim/evaluate.py` reports NOT BACK when the true flight ends more than 2 m level or
  0.5 m in height from where it took off. Gazebo flights back down the open column end
  1.0 m to 1.5 m off: PX4's estimate drifts from the truth.
- `run_task --hold-at-decision N` (simulation only) holds at the N-th decision as if
  its plan had failed the check. Holds come by chance, and this path has to be flown.

## Evidence

- Unit tests (`test_mission.py`):
  - a hold that nobody takes over goes back through the points flown, a loop left out,
    each leg facing the way it goes, and lands at the takeoff point;
  - the hold for a test comes at the decision asked for;
  - the way back keeps to legs flown, including the owner's flight, which went down to
    2 m and up to 14.9 m above the takeoff point before going out.
- The 165651 flight's points, rebuilt from its log, give 7 legs and 38 m back. The way
  passes 6.8 m from the nearest tree and 2.6 m from the nearest building, as it did
  flying in.
- Flown three times in the owner's scene with the hold set, and no model asked (the
  hold is geometry). No margin was broken in any, and the true landing was:
  - `log/eval_m2/20261212-212754`: held at decision 12, at the back of the house, 11.4 m
    up; 8 legs and 55 m back; landed 0.03 m from the takeoff point;
  - `-213531`: held at decision 9, in front of the house; 3 legs and 17 m back; landed
    0.48 m from it;
  - `-214553`: held at decision 16, over the east wing's roof; 14 legs and 71 m back;
    landed 0.21 m from it.
- The evaluator, run again on the kept flights, reports NOT BACK for 165651 and not for
  the other flights of that day.
- Offline (`sim/mission_check.py`), all 15 scenes plan as on main.

## Lesson

A last resort of "stop and come down where you are" is not safe above a house. The drone
always knows one way that was free: the one it came by. Make the last resort use it, and
fly it on purpose, because it comes too rarely to be tested by chance. Make the scorer
look at the outcome that matters, where the flight ended, or a safety failure stays
hidden in a log.

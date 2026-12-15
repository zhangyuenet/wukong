---
id: 2026-12-14-a-leg-that-times-out-goes-back-the-way-it-came
date: 2026-12-14
kind: fix
topic: planning-on-a-changing-map
skills: []
conditions:
  data: simulation (Gazebo flights, the vehicle's true poses recorded alongside; the
    flights kept since 2026-11-21)
  platform: X500 quadcopter, a forward and a down-looking depth camera and a gimbal camera
    (class A+D), PX4 SITL, Gazebo
  sensor: PX4's local position; the true poses, to check the way back
  scene: row_middle (a public townhouse row); the owner's house (private)
  phase: a leg that does not get there in time
sources:
  commits: []
  runs: [log/eval_m2/20261121-224430/row_middle, log/eval_m2/20261214-191519/owner_home,
    log/eval_m2/20261214-191913/owner_home, log/eval_m2/20261214-192452/owner_home,
    log/eval_m2/20261214-193644/owner_home, log/eval_m2/20261214-194148/owner_home]
  cases: []
---

# A leg that times out goes back the way it came

## What happened

In `log/eval_m2/20261121-224430/row_middle`, an early townhouse flight, a level leg at
6.4 m from N 21.7 E 15.3 to N 15.2 E 17.3 cut across the north-east corner of the row's
east end unit. The drone stopped at N 19.3 E 15.9, 6.7 m up, and stayed there at 0.0 m/s
for nearly 30 s while its setpoint went on. The roof there rises at 30 degrees from 5.6 m at the
wall and is 6.6 m high: the drone was sitting on it. When the leg timed out, `Mission`
braked and asked PX4 to land. PX4 reported landed 3.5 s later, from 6.6 m, because it was
already down, on the roof.

It was the only leg timeout in the 418 flights kept by 2026-12-13. The planning that let
the leg cross the roof has long since changed (only space seen free is flown). The
handling of the timeout had not.

## Why

A timeout says only that the drone did not get where it was going, not why. It may be
pressed against something, facing a wind it cannot fly into, or under a controller that
does not follow. Landing where it is was the last resort, as it was for a hold until
2026-12-12. Above a house, where it stopped is a roof, and here it was on it.

The flight layer already holds a way out that does not depend on the cause:
`Mission.flown`, the points flown through, and `_back_out`, built for a hold nobody takes
over (episode `2026-12-12-a-hold-nobody-took-over-landed-on-the-roof`).

## What changed

- A leg that times out (`MissionConfig.leg_timeout`: 30 s over the leg at 3 m/s, plus its
  hover or decision) now holds where the drone is. The setpoint moves to the drone, so it
  stops pressing on. It waits `handover_wait` (60 s) for the safety pilot, then goes back
  the way it came and lands at the takeoff point.
- Held part way along a leg, more than the arrival tolerance from the last point flown,
  the way back first goes back along that leg. Held within the tolerance, it starts from
  that point, as a hold at a decision does.
- A leg of the way back that times out lands where it is. No other way is left, and
  holding again would only go back again.
- `run_task --time-out-at-leg N` (`TIMEOUT_AT=N ./scripts/eval_m2.sh`, simulation only)
  times out the N-th leg of 2 m or more once the drone is halfway along it. Many go-to
  legs only turn in place, so those are not counted.

Two things were found by flying, not by the unit tests:
- The first injection timed the leg out after half its time at full speed. The drone
  lags its setpoint, so in `20261214-191519` it had moved less than 0.5 m along a 3 m leg
  when the leg timed out. The halfway case, which needs the extra leg back, was never
  flown.
- In that flight the first leg back was a vertical one, and its facing was worked out
  from the 0.1 m between the hold and the point flown. That gives an arbitrary turn. A
  hold within the tolerance now starts the way back from the point itself.

## Evidence

- Unit tests (`test_mission.py`):
  - stuck halfway along a leg, the drone holds there, not at the leg's end, for
    `handover_wait`; it goes back along the leg, then home, facing the way it goes, and
    lands at the takeoff point;
  - a leg of the way back that times out lands where it is, after a single hold;
  - the test injection fires halfway along, and a turn in place does not count as a leg;
  - held within the tolerance, the way back goes straight down first, facing kept.

  The first three fail on the old code; the fourth fails without the facing fix.
- In Gazebo, the owner's house was flown with no model asked: the hold and the way back
  are geometry. With the final code:
  - `20261214-192452`: leg 35 timed out at 12.9 m, 4.3 m along an 8 m leg, after the
    lower north-east gutter's photos. Stopping from flying speed, the drone went 1.6 m
    further along the leg and was back on the hold point within 3 s. It held 60 s, then
    flew 21 legs and 97 m back in 69 s.
  - `20261214-193644`: leg 8 timed out above the south-east wing's roof, 11.2 m up; 8 legs
    and 46 m back.
  - `20261214-194148`: leg 20 timed out above the south-east wing's roof, 14.1 m up; 17
    legs and 82 m back.

  The true way back stayed within 0.64 m, 0.70 m and 0.79 m of the true way in. The
  drone landed 0.07 m, 0.02 m and 0.35 m from the takeoff point. The evaluator found no
  margin broken and nothing off the lot, and each flight ended back where it took off.
- With the first injection: `20261214-191519` (leg 5, held near its start; 3 legs and
  11 m back; landed 0.44 m from the takeoff point) and `20261214-191913` (leg 20, above
  the takeoff column; nothing to fly back; landed 0.07 m from it).

## Lesson

When a robot cannot get where it is going, the place it stopped is the least known place
on its route: it may be resting on whatever stopped it. Leave by the way known to be
free, the one it came by, whatever the cause. To test that path, put the fault where the
case lies (halfway along a leg), not where it is easiest to inject (at the start of one),
or the branch that matters is never flown.

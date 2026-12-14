---
id: 2026-12-14-a-paused-simulation-is-waited-out
date: 2026-12-14
kind: fix
topic: software-under-load
skills: []
conditions:
  data: simulation (Gazebo flights; the flights kept since 2026-11-23)
  platform: X500 quadcopter, a forward and a down-looking depth camera and a gimbal camera
    (class A+D), PX4 SITL in lockstep with Gazebo, ROS 2 Jazzy; all in one VMware
    virtual machine on an Apple Silicon laptop
  sensor: the mission node's vehicle state (PX4's status and local position over the
    DDS bridge)
  scene: the owner's house (private), neighbours close on both long sides
  phase: in flight (a leg, a photo waiting for its frame, a decision being made)
sources:
  commits: []
  runs: [log/eval_m2/20261213-180252/owner_home, log/eval_m2/20261214-143940/owner_home,
    log/eval_m2/20261214-145116/owner_home, log/eval_m2/20261214-150422/owner_home,
    log/eval_m2/20261214-151600/owner_home, log/eval_m2/20261214-152049/owner_home]
  cases: []
---

# A paused simulation is waited out

## What happened

In `log/eval_m2/20261213-180252` the drone was 11.3 m up beside the owner's house when
the virtual machine stalled. The node got no tick for 4.9 s; over its longest wait for a
position, 6.06 s, PX4's own time moved 0.02 s: PX4 and Gazebo had stopped too. When the
node ran again its vehicle state was 3.3 s old, more than the 1 s `contact_grace`, and
`Mission` landed where the drone was (`-> land (lost vehicle state)`). PX4 was heard
again 0.35 s later, still armed and in offboard, but the land command was already sent:
the drone came down on the house's roof, 6.6 m up.

It was not the first: of the 418 flights kept, 27 ended in `lost vehicle state`. The
silence lasted 1.0 s to 6.0 s, and in every one PX4 was heard again within a second of
the land command.

## Why

The 1 s was set for a node briefly late with PX4's messages. The 2026-12-06 episode
(the whole simulation paused) kept landing as the answer, because on a real drone a
stall of the onboard computer is as real. Followed through, though, the landing helps in
only one case. PX4 runs on its own processor and does not pause with the computer:

- If PX4 no longer hears the setpoints, its own offboard-loss failsafe acts after its
  timeout, whatever the node decides; a land command it does not hear changes nothing.
- If it hears them, it holds the last setpoint, and a node holding that setpoint while it
  waits does the same.

Only when the node hears nothing from PX4 while PX4 still hears the node does landing
change anything, and then hovering a while longer is no danger. In simulation the
silence was each time the whole machine pausing, PX4 with it. Nothing was wrong with
the flight, and landing ended it.

## What changed

`MissionConfig.lost_wait`, 30 s, twice the longest pause seen (13.8 s). With no fresh
vehicle state the mission keeps streaming the last setpoint, as before for 1 s. It flies
on when PX4 is heard again still armed and in offboard (`vehicle state back after ...
s`), and lands where it is only after 30 s. The wait is taken off the mission's clock:
the leg's limit, a photo's 5 s and a decision's 30 s do not count it. A photo asked
just before a pause would otherwise be asked again, and a long pause on a short leg
would time the leg out and land. PX4 out of offboard when heard again is left in
charge, as before. Messages that come but say PX4 has no valid position still land
after 1 s: without a position there is nothing to hover on.

Flying a pause longer than the wait showed one more thing. Gone to land while PX4 was
silent, the mission gave PX4 10 s to switch to landing from the first land command,
which PX4, paused, could not act on. Now the 10 s start again when PX4 is heard.

`PAUSE_AT="150 400" ./scripts/eval_m2.sh owner_home` pauses Gazebo, and PX4 in lockstep
with it, at those seconds after takeoff, `PAUSE_FOR` seconds each (default 15), so the
stall can be flown on purpose.

## Evidence

- Unit tests (`test_mission.py`): a 10 s silence on a leg whose limit is 20 s with 3 s
  of it flown before is waited out, and the flight ends at its last point; the setpoint
  does not move meanwhile; a photo asked 8 s before its frame comes is not asked again;
  past `lost_wait` the mission lands, and a PX4 paused 15 s lands once it runs again;
  PX4 heard again out of offboard is left in charge; no valid position still lands
  after 1 s. Without the clock shift the leg and the photo tests fail; with the old
  code all but the last two do.
- Gazebo, owner_home, two 15 s pauses a flight:
  - `20261214-143940`: the first pause came as a decision was being made. The decision
    finished during the pause and was applied when PX4 was heard again (`vehicle state
    back after 14.9 s`). The second came 2 s after a gimbal photo was asked; the photo
    was saved 1.3 s after the pause ended, not asked again. 22 of 28 sections right,
    back at the takeoff point.
  - `20261214-145116`: the first pause came on a leg, at 0.7 m/s; it flew on at once.
    The second came as the gimbal photo of a look was asked. 22 of 29 right, back at
    the takeoff point.
  - `20261214-150422`: a look's photo, then the start of a leg. 22 of 26 right, back at
    the takeoff point.
  - Each of the six pauses: `vehicle state back after 14.8` to `14.9 s`, PX4 still armed
    and in offboard, no photo asked again, no timeout. The sections wrong were wrong
    in earlier flights too, and all but one were not photographed at all; that one
    (`145116`, a short south-east gutter) 4.5 minutes after the last pause.
- Gazebo, one 40 s pause (`20261214-151600`): at 30 s the mission went to land and
  sent the land command every second; PX4, heard again at 40.4 s still in offboard,
  was given up on 0.1 s later (`PX4 did not start landing within 10 s`). Fixed as
  above, with a unit test that fails without it; flown again (`20261214-152049`), PX4
  was heard after 39.9 s, seen landing 0.5 s later, and landed and disarmed where it
  was.

## Lesson

A timeout that answers a failure should be checked against what else answers it. Here
PX4's own failsafe covers the computer going silent. The node's early landing covered
only a one-way loss, and in simulation it turned every pause of the machine into a
flight cut short.

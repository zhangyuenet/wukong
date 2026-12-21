---
id: 2026-12-20-a-full-battery-that-was-an-old-reading
date: 2026-12-20
kind: fix
topic: software-under-load
skills: [budget-on-a-reading-that-stops]
conditions:
  data: simulation (Gazebo Harmonic, PX4 SITL)
  platform: simulated x500, PX4's simulated battery set to last 1500 s of flight
  sensor: the charge PX4 reports (battery_status), over the uXRCE-DDS bridge
  scene: basic
  phase: the whole flight, takeoff to landing
sources:
  commits: []
  runs: [log/eval_m2/20261220-154220, log/eval_m2/20261220-175306]
  cases: []
---

# A full battery that was an old reading

## What happened

The drone was given a battery budget: before each leg the charge must cover the way
home, a wait, the landing and a reserve. To test it, the simulated battery was made to
last 1500 s, and at a chosen moment to fall fast until the drone turned for home. In one
flight of six the drone never turned: it flew the whole job, and its log read
`battery=100%` from takeoff to landing.

## Why

PX4 SITL's timer-driven modules at times stop, the battery simulator among them (known
since November as `Preflight Fail: Battery unhealthy`). PX4 armed all the same. The
mission kept the last charge it had heard, with no note of when: a value of 100% that
was eight minutes old looked the same as one heard a moment ago, and the budget, asked
on every step, was satisfied on every step.

The position, the vehicle's status and the gimbal's angle each carry an age in the same
file (`px4_link.py`). The battery was new today and was written without one.

## What changed

The charge is kept with the time it was heard. One older than 5 s is unknown (PX4's own
limit for calling the battery unhealthy). A flight that has heard the charge and then
hears none for 30 s goes home the way it came, saying so. With no reading from the
start, the budget does nothing and PX4's own low-battery action is what is left.

## Evidence

- `log/eval_m2/20261220-154220`: `battery=100%` in all 242 status lines of the flight;
  the fast drain, set twice by parameter, changed nothing.
- `log/eval_m2/20261220-175306`, after the change, when the simulator stopped again
  before takeoff: `no battery reading for 30 s (the last one 100%)`, back and landed at
  the takeoff point within a minute.
- Twice in 22 flights that day; in each, the simulator's log had `Battery unhealthy`
  before takeoff.

## Lesson

Every reading a decision rests on needs its age beside it, from the first line that
uses it: the check that reads a number is satisfied by an old number as by a new one.
And a test that injects a fault must first show that the fault took: here only the
flight that ended as if nothing were wrong gave it away.

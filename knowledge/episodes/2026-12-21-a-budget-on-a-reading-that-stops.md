---
id: 2026-12-21-a-budget-on-a-reading-that-stops
date: 2026-12-21
kind: fix
topic: readings-that-stop
skills: [budget-on-a-reading-that-stops]
conditions:
  data: simulation (Gazebo Harmonic, PX4 SITL) and a fake vehicle in unit tests
  platform: simulated x500; the charge PX4 reports once a second, repeated by the link for 5 s
  sensor: the battery's remaining charge (battery_status), over the uXRCE-DDS bridge
  scene: basic
  phase: the whole flight, from before arming to landing
sources:
  commits: []
  runs: [log/eval_battery/20261221-151417, log/eval_battery/20261221-154027,
         log/eval_m2/20261221-152359, log/eval_m2/20261221-153121]
  cases: []
---

# A budget on a reading that stops

## What happened

The drone keeps a battery budget: the charge left must cover the way home, a wait, the
landing and a reserve of 15%. The day before, a reading that had stopped was found to
satisfy that budget for a whole flight
([a full battery that was an old reading](2026-12-20-a-full-battery-that-was-an-old-reading.md)),
and the rule became: no reading for 30 s, go home. Thirty seconds on a battery that
lasts 90 s is a third of it, so the next step was to go on budgeting meanwhile, on the
charge reckoned from the last reading and the rate measured.

That step took three review rounds, each with a finding that was right, and was then
stopped and designed again:

1. The link repeats the last sample for 5 s. Taken as new on every step, it started
   the reckoning 5 s late and thinned the rate.
2. With each sample given its own time, that time was on the link's clock, and the
   reckoning on the mission's, which leaves out its waits for the autopilot. After a
   10 s wait the reckoning stood still for 10 s and "30 s" took 40.
3. A sample from before arming was the last one there was; only new samples started
   the flight's account, so that flight had none and nothing was ever asked.
4. To keep a pause of the whole simulation from thinning the rate, the waits were
   taken off the times the rate was measured between. A sample received during a wait
   then fell back onto the first one, and a rate of 0.5% a second already learnt was
   replaced by the default, a ninth of it: the budget stood at 92% with 83% left.

## Why

Each fix was correct for its finding and added one more time to the battery: the time
a sample was read, the time it was taken, a second clock, whether the drone was armed
at the sample's time, where the account starts, the waits taken off. Five notions of
time, and every finding sat where two of them met.

Underneath, three questions were answered by one piece of state: what the last valid
sample is and when it came; whether the charge left covers the way home; and how long
without a sample ends the job. A change to how time was counted for one of them moved
the other two.

The fourth finding came from handling something only the simulator does (it pauses
whole) inside the safety arithmetic.

## What changed

The three questions were taken apart, sharing one clock and nothing else.

- **The sample**: the last charge the link received and when, on the link's clock,
  each sample taken once. A sample is the reading for 5 s.
- **The rate**: measured between samples received in flight, 20 s or more apart; the
  highest measured is kept and no later sample lowers it.
- **The clock**: the link's. No time is ever taken off it. The simulator's pause is not
  handled: the reckoning is then on the low side, which is the safe one.
- **What is done**, by how much is known:

| The reading | What the drone does |
|---|---|
| none before takeoff | does not take off |
| there | budgeted on it |
| none for 5 s, and no rate measured in this flight yet | home at once |
| none for 5 s, with a rate measured | budgeted on the charge reckoned from the last sample |
| none for 30 s | home, whatever the reckoning says |
| back, once the drone has turned for home | home |

The third row replaces a guess. Before a rate is measured the only rate there is is a
default, and a battery of 90 s spends ten times a default of 15 min: reckoned on at
that for the 30 s of the row below, the charge is kept 30% too high.

Giving up the reckoning altogether (home 5 s after the last sample, always) was
weighed. It is simpler, costs the jobs a short dropout would have let finish, and does
not remove the question of a sample's age: in the 5 s a repeated sample is still used,
which on a battery of 200 s is 2.5% of a charge.

## Evidence

- 3000 random flights on a fake vehicle (plans, drains of 90 to 700 s, speeds, a leg
  timed out, the reading lost for good or for a while from as early as arming, no
  vehicle state for 2 to 12 s): all down at the takeoff point, none with less than 15%
  (the lowest 24.7%), the charge the budget was kept on never above the true one. 479
  went home for a reading lost before a rate was measured.
- The same with the drain changing every 8 to 25 s between half its rate and all of
  it, and samples off by up to 0.5% of a charge: 2000 flights, none under 15%.
- What "never lowered" costs: of 2000 flights 464 flew their plan out on a steady
  drain, 458 with samples off by up to 0.5%, 456 by up to 1%.
- In Gazebo, on a battery routes set of eight cases and two whole inspections with a
  small battery: the reading stopped by the test in a long hover, the drone turned on
  the charge reckoned 16 s after the last sample and landed with 33.8%; stopped on the
  first leg, it turned 4.9 s later for having no rate; never there, it was not armed.
  In one flight PX4's simulated battery stopped by itself just after arming: the drone
  came down from its takeoff, for the same reason.
- The version before, on the same 3000: 12 came down under 15% and 26 had no account
  at all, before its second round of fixes; none after, with the fourth finding still
  in it.

## Lesson

When the second fix to a piece of safety logic adds a second notion of the same thing
(another clock, another "since when"), stop and ask which separate questions that state
is answering; give each its own state, and let them share one clock that nothing is ever
subtracted from. And decide by what is known: a quantity reckoned from a rate is worth
what the rate is worth, so where no rate has been measured the answer is the safe
action, not a default rate.

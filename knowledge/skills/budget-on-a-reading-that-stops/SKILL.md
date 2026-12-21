---
name: budget-on-a-reading-that-stops
description: >-
  Keep a safety budget (battery charge, fuel, any quantity that is spent at a rate) on a
  reading that can go old or stop arriving: what to budget on between samples and after
  the last one, when a quantity reckoned from a rate may be trusted, and when the missing
  reading itself must end the job. Use when a robot decides to go on or go home from a
  telemetry value that comes through a link that repeats, delays or drops it; and when
  writing the tests of such logic.
license: Apache-2.0
metadata:
  version: "0.1"
  evidence: E1
  status: draft
  implementation: src/wukong_flight/wukong_flight/battery.py (ask)
  episodes: 2026-12-20-a-full-battery-that-was-an-old-reading, 2026-12-21-a-budget-on-a-reading-that-stops, 2026-12-21-a-check-that-asked-the-code-under-test
---

# A budget on a reading that stops

## What it answers

A robot spends something at a rate (a battery's charge) and budgets on a reading of
what is left: is there enough to finish this step and still get home? The reading comes
through a link, as samples. At any moment, from the samples received so far:

- the quantity to budget on now, and
- what that number is: a **reading**, a quantity **reckoned** from the last sample, or
  **stop**, nothing to go on (do not start; if under way, go home).

It does not answer:
- what the way home costs, or whether the budget is met: that is the caller's
  comparison, with its own reserve;
- what "go home" is, or whether a robot that has turned for home may turn again when
  the reading is back (wukong's does not);
- a reading that is wrong while it arrives (a sensor stuck at a value that keeps being
  sent with new times): this skill sees samples and their times, nothing else;
- a rate that rises after the reading has stopped: nothing received can show it. The
  time limit on reckoning bounds what it can cost.

## Inputs and assumptions

- Samples: the quantity (here 0 to 1 of a full charge) and **the time the link received
  it**, on one clock. If the link only gives "the last value", give it the time too
  before using this skill; without it the method cannot work (see Pitfalls).
- The link may repeat its last sample on every read, for some seconds, and then give
  none.
- For each sample, whether the quantity was being spent as in the job (flying), so that
  a rate may be measured from it. Samples from before the job began count as samples,
  not towards the rate.
- The quantity only falls, at a rate that changes slowly against the measuring time.
- One clock for everything given: the sample times and "now". It must keep running
  whenever the quantity is being spent.

## Method

Keep three things, and let them share the clock and nothing else.

1. **The sample.** The last quantity received and when. Take each sample once, by the
   time it was received: a repeated sample is not a new one.
2. **The rate.** Between samples received in the job that lie at least `measure` apart:
   the higher of the rate since the first of them and the rate over a recent `window`.
   Keep the **highest rate measured so far**; no later sample lowers it. Until two
   samples lie `measure` apart there is no rate, only a default. (With the highest
   kept, the rate since the first sample adds nothing once the job is older than the
   window; wukong has both, and no case here can tell.)
3. **The answer**, from the age of the last sample (now less its time):

| The last sample is | A rate has been measured | Answer |
|---|---|---|
| no older than `fresh` | either | reading |
| older than `fresh`, no older than `silent` | yes | reckoned |
| older than `fresh` | no | stop |
| older than `silent`, or there never was one | either | stop |

The quantity to budget on is always the same expression, a reading or reckoned:
the last sample less its age times the highest rate measured (the default where none
was). A second after a sample and twenty seconds after the last one there will be, the
budget is asked the same way, so a reading that stops changes nothing at that moment.

Why this way and not the obvious ones:
- *Hold the last value.* It satisfies every check for ever (the first episode: a whole
  flight on "100%").
- *Stop as soon as the reading is old.* Simple, and it gives up every job a short
  dropout would have let finish. It also does not remove the question of age: while a
  repeated sample still counts as the reading, the true quantity is already lower.
- *Reckon at a default rate.* A default is a guess: a battery that lasts 90 s spends
  ten times a default of 15 minutes. Without a measured rate the honest answer is stop.
- *Reckon without a limit.* A reckoning cannot see a rate that rose. After `silent`, stop.

Never take time off the clock for one of the three (a pause, a wait for another
system) and not for the others. Never handle something only a simulator does inside
this arithmetic.

## Setting the parameters

| Parameter | wukong | How to set it |
|---|---|---|
| `fresh` | 5 s | A few sample periods; no shorter than the link repeats a sample for. PX4 calls a battery unhealthy 5 s after its last status. |
| `measure` | 20 s | Long enough that the reading's resolution and noise are small against what is spent in it. In 20 s a battery of 15 min spends 2.2% of its charge, so samples off by 1% put the rate off by nearly the rate itself; one of 3 min spends 11%. Lengthen it for slow drains. |
| `window` | 60 s | Short enough to follow a change in how the robot works (climbing, hovering). |
| `silent` | 30 s | What a rate double the one measured would cost in that time must fit in the caller's margin. |
| `default_rate` | a full charge in 15 min | Only used for the seconds between samples before a rate is measured. Never for reckoning. |

The caller's reserve and margin are not this skill's. wukong lands with 15% or more and
keeps 3% for what the estimate leaves out.

## Pitfalls

- **A value without its age.** The check that reads a number is satisfied by an old
  number as by a new one (2026-12-20-a-full-battery-that-was-an-old-reading). Defence:
  no value enters the method without the time it was received.
- **A repeated sample taken as new.** The link's last value, read on every step, looks
  like a sample a step old: the reckoning starts late and the rate is thinned. Defence:
  the sample's own time; one sample, one entry.
- **Two clocks.** Sample times on the link's clock, "now" on a clock that leaves out
  waits: the reckoning stood still for as long as the wait, and 30 s took 40
  (2026-12-21-a-budget-on-a-reading-that-stops). Defence: one clock, nothing subtracted.
- **A rate lost to bookkeeping.** With waits taken off the times a rate was measured
  between, a sample received during a wait fell back onto the first one, and a rate of
  0.5% a second became the default (same episode). Defence: the highest rate is kept.
- **The sample from before the job.** Counted only as "new samples in the job", a
  reading that stopped just before the job began left nothing that asked about it.
  Defence: the answer rests on the age of the last sample, whenever it was received.
- **A test that asks the code whether to check it.** See "Evaluate your own
  implementation".

## Evidence

E1, simulation only.

- 20 cases, generated worlds (a drain that is steady or changes once, a link that
  samples every 0.5 to 2 s and repeats for 5 s, losses, gaps): 15 `dev`, 5 `heldout`
  with other batteries, sample periods and timings. wukong's implementation passes
  20/20. The held-out worlds come from the same model and the same author as the
  others: they are not independent evidence, and E2 is not claimed.
- Four implementations that must fail each pass 1 of 20 (the case with no sample at
  all): the last value held, always stop, a sample as old as its last reading, the
  default rate.
- Ten defects put into wukong's implementation one at a time, one for each statement
  of the Method: nine fail between 1 and 19 cases (the default rate only 15, the
  highest rate not kept 2, nothing until a rate is measured 19, no stop without a rate
  4, samples from before the job counted towards the rate 13, no recent window 1, no
  limit on reckoning 11, half the measuring time 3, half a sample's age 5). The tenth,
  no rate since the first sample, fails none: see the Method.
- In wukong's own tests, behind the same class: 3000 random flights with the reading
  lost for good or for a while, none landed under 15% (the lowest 24.7%) and the charge
  budgeted on was never above the true one; 2000 more with the drain changing between
  half its rate and all of it and samples off by 0.5%, none under 15%. Keeping the
  highest rate cost 8 of 464 completed flights at 1% noise.
- In Gazebo with PX4 SITL: the reading stopped in a hover (turned on the reckoned
  charge 16 s after the last sample, landed with 33.8%), on the first leg (turned 4.9 s
  later, no rate), and never there (not armed).
- No blind test yet.

## Not validated

- A real battery: voltage sag under load, a fuel gauge that corrects itself in steps, a
  reading that rises. Only a steady or stepwise-changing drain was simulated.
- Noise in the cases here (wukong's own random tests have 0.5% and 1%).
- A drain that rises and is lost before the window has passed in it: the recent rate
  is then a mix of the two, and too low.
- A link that delivers samples late or out of order.
- Quantities other than a battery's charge.
- A rate that rises after the reading stopped.

## Reference implementation

[`src/wukong_flight/wukong_flight/battery.py`](../../../src/wukong_flight/wukong_flight/battery.py),
class `ChargeReading`: `take`, `ask`. The mission that uses it
(`mission.py`, `_battery_short`, `_battery_lost`) adds the budget, and the rules that
a drone on its way home is not turned again and does not take off on `stop`.

## Evaluate your own implementation

```
python3 scripts/evaluate.py --impl my_module:make
```

`make(params)` returns an object with `take(at, charge, flying)` and
`ask(now) -> (charge, what)`; the header of `scripts/evaluate.py` gives the details and
what a case must hold on every step.

If you write your own tests as well, three things the evaluation does, each learnt
from a test that passed 3000 random flights with the defect in
(2026-12-21-a-check-that-asked-the-code-under-test):

- the truth, and the decision whether a step is checked, come from what the test gave
  and from its simulated world, never from the state of the code under test;
- count the steps that were checked and assert the count;
- put a known defect back and see the test fail.

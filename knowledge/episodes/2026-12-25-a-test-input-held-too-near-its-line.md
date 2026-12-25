---
id: 2026-12-25-a-test-input-held-too-near-its-line
date: 2026-12-25
kind: fix
topic: testing-safety-logic
skills: []
conditions:
  data: simulation
  platform: a quadrotor (PX4 SITL in Gazebo), its simulated battery's drain set by a parameter in flight
  sensor: the battery's remaining charge, once a second
  scene: open space
  phase: a hover before the last leg home
sources:
  commits: [22e8bd2]
  runs: [log/eval_battery/20261225-011900/home, log/eval_battery/20261225-014735/home]
  cases: []
---

# A test input held too near its line

## What happened

A flight test has to make a drone reach its battery budget's line on one given leg. So
the test steers the simulated drain: fast until the charge is 1.5% of a full one above the
line, then almost none until that leg begins. In Gazebo the charge went on falling through
the line, and the drone turned for home in the hover before that leg. It did what its rule says; the test
failed by its own input. Offline the same steering had always passed.

## Why

Two things moved while the test believed it was holding still.

- The simulated battery takes up a change of its drain over about two seconds. It lost
  0.45% more after it was told to hold.
- The line is reckoned from the drain measured over the last minute. A slow stretch was just
  leaving that minute, so the line rose by up to 0.8% a second.

The offline test changed the drain at once, or 1 s late as a whole.

## What changed

The last 4.5% above the line are approached at a quarter of the speed. The offline test
flies each case on a battery with the measured lag, at ten different times of the sample
within the second. The rule under test and the scorer were left alone.

## Evidence

- Offline with the lag: the old steering failed 35 of 40 flights of this case, and none of
  the other four cases. The new one passed 400 of 400 in each of the five.
- In Gazebo the case passed twice in a row (20261225-014735 and -021338).

## Lesson

A test that steers its input close to a threshold is a control loop, and needs the lag of
what it steers and the movement of the threshold in its offline model. When such a test
fails, first ask which side was wrong, the input or the rule; mend the input without
touching the rule or the score.

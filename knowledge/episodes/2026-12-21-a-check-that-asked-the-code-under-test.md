---
id: 2026-12-21-a-check-that-asked-the-code-under-test
date: 2026-12-21
kind: fix
topic: testing-safety-logic
skills: [budget-on-a-reading-that-stops]
conditions:
  data: a fake vehicle in unit tests
  platform: the mission state machine alone, stepped at 20 Hz against a vehicle that chases setpoints
  sensor: the battery's remaining charge, given as the link gives it
  scene: random plans on a 10 m grid
  phase: the whole flight
sources:
  commits: []
  runs: []
  cases: []
---

# A check that asked the code under test

## What happened

A random test flew 3000 plans and, on every step, compared the charge the battery
budget was kept on with the true charge: never more than 0.2% above it. All 3000
passed. A reviewer then gave one case in which the budget stood at 92% with 83% left
([a budget on a reading that stops](2026-12-21-a-budget-on-a-reading-that-stops.md),
the fourth finding).

Run by hand, the test's own worst difference for that case was 0%.

## Why

The comparison only made sense once the flight had measured a rate, so the test
asked first whether it had: by reading the mission's own record of its samples. The
defect was that this record went wrong (a sample fell back onto the first one, and
the rate learnt was lost). With the record wrong, the test's question came back "no
rate yet", and the step was not compared. The fault switched off the check for that
fault.

Nothing counted how many steps had been compared, so a check that ran on fewer steps
looked the same as one that ran on all of them.

## What changed

- The test decides when to compare from its own account of what it gave the mission
  (the times of the samples it handed over in flight), never from the mission's state.
  The mission is asked only for its outputs: the charge it budgets on, and whether it
  has turned for home.
- It counts the flights that had compared steps, and those with compared steps flown
  with no reading, and asserts both counts. A check that stops running fails the test.
- Before the change was called done, five past defects were put back one at a time
  (the four of the review rounds, and reckoning at the default rate only). Each must
  fail the suite.

## Evidence

- With the old condition, the reviewer's case: budget 91.97%, true 83.02%, difference
  recorded by the test 0%.
- With the new one, the five defects put back, 1000 random flights each: the charge
  kept above the true one in 328, 97, 161 and 371 flights for four of them (by up to
  17%), and 3 flights down under 15% (the lowest below empty) for the fifth, which
  removes the turn for home; the suite fails for each (4 to 8 tests).
- The suite's random test as committed: 300 flights, 126 with compared steps, 36 of
  them with compared steps and no reading.

## Lesson

A test of safety logic must take its truth, and its decision whether to check, from
what it put in and from the simulated world, never from the state of the code it tests:
otherwise the defect it is there for can turn it off. Count what was checked and
assert the count; and before trusting the test, put a known defect back and see it
fail.

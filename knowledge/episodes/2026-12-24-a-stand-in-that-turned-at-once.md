---
id: 2026-12-24-a-stand-in-that-turned-at-once
date: 2026-12-24
kind: fix
topic: testing-safety-logic
skills: []
conditions:
  data: simulation, and a fake vehicle in unit tests
  platform: a quadrotor that hovers at 83% of its thrust (PX4 SITL in Gazebo), the mission stepped at 20 Hz
  sensor: the battery's remaining charge
  scene: a house of one storey, and random plans of short legs
  phase: a stop amid a turn for home, and the way home
sources:
  commits: [a2dee08, d48312d, 6747c81]
  runs: [log/eval_m2/20261224-031402/basic, log/eval_m2/20261224-032228/basic, log/eval_m2/20261224-040312/basic]
  cases: []
---

# A stand-in that turned at once

## What happened

The logic that brings a drone home on a falling battery passed every unit test, a
thousand random flights among them. Two things then came out that no test could have shown.

- In Gazebo the drone was told to stop just after it had been told to turn about. It
  sank by about 1.5 m as it stopped, to 1.3 m and 1.6 m from a roof it had to keep 2 m from.
- A reviewer asked what a turn costs on the way home. Budgeted by its length alone, a way
  home of 13 legs of about 1 m that each turn about took 61.7 s where 47 s were budgeted.

## Why

The vehicle in the unit tests flew at 20 m/s and took any heading at once. For it a turn
costs neither time nor lift. The simulated drone, told to turn by 180 degrees, spun at 97 to
123 degrees a second with its motors at their limit; the torque came out of the lift. At a
safer rate a turn takes 4 s, longer than most of those legs.

Holding the heading at the stop was not enough: the next flight, whose turn for home was
still sent at once, came to 1.5 m from the roof.

The scorer had passed the two flights as well: it asked for 1 m from a house where the
design asks for 2.

## What changed

- The heading sent changes by 45 degrees a second at most in every phase, and a stop
  holds the last heading sent.
- The time budgeted for a leg is the longest of its length, its descent and its turn, and 2 s.
- The unit tests got a second vehicle, as slow as the simulated one or slower in speed,
  climb, descent, turn and landing. The budget's tests fly on it.
- The scorer asks for the design's distance, and fails the two flights.

## Evidence

- Of 55 plans of short legs, each on the smallest battery that still flew the case, 7 came
  down with 13.3 to 14.9% of a charge with the turns limited and not budgeted, against the
  15% to be kept. With the turns budgeted the least was 21.7%.
- In Gazebo two flights that drop the charge amid the turnabout, 20261224-200710 and
  -204013, turned at 44 and 46 degrees a second and came no nearer than 2.5 m and 2.4 m to
  the house.

## Lesson

A stand-in vehicle that does at once what it is told proves the order of decisions, not
that there is time or thrust for them. For every quantity a safety budget counts, test on
a stand-in at least as slow as the real thing, and ask of each command what it costs the
vehicle: time, height, or the margin of its motors.

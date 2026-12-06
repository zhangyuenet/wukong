---
id: 2026-11-30-ground-raised-takeoff
date: 2026-11-30
kind: validation
topic: ground-height
skills: [ground-height-from-histogram]
conditions:
  data: simulation (Gazebo runs), heights shifted by -0.8 m afterwards
  platform: X500 quadcopter
  sensor: forward-looking depth camera, level, 640x480, 73 deg horizontal field of view, 10 m depth range, every 4th pixel
  scene: basic (single-storey detached house), on the low ring at 4.5 m
  phase: survey, first scans that see the ground
sources:
  commits: []
  runs: [log/eval_m2/20261129-214334/basic]
  cases: [10m-basic-low-ring-raised-takeoff]
---

# The ground missed when the takeoff spot is above it

## What happened

All ground in the Gazebo scenes is at the takeoff level. An estimator that always
answers "the takeoff level" therefore passed all five cases of the skill. The cases
could not tell a method from a guess.

To fix the cases, each one was also used with every height lowered by 0.8 m. This is
the drone taking off from a deck or porch 0.8 m above the yard. wukong's `ground_height`
passed four of the five derived cases. It missed the ground in
`10m-basic-low-ring-raised-takeoff`, although 1848 points lie on it.

## Why

The rule looks at the window of ±1.5 m around the takeoff level. Lowering everything by
0.8 m moves the window 0.8 m up the walls, so it holds many more wall points. The mean of
the non-empty bins rises, and the ground's bin is no longer 4 times the mean. At a 10 m
range, with the ground seen only from the low ring, the ground bin's lead over the walls
was small to begin with.

In flight, wukong would then fall back to the takeoff level and be 0.8 m off.

## What changed

- The case is kept, marked as a known failure of wukong's implementation.
- `scripts/check.sh` reports it and does not fail on it.
- The ground rule itself is unchanged. A change to flight behaviour must also be flown
  in simulation (CONVENTIONS.md section 7), so it waits for the development work.

The blind test of the same day gives candidate fixes. Both agents passed all ten
cases, including this one:
- The agent given SKILL.md replaced the 4× test with geometric checks: is the ground at
  that height visible from the scan's pose, and do the rays towards it return?
- The agent without it took the lowest flat layer of each scan.

## Evidence

| Implementation | Cases passed (of 10) |
|---|---|
| wukong `ground_height` | 9: fails this case only |
| rule before 09ee837 | 8 |
| always the takeoff level | 5 |
| never in view | 4 |
| blind-test agent with SKILL.md | 10 |
| blind-test agent without it | 10 |

## Lesson

When the truth of every evaluation case is the same value, a constant passes them all.
Check that a trivial answer fails some case before trusting a score. A threshold relative
to the other bins depends on where the window sits; anything that shifts the window
(another takeoff spot, a slope) changes what passes it.

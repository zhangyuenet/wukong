---
id: 2026-12-06-a-prior-pulled-towards-the-end-seen
date: 2026-12-06
kind: fix
topic: scan-alignment
skills: []
conditions:
  data: simulation, offline (sim/mission_check.py), a recorded flight replayed
  platform: class A+D (forward and down-looking depth cameras), ray-cast depth, no pose
    error
  sensor: the forward depth camera's scans; a site prior of heights on 0.5 m cells, the
    highest surface in each cell kept, as a lidar's surface keeps its highest return
  scene: close_neighbours, its gable end to the takeoff point, its far end hidden behind
    it at first
  phase: placing the site prior by the buildings measured, after discovery
sources:
  commits: []
  runs: [log/eval_m2/20261206-160703/tree_front_prior,
    log/eval_m2/20261206-171648/tree_front_prior,
    log/eval_m2/20261206-191729/tree_front_prior,
    log/eval_m2/20261206-160703/close_neighbours_prior,
    log/eval_m2/20261206-191729/close_neighbours_prior]
  cases: []
---

# A prior pulled towards the end of the house seen

## What happened

The first way of placing the site prior (wukong_mission/prior.py, `place`) compared it
with the survey's height map: 20 cm cells, each holding the highest point in it, binned
into the prior's 0.5 m cells by their centres. Given a prior with no error at all, it
placed it 0.25 m south after the first survey decisions, then 0.5 m south, and claimed
0.5 m. Given priors off by known amounts, it came out 0.3 to 0.55 m south of right; one
was outside the error it claimed.

## Why

Whole cells hold the highest surface in them, so where an outline falls decides a cell
by any amount. The house's south edge, its overhang, lay at 8.0 m north, which was also
a line of the prior's grid: the scene's coordinates are round numbers, and so was the
grid's origin. Twice over, the roof's height went into the prior's empty cell south of
the edge:
- the survey's cell from 7.83 to 8.03 m held points of the roof edge, and its centre,
  7.93 m, fell south of the line;
- binning the points themselves instead, the edge's points lay 0.1 mm south of it, a
  rounding error of the ray casting.
Some 25 cells along the gable end disagreed. Seen from both ends, such errors pull both
ways; at first only the south end was seen, the far end hidden behind the gable, so
nothing pulled the other way, and moving the prior half a metre south removed them.
Placed by heights measured from right above, the same prior came out where it was.

## What changed

- The points themselves are binned, once, into cells a quarter of a metre wide on the
  lattice of every shift tried, and each prior cell takes the highest of its four: both
  sides keep the highest surface in the same cells, and the first placement takes 0.2 to
  0.4 s, searching 2.5 m round.
- The simulated prior's grid lies 0.17 m north and 0.29 m east of round metres
  (sim/prior.py, `PHASE`), as a lidar tile's grid lies anywhere relative to a house.
- Over 80 placements of close_neighbours' prior shifted up to 2.3 m at random, from five
  points of the recorded flight, it was off by 0.12 m on average and 0.28 m at most, and
  never outside the error it claimed: the spread of the shifts scoring within 5 cm of
  the best, plus half a step's diagonal (the truth lies off the lattice), at least
  0.5 m; 0.51 m on average.
- Leaving the prior's edge cells out of the score was tried as well: the error it
  claimed rose to 0.93 m and the shift was no better. The edges are what places a prior
  along a roof's ridge.
- In Gazebo the heights fit worse, 0.3 to 0.6 m apart on average where offline 0.1 m.
  tree_front_prior's first placement, from the look round alone, by 32 m^2 of its
  buildings, was 0.58 m off and claimed 0.5 m, in both of its flights, and each later
  one could only narrow it, so it stayed. Now the shifts scoring within 20% of the
  best's score count as tied too, a step is added rather than half its diagonal, and
  each placement starts afresh from where the prior was given, with all the scans.
  Replayed from five Gazebo flights of the two prior scenes, none of 147 placements was
  further off than it claimed (0.88 m claimed on average); with 15% and half the
  diagonal, four were, by up to 5 cm.

## Evidence

- The exact prior, replayed to decisions 4, 7, 12 of the recorded flight, 20 cm cells:
  placed -0.25, -0.25, -0.5 m north. The cells disagreeing at no shift: 27 between 8 and
  9 m north, the measurement above the prior in all; at 0.5 m south, 2.
- The same with the points binned, the grid on round metres: at decision 12 a shift of
  0.5 m south scored 0.057 m, no shift 0.179 m, 25 cells disagreeing at 7.75 m north.
  With the grid's phase: no shift 0.051 m, 0.25 m south 0.064 m, 0.5 m south 0.118 m;
  placed at no shift.

## Lesson

When a map is lined up with measurements, bin both the same way into the same cells, and
do not let edges sit on the grid's lines in a test: a difference in how an outline is
drawn becomes a bias as soon as only one side of a thing has been seen, and early on,
only one side has.

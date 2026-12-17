---
id: 2026-12-16-a-margin-found-later-over-the-way-already-flown
date: 2026-12-16
kind: fix
topic: planning-on-a-changing-map
skills: []
conditions:
  data: simulation (Gazebo Harmonic); two kept flights replayed offline, decision by
    decision; the 15 public scenes offline
  platform: X500 quadcopter of class A+D (forward and down-looking depth cameras, gimbal
    camera), PX4 SITL
  sensor: stereo depth without noise, 10 m range; PX4's position from simulation
  scene: tree_corner, a house with a garage, a spruce at its corner and a neighbour 3.5 m
    off its west side
  phase: the survey from above, each plan ending with a checked way home
sources:
  commits: []
  runs: [log/eval_m2/20261215-215811/tree_corner, log/eval_m2/20261215-224453/tree_corner,
    log/eval_m2/20261216-201359/tree_corner, log/eval_m2/20261216-203147/tree_corner,
    log/eval_m2/20261216-204747/tree_corner, log/eval_m2/20261216-210249/tree_corner]
  cases: []
---

# A margin found later over the way already flown

## What happened

In two of three flights of tree_corner on 2026-12-15 the survey ended with no photo of a
gutter. At a survey step the plan check refused the plan: its way home, back along the
trail, "comes within 4.5 m of no-fly box bare crowns (seen)". No other way home was seen
free. The drone held for the pilot for 60 s, then flew home along that same trail, and
landed.

## Why

Replayed offline, both flights show what the "bare crowns" were: walls.

- In one, a strip of the neighbour's west wall and eave, 7 m long, seen from the side
  with none of the roof above it: 65 cells holding a point in an outline of 177.
- In the other, the house's own north wall and its garage's, top 6.2 m: 119 cells in 324.
- Under 40% of an outline's cells filled makes a crown bare, and a bare crown keeps
  1.5 m more than a tree's 3 m, for twigs too thin to see. The neighbour's strip had been
  an ordinary crown at 43% filled; one more piece seen further along it stretched the
  outline, and it turned bare at 37%, when the drone was on the house's far side.

The trail had been flown 3.4 m from the first and 1.9 m from the second, both allowed
when flown. The check held every leg, flown or not, to the margin of everything seen
since (decided 2026-11-30, when a house's corner seen late lay near a trail and another
way home was free).

Such pieces of wall are taken for bare crowns in most flights of this scene, also in
those that surveyed to the end: replayed, three earlier flights each had one (the
garage's north wall in two, its east wall and the neighbour's west wall in the third).
They ended a survey only when they lay beside the one way home. An earlier note,
that no flight before 2026-12-15 had seen such a crown, was wrong.

The rule that tells a bare crown is one of the hand-written rules frozen on 2026-12-04;
what it gets wrong goes to the model. But the model is asked only about pieces that
would lie on a neighbour the scans measured by its roof: not about the house's own
walls, and not about a neighbour's far wall when the roof above it was never measured.

## What changed

A leg along the path flown is held to what was seen since itself, not to its margin
(`check_plan`, `flown`). A margin stands for what may be there unseen: twigs past the
branches seen, a wall past its corner, an error of position. Where the drone has been,
nothing was. No leg, flown or not, may enter what was seen.

The task still prefers another way home, the planned one or a way round that rejoins the
trail, and asks the check with the margins kept (`margins_on_flown`) to find out whether
it needs one. Only with none does it keep to the trail.

Refusing the leg had not kept the drone off it: after the hold it flew that leg home
anyway. The refusal only ended the survey.

## Evidence

- Both failed flights replayed with the change: every decision the same, and at the last
  one the task now logs that the way home keeps to the trail flown, where it logged that
  the way home fails the check.
- The 15 public scenes offline: 15 of 15 OK, and the rule acts in none of them.
- Four Gazebo flights of tree_corner in a row surveyed to the end (27 to 30 stations) and
  photographed the gutters (25 to 27 of 28 to 31 reported segments right, no problem
  missed). In the first the rule acted: a leg of the trail within 3 m of something seen
  since, no other way seen free; before, that flight would have ended there. A fifth
  start, between them, was no flight: the simulation was not counted as started.
- None of the four passes: 1 to 4 survey stations skipped in each.

## Lesson

- A margin is a statement about what has not been seen. Check a leg against it only
  where the drone has not been; against the thing itself, everywhere.
- When a check refuses a plan, look at what the drone does instead. If the fallback flies
  the same leg, the refusal buys no safety and costs the mission.
- A rule with a threshold flips as the map grows: the same wall was a crown at 43% and a
  bare crown at 37%. What depends on such a rule must stand either answer.
- A note that something was "never seen before" needs the earlier flights replayed, not
  remembered.

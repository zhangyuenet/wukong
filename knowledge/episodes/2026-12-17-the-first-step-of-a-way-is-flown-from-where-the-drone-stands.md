---
id: 2026-12-17-the-first-step-of-a-way-is-flown-from-where-the-drone-stands
date: 2026-12-17
kind: fix
topic: planning-on-a-changing-map
skills: []
conditions:
  data: simulation (Gazebo Harmonic); one failed flight replayed offline, decision by
    decision; then the 130 kept flights of 2026-12-09 to 17 that can be replayed, each
    with the planner before and after; the 15 public scenes offline; three flights after
  platform: X500 quadcopter of class A+D (forward and down-looking depth cameras, gimbal
    camera), PX4 SITL
  sensor: stereo depth without noise, 10 m range; PX4's position from simulation
  scene: tree_corner, a two-storey house, a neighbour 3.5 m off its west side, a spruce in
    front of the gap between them; three more cases on tree_corner and the owner's house
  phase: flying from one photo's viewpoint to the next, beside a crown's 3 m margin
sources:
  commits: []
  runs: [log/eval_m2/20261217-105534/tree_corner, log/eval_m2/20261217-104011/tree_corner,
    log/eval_m2/20261215-154031/tree_corner, log/eval_m2/20261215-003140/owner_home,
    log/eval_m2/20261217-124128/tree_corner, log/eval_m2/20261217-125533/tree_corner,
    log/eval_m2/20261217-130915/tree_corner]
  cases: []
---

# The first step of a way is flown from where the drone stands

## What happened

On tree_corner in Gazebo (20261217-105534) nine gutter segments were reported "not
inspected: no safe path to its viewpoint". After the porch's photo the drone stood 5 cm
south of the edge of the spruce's margin. It stood in free air; the nine viewpoints were
free; the air to the east and the south was open. The planner found no way to any of them.

## Why

The planner searches a grid of 0.5 m cells, then shortens the way found and checks every
leg of it as it will be flown. The search took the start for the centre of the start's
cell and the goal for the centre of the goal's. The cell to the north-east was free and
so was its centre, and the cheapest way went by it. From where the drone stood, 5 cm from
the margin, the leg to that centre cut the margin's corner. The check of the legs threw
the whole way out, at every altitude tried, and the planner tried no other way round.

The search and the check disagreed about the first leg. A search may round a position to
a cell anywhere but at its two ends: there the drone is where it is.

## What changed

- `Planner._astar`: the step out of the start's cell is tested from the start itself, and
  the step into the goal's cell to the goal itself, with the same test as the legs flown.
  A first step that cuts a margin is not taken, and the search goes round.

## Evidence

- A unit test: 60 starts within 2 mm of a slanting, stepped margin. Before the change the
  search's first leg cut the margin for some of them; after, for none.
- 20261217-105534 replayed: 26 segments with a way to their viewpoint and none skipped
  for want of one, where it was 17 and 9.
- The 141 kept flights of 2026-12-09 to 17, replayed with the planner before and after
  (10 hold nothing to replay, 1 is in an older format: 130 replayed). A case counted is
  one where the planner found no way, the start and the goal were both free, and the
  search alone found a way at some altitude. Before: 12 cases in 4 flights. After: none.
  No flight has a failure to find a way after that it had not before.
  - 20261217-105534, tree_corner: 9 cases, the nine segments.
  - 20261217-104011, tree_corner: 1 case, a west gutter segment. It had been listed as a
    different problem, "a viewpoint with no safe path to it".
  - 20261215-154031, tree_corner: 1 case, a south gutter segment.
  - 20261215-003140, the owner's house: 1 case; another way was taken and no segment lost.
- The 15 public scenes offline: 15 of 15 OK, the same photos planned; two scenes fly 1 m
  further.
- Three flights of tree_corner after the change: 20261217-124128 (28 of 28, PASS),
  20261217-125533 (26 of 27, the spruce's shadow judged silt), 20261217-130915 (28 of 30,
  a southwest gutter reported that is none). Replayed, none of the three held a case with
  the planner before either: they show the change does no harm, and are not the evidence
  that it works. Every failure to find a way in them had its goal or its start inside a
  margin.

## Lesson

- Where a search rounds positions to a grid and a later check does not, the two must agree
  at the ends of the way. Test the first and the last step as they will be flown.
- A failure 5 cm wide comes rarely in flight and cannot be waited for. Replaying every
  kept flight with the old code and the new found it 12 times in 4 flights, and showed
  that a problem listed apart was the same one.
- Three flights without the failure prove nothing when the replay shows the case did not
  arise in them. Say which evidence carries the claim.

---
id: 2026-12-06-roofs-taken-for-crowns-closed-the-way-home
date: 2026-12-06
kind: fix
topic: telling-things-apart
skills: []
conditions:
  data: simulation, offline (sim/mission_check.py), recorded flights replayed
  platform: class A+D (forward and down-looking depth cameras), ray-cast depth, no pose
    error
  sensor: the depth scans and the frames in flight; a site prior placed by them
  scene: close_neighbours_prior, tree_front_prior (sim/prior.py)
  phase: surveying, the way home planned with every decision
sources:
  commits: []
  runs: []
  cases: []
---

# Roofs taken for crowns closed the way home

## What happened

With a site prior, two offline flights held for the pilot, their plans refused:
- close_neighbours_prior, at the house's back west corner, 10 m up: the way home along
  the west eave, flown on the way there, came within 3 m of "trees and the rest (seen)"
  at 8.3 m, 2.1 m from it at the nearest;
- tree_front_prior, at high ring station 10: the way home round the back came within
  4.5 m of "bare crowns (seen)" behind the garage.

Neither was a tree. The first was a piece of the house's own main roof near its back
end, seen from the side; the second, the garage's walls and back edge, seen from the
side and in part. The prior had moved the stations (its zones are kept clear of), and
the new routes ran into a trap the code has had since 2026-12-03
(OBSTACLE_AVOIDANCE.md, section 9: "the trail home within 4.5 m of a bare crown seen
since").

## Why

The rules that tell a roof from a crown are frozen (decision 18): a building is what
`heightmap.buildings` makes of roofs; whatever else is raised is a crown, filled out to
its outline and its top. A roof seen edge on or from below its eave, in pieces, is not
a roof to them. The piece at the house's back end was filled out to 8.3 m, a metre above
the roof under it; the garage's walls, lower than its roof, joined a bare crown and took
its 4.5 m. Both margins reached over the trail the drone had flown in on, and from
inside them every way home went nearer.

## What changed

Where the placed prior has a building, what the drone measured is that building and
keeps the buildings' margin, whatever the frozen rules made of it, when the prior and
the measurement agree (`prior.as_built`, `prior.whole_pieces`): a piece of it 90% or
more within the prior's error, but no more than half a metre, of one of its buildings,
none of its trees that near, and no more than 0.5 m above the prior's roof. Lower is the
building too, its walls and gutters; higher is not, a branch over a roof. Codex's review
(PR 20) found that cell by cell, without the half-metre bound, a tree missing from the
prior and standing by a wall, or in a 3 m gap between two buildings, would have taken
the buildings' margin: less caution than without a prior. As a piece it lies mostly off
the buildings, and stays a crown. It applies to the scans' zones
(`HouseTask._seen_zones`) and to what the frames in flight add (`_seen_in_flight`). This
narrows margins, which a prior alone may not do (decision 20): measured geometry agrees
with it here.

## Evidence

- close_neighbours_prior, the decision at (23.83, -4.52, 10.04), replayed: the drone in
  the margin of "trees and the rest (seen)", nearest cells (21.43, -2.2) at 8.28 m;
  the true roof there is at about 7.2 m.
- tree_front_prior, decision 20 replayed: "bare crowns (seen)" cells at north 19 to 20.2,
  east 10 to 12.2, 4.09 m high, where the prior has the garage's roof at 2.7 to 3.2 m;
  the height map there held its walls (1.6 to 2.1 m), ground under its eave, and nothing
  else. With the agreement: no bare crown left there, and the decision's plan passes the
  check.

## Lesson

A map made before takeoff can tell what a thing is where depth points cannot, without a
new hand-written rule: where it and the measurement agree, believe both. Where only one
of them says so, keep the larger margin.

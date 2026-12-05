---
id: 2026-12-02-photos-forgot-the-tree
date: 2026-12-02
kind: fix
topic: planning-on-a-changing-map
skills: []
conditions:
  data: simulation (Gazebo runs, their decisions replayed offline)
  platform: X500 quadcopter, PX4 SITL
  sensor: forward-looking depth camera, level, 10 m depth range, every 4th pixel; a 2 m
    margin kept from everything seen
  scene: tree_front (a two-storey detached house; a bare deciduous tree 9 m in front of
    the garage, its crown 3 to 12 m up and 5.2 m round, twigs down to 2 cm; a street light
    12 m in front, 6.5 m from the takeoff point); tree_corner (the same house, a spruce and
    a narrow conifer by the corner next to a neighbour 3.5 m away)
  phase: planning the photos and the way home after the survey
sources:
  commits: []
  runs: [log/eval_m2/20261201-231247/tree_front, log/eval_m2/20261202-002615/tree_front,
    log/eval_m2/20261202-103510, log/eval_m2/20261202-120732]
  cases: []
---

# The photos forgot the tree

## What happened

Two Gazebo flights of `tree_front` came 1.4 to 1.5 m from the bare tree's branches and
went under its crown: once on the way home, once on the legs between photos. The evaluator
measures with the true poses and every branch, and the tree margin is 3 m.

## Why

Replayed, the photo legs were planned 2.7 to 3.2 m from what the planner was given, but
0.4 to 0.8 m from branches the drone had seen. The photo plan took its obstacles from the
map it measures the eaves on, and that map holds only the scans that look at the house
(lined up with each other). The scans after takeoff, those looking ahead and those along
the way are left out of it, rightly for measuring. But they had seen most of the crown:
from the survey scans alone the crown reached 0.3 to 2.7 m from the trunk on its south
and west sides, from every scan about 5 m, as it is. The survey itself had planned on
every scan and kept clear.

The margin was 2 m for everything. The tree's twigs, 2 to 5 cm thick, are not seen by a
depth camera sampled every 4th pixel at 10 m: rays pass between them and the space counts
as free. Where the outer branches were seen, they were within about 0.2 m of the crown's
true reach, so a margin kept from what was seen does cover a bare crown, if it is big
enough.

## What changed

- The photo route is planned against every scan. Whether something hides a gutter is
  still judged on the survey's map: scans taken before the pose settled showed clean's
  east roof again 1.2 m beyond its eave, and counted as in the way of the view, they
  moved two viewpoints.
- Everything seen is two no-fly zones: the buildings, told by their roofs, keep 2 m; the
  rest (a crown, a pole, anything that cannot be told) keeps 3 m
  (`Limits.tree_margin`). A zone may carry a margin of its own, and the pre-flight check
  and the planner use it.
- A cell of a zone stands from the ground to the highest point seen in it, so under a
  branch seen is in the zone, with the margin round it.
- A crown is filled out to its convex outline, up to its top, as an upright cylinder
  would be (`heightmap.crowns`): a side of a bare crown can go unseen. Only what reaches
  2.5 m or more: a fence round a garden would otherwise fill the garden.
- A piece of roof of any size counts as a building: with the tree margin, one piece of
  two_storey's back roof not yet joined to the rest turned a ring station away. But
  then 2.5 m^2 of branches lying flat in the bare crown counted too, and kept 2 m: a
  piece of roof mostly within a crown's outline is now the crown's (a fix the same day).
- A bigger margin makes more of the flown trail too near what was seen later. The first
  Gazebo flight with these changes went down a slope 2.8 m from a street light's lamp,
  seen only later; its way home then failed the check, every plan with it was refused,
  and the drone landed where it was. The way home now goes round such a leg, to a later
  point of the trail or above the takeoff point, if class A may fly the way round
  (`HouseTask._rejoin`).

## Evidence

- Replayed photo plan of `20261202-002615/tree_front`: legs 2.7 to 3.2 m from the survey
  map's cells, 0.4 to 0.8 m from those of every scan, 4.4 m from the trunk (crown 5.2 m).
- Unit tests, each failing on the code before: a tree seen only by the scan after takeoff
  is kept 3 m from by the photo route; a crown against the house keeps 3 m where the
  wall keeps 2; a crown seen on two sides is filled between them, a fenced garden is not;
  the way home goes round a trail leg a lamp seen since puts within its margin.
- Offline (`mission_check.py`): the six house scenes at 10 and 18.5 m make the same
  photos and skips, distances within a metre. `tree_front` no longer comes within 3 m of
  the pole (thirteen legs at 2.8 to 3.0 m before); one high ring station still comes
  2.8 m from twigs on the far side of the tree, which the ring never saw.
- Gazebo at 10 m, final code (`20261202-120732`): `tree_front` never within 3 m of a
  branch or the pole and never under the crown, for the first time; `tree_corner` the
  same, 23 of 27 right.
- The cost: on `tree_front` the tree's zone (about 8 m round the trunk) and the pole's
  left no room for a survey station in front of the house. The south roof was seen only
  by the scans after takeoff, which do not measure eaves, and 10.5 m of the south gutter
  and the porch gutter were not found.

## Lesson

A map made for measuring leaves out scans on purpose: those taken on the way, from afar,
or before the pose settled. An obstacle map must not inherit that choice. Whatever any
scan saw is in the way, unless something shows it is not; plan every leg against all of
it, and keep the stricter map for measuring only. The two uses pull apart again in what
hides a gutter: there a ghost seen before the pose settled must not count, so line of
sight stays on the measuring map.

And a margin is kept from what has been seen, so with a short depth range part of it is
always kept late. Raising a margin turns more of the way already flown into a way that
fails the check; every fallback that reuses the trail needs a way round.

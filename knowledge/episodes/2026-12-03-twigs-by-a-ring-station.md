---
id: 2026-12-03-twigs-by-a-ring-station
date: 2026-12-03
kind: fix
topic: planning-on-a-changing-map
skills: []
conditions:
  data: simulation (Gazebo runs and their decisions replayed, offline raycast runs)
  platform: X500 quadcopter, PX4 SITL
  sensor: forward-looking depth camera, level, 73 deg wide, 10 m depth range, every 4th
    pixel; 2 m kept from buildings, 3 m from everything else seen, crowns filled to their
    outline; a move flown only where its 1.5 m swept cylinder was seen free
  scene: tree_front (a two-storey detached house; a bare deciduous tree 9 m in front of
    the garage, its crown 5 m round, twigs down to 2 cm; a street light 12 m in front);
    tree_corner (the same house; a spruce and a narrow conifer by the corner next to a
    neighbour 3.5 m away)
  phase: survey, the ring stations and the ways between them
sources:
  commits: []
  runs: [log/eval_m2/20261202-235457/tree_front, log/eval_m2/20261203-110350,
    log/eval_m2/20261203-113051]
  cases: []
---

# Twigs by a ring station

## What happened

In a Gazebo flight of `tree_front` (`20261202-235457`) the drone hovered 2.7 m from a
branch of the bare tree, at high ring station 11, inside the 3 m kept from trees.

## Why

The station lay 3.3 m from what had been seen of the crown, outside the margin, so it
stayed where the ring put it. The branches nearest it were twigs 2 cm thick, too thin
for the depth camera. In three other flights the same station came 3.3 to 3.6 m from
them. Only a station moved out of a margin kept 1.5 m more from a tree; one the ring put
at the edge of the margin by chance did not.

## What changed

A crown is bare when under 40% of its outline's cells hold a point
(`heightmap.bare_crowns`). Seen from above, a bare crown is lines across its outline:
`tree_front`'s held points in 22 to 27% of its outline's cells all through the flight,
`tree_corner`'s spruce in 87 to 94%, the conifer against its wall in 78 to 100%. While
surveying, a bare crown keeps 1.5 m more than the tree margin (`SurveyConfig.bare_clear`),
at stations and on the ways between them. The photos keep 3 m: they are planned against
every scan, once the crown has been seen from all round.

Tried and dropped: every station keeping 1.5 m more from whatever is not a building. On
`tree_corner` the station in front of the gap between the spruce and the neighbour moved
next to the station before it and was passed over. The high ring then skipped four
stations, and offline the south eave's west end went unphotographed again. A dense crown
is seen whole; its edge needs no allowance.

## Evidence

- Unit tests: eight branches across an outline are a bare crown, a cone of whorls is not.
  While surveying, a point 4 m from the bare crown's branch tip is refused and one 4 m
  from the dense crown is not. For the photos, the bare crown keeps 3 m.
- Replayed, `20261202-235457`'s station 11 moves 2 m west, 4.5 m from the twigs. The
  recorded house flights and every `tree_corner` flight make the same decisions. Offline,
  the six house scenes at both depth ranges and `tree_corner` fly exactly as before.
- In the four `tree_front` flights with the tree margin, replayed, the photo viewpoints
  and legs kept 4.9 m or more from the tree.
- Gazebo at 10 m with Claude judging (`20261203-110350`): `tree_front` passed for the
  first time, 25 of 25 right, nothing missed. The drone came no nearer than 4.4 m to the
  bare tree. Flown again (`20261203-113051`): 25 of 25 right, 4.7 m at the nearest, the
  garage's front gutter unexplained as before. `tree_corner` failed, but its decisions
  replay the same with the code before this change.

## Not fixed

Offline, `tree_front` flies south along the crown's east side with the crown to its right,
outside the camera's 73 degrees. That side of the crown is never seen. A way check on the
way to a station then comes 2.8 m from branches (2.5 m with this change, the ring a
little different). A move needs its 1.5 m swept cylinder seen free, but not the 3 m
round it. That is the next task.

## Lesson

An allowance for what a sensor misses belongs to the kind of thing it misses, not to the
kind of move. Twigs are missed on a bare crown wherever the drone is, at a station placed
by rule or by chance. A dense crown is seen as it is. Where the camera has never looked,
no allowance is enough: that needs looking, not a margin.

## Correction (2026-12-03)

The side of the crown under "Not fixed" had been seen. Flying south along it, the camera
faced along the crown's east side, and the frames taken in flight put its branches in
the voxel map, 2.4 m from the way check; the no-fly zones were made of the scans alone,
which faced the house there. So the last sentence of the lesson does not come from this
case: the camera had looked, and the plan did not use what it saw. What the voxel map
holds of a bare crown, and no zone holds, is now a no-fly zone too. See
[2026-12-03-seen-on-the-way](2026-12-03-seen-on-the-way.md).

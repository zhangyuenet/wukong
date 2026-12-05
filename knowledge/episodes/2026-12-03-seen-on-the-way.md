---
id: 2026-12-03-seen-on-the-way
date: 2026-12-03
kind: fix
topic: planning-on-a-changing-map
skills: []
conditions:
  data: simulation (offline raycast runs, Gazebo runs and their decisions replayed)
  platform: X500 quadcopter, PX4 SITL
  sensor: forward-looking depth camera, level, 73 deg wide, 10 m depth range; scans at
    stations every 4th pixel, frames in flight every 8th pixel into a voxel map of
    0.25 m; 2 m kept from buildings, 3 m from everything else seen, 4.5 m from a bare
    crown while surveying; a move flown only where its 1.5 m swept cylinder was seen free
  scene: tree_front (a two-storey detached house; a bare deciduous tree 9 m in front of
    the garage, its crown 5 m round; a street light 12 m in front); tree_corner (the same
    house; a spruce and a narrow conifer by the corner next to a neighbour 3.5 m away)
  phase: survey and photos, every move
sources:
  commits: []
  runs: [log/eval_m2/20261203-110350/tree_front, log/eval_m2/20261203-151421,
    log/eval_m2/20261203-172647/tree_front]
  cases: []
---

# Seen on the way, not in the zones

## What happened

Offline, `tree_front` flew south from one ring station to the next along the bare
crown's east side, and stopped for a way check 2.5 m from its branches, inside the 3 m
kept from trees. The episode before this one took it for a side of the crown the camera
had never faced.

## Why

It had been seen. Flying south, the camera faced along the crown's east side, and the
frames taken in flight put its branches in the voxel map, 2.4 m from where the way check
would be. But the no-fly zones were made of the scans alone, and the scans at the
stations there all faced the house, west. The nearest zone was 5.4 m away. The frames in
flight were used only to tell what was empty: a move needs its 1.5 m swept cylinder seen
free, and the branches lay outside it. In a Gazebo flight that passed
(`20261203-110350`), the frames in flight held 77 voxels of the same side of the crown
that no zone held.

## What changed

What the voxel map holds of a bare crown, and no zone holds, is a no-fly zone too, with
the crown's margin (`HouseTask._seen_in_flight`): 4.5 m while surveying, 3 m for the
photos. An occupied voxel 0.8 m or more above the ground and more than 0.5 m from every
zone is what the zone nearest it along what was seen is: from the columns within a zone's
margin on through columns within 0.5 m of each other. The survey, the photo plan and
every move (after the frames of the way there are taken) plan against it, and the
pre-flight check checks against it. What is seen only in flight of anything else is left
out, as it was.

Tried and dropped, both because of `tree_corner`'s neighbour, whose walls stand 3.5 m from
the house and whose front roof is seen only in flight:

- Everything seen only in flight, each voxel taking the margin of the zone nearest it
  within that zone's margin, or 3 m. Most of the neighbour's front roof lay further than
  2 m from every zone and kept 3 m. In three Gazebo flights the high ring skipped three or
  four stations by it; once the house's outline came out 25 degrees off and the south
  eave 3.6 m long of 13.
- The same, each voxel taking the zone nearest it along what was seen, buildings kept
  2 m. The ring then went round the neighbour's far side; more of the neighbour seen
  there put the drone inside a margin, its way out along its trail came within 2 m of
  the neighbour's corner, every plan was refused, and the drone landed there.

On main the drone came 1.6 and 1.7 m from that roof in two flights (true poses), with
the first attempt never under 2.1 m. Keeping 2 m from a neighbour seen only in flight
needs a survey that can pass it: next, with that neighbour's side of the house.

## Evidence

- Unit tests, each failing on the code before: a branch of a bare crown seen only in a
  frame in flight, which the way to a photo passed 2.77 m from, is passed more than 3 m
  off. Of a roof edge seen only in flight between a bare crown and a roof, the crown's
  end keeps the crown's 4.5 m and the roof's end nothing new; a dense crown's side, a
  post and the ground nothing new.
- Replayed, 40 of the 50 recorded flights make the same decisions with the same
  waypoints: all 25 house flights, all 13 of `tree_corner`, 2 of `tree_front`. In the
  `tree_front` flight that passed (`20261203-110350`), the frames in flight held 77 voxels
  of the crown's side no zone held; 48 columns of them now keep 4.5 m.
- Offline, the six house scenes at 10 and 18.5 m and `tree_corner` make exactly the same
  decisions. `tree_front` keeps 3 m from every branch (main: four legs at 2.5 m) and
  photographs the garage's front gutter, which main left unexplained; its new ring shows
  a false 2.4 m piece of the east eave at its corner, a fault of the eave merge that a
  recorded `row_end` flight shows on main too.
- Gazebo at 10 m with Claude judging, `tree_front` (the other scenes make the same
  decisions): one flight passed, 26 of 26 right, never nearer than 4.2 m to the tree
  (`20261203-173747`). In another the crown's west branches, 10.5 to 11 m up and seen only
  in flight, counted down to the ground with 4.5 m and closed the way to the low ring's
  last station, 7 m from the tree; 4.3 m of the front gutter went unmeasured
  (`20261203-175001`). A third landed early, its way home along its trail within 4.5 m of
  the crown seen since; main's code makes the same decisions and fails the same way
  (`20261203-172647`).

## Not fixed

- A crown counts down to the ground. Its high branches seen in flight now close low
  ways that keep well clear of the tree itself.
- While surveying, a bare crown keeps 4.5 m; as more of it is seen, the trail flown
  becomes a way home that fails the check, and with no other way seen free the drone
  lands where it is (on main too).
- What is seen only in flight of anything but a bare crown, and the neighbour 1.6 m off.

## Lesson

An obstacle map made from some of the frames is one more map that leaves some out. The
photo plan once forgot a tree the survey scans had not seen; this time every plan forgot
what the frames in flight had seen, though the voxel map held it, because that map was
asked only what is empty. But widening what counts as in the way moves where the drone
can go: a roof a metre and a half off, flown past every time, became a wall the survey
had no way round. Take in what the problem needs, and the rest when the plan can live
with it.

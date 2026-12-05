---
id: 2026-12-01-crown-joined-to-the-house
date: 2026-12-01
kind: fix
topic: telling-things-apart
skills: []
conditions:
  data: simulation (a Gazebo run replayed offline, and the offline raycast checker)
  platform: X500 quadcopter, PX4 SITL
  sensor: forward-looking depth camera, level, 640x480, 73 deg horizontal field of view,
    10 m depth range, every 4th pixel
  scene: tree_corner (a two-storey detached house with a hipped roof; a neighbour 3.5 m
    away wall to wall, 2.5 m between the eaves; a spruce twice the ridge's height in front
    of the gap, trimmed back to both houses) and tree_front (the same house, a bare
    deciduous tree 9 m in front)
  phase: survey, telling the target building from everything else in the height map
sources:
  commits: []
  runs: [log/eval_m2/20261201-142710/tree_corner, log/eval_m2/20261201-142710/tree_front,
    log/eval_m2/20261201-202024/tree_corner, log/eval_m2/20261201-210917/tree_front]
  cases: []
---

# A crown against the house was part of it

## What happened

In the tree scenes' baseline, the spruce in front of the gap between the house and its
neighbour was taken for part of the house, and so was the neighbour beyond it: one
building 32.8 m by 15.6 m, its top 16.1 m, the spruce's. The rings went round all three.
Offline, the drone found the spruce's whorls as eaves at 9.4 m and photographed three of
the neighbour's gutters. In `tree_front`, a bare tree 3.4 m from the garage joined it
through cells never seen, and the outline grew from 19 m by 13 m to 21 m by 25 m.

## Why

A building was any connected region of cells higher than 2.5 m, gaps of 0.5 m bridged,
and unseen cells crossed for up to 4 m (a deep roof's ridge is out of range from either
side). A crown is such a region, and touches both houses.

## What changed

A building is now made of roofs: surfaces within 0.2 m of a plane over 1 m windows,
sloping at most 1.5, with some area left 0.4 m in from their edge (the core). Cells well
seen but on no such surface are rough; a thick rough region, with a margin, is a crown and
joins nothing. What stands against a roof belongs to it but joins it to nothing else.
Unseen cells are crossed only up a roof's slope: down from an eave is the gap to the
neighbour.

That was not enough. A recorded offline flight of `tree_corner` still joined the houses,
twice, each time on a roof's border:

1. **The slope at the eave.** A cell's slope came from the best-fitting window holding it.
   A window mostly off the roof (half of it the unseen gap) fits its few cells closely
   whatever their slope, and at the eave the gutter's lip and the last of the roof were
   level within a few centimetres. So the neighbour's eave looked flat, "up" was any way,
   and its roof grew across the hidden gap. Now a cell's slope is that of the window with
   the most cells seen, the best fit among those.
2. **Branch tops by the gutter.** Flat tops of trimmed branches, 0.5 m below one eave and
   up to 0.5 m above the other, fitted planes with the gutter within the limit for a roof
   (6 to 19 cm rms). They became roof, and the two roofs met through them, less than a
   metre apart. Now a cell outside a roof's core is roof only within 0.3 m of the core's
   plane carried out to it, and at most 0.6 m from the core. Of the branch tops, most were
   farther than that from any core, three were 0.33 to 0.61 m off the plane, and one, at
   the eave's corner, 0.19 m off, stayed roof.

## Evidence

- Unit tests built from the geometry seen (two hipped roofs 2.5 m apart, gutters with a
  lip 0.16 m out and 0.09 m up, branch tops at the heights seen): each fails with the
  change it covers taken back.
- The baseline flight's scans: the target is now 19.2 m by 13.0 m, its top 7.8 m.
- Offline at 10 m, `tree_corner` surveys the house alone: 7 eaves, all its own, nothing of
  the neighbour photographed.
- Gazebo at 10 m with Claude judging: both tree scenes were judged detached, and the target
  was the house alone; neither took a photo yet, for reasons further on (a ring station
  over the neighbour's roof, a corner past the deciduous tree with no way on through space
  seen free). clean, row_end, basic and rotated passed.
- No regression: the six house scenes fly offline exactly as before at both depth ranges;
  the recorded row flights replay the same (101 of 103 decisions, two notes 1 degree
  apart); over 131 kept Gazebo runs, the eaves after the survey are the same but for one
  false eave fewer in `tree_corner`.

## Lesson

Tell a building by what only buildings have, a surface flat over a metre, not by height:
anything tall is high. Let what stands against a roof join that roof, never connect two.
At an object's border, local fits lie in two ways: a window mostly off the object fits
its few cells whatever their slope, so choose windows by how much they saw before how
well they fit; and what stands beside the border fits a plane with it, so a border cell
belongs to the object only on the plane of the object's interior carried out to it.

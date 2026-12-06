---
id: 2026-12-05-a-detached-house-taken-for-a-middle-unit
date: 2026-12-05
kind: fix
topic: what-a-view-shows
skills: []
conditions:
  data: simulation
  platform: X500 quadcopter with PX4's gimbal, a forward and a down-looking depth camera
    (class A+D), PX4 SITL, Gazebo
  sensor: the overview photo (the forward photo camera, level), from the open column 8 m
    in front of the house and 2.4 m up; Claude judging what kind of house it is
  scene: close_neighbours, a gable end to the street, neighbours 3 m off both sides
  phase: judging what kind of house it is, before the survey
sources:
  commits: []
  runs: [log/eval_m2/20261205-234958/close_neighbours]
  cases: []
---

# A detached house taken for a middle unit

## What happened

In the first Gazebo flight of close_neighbours the overview photo was judged "townhouse
row, a middle unit (low confidence): a plain, windowless beige wall about 5.5 m tall
under a gable is flanked by joined neighbours of different colours". The drone took it
for a row: no roof ring (townhouse units are surveyed from the ring only), photos from
the side only. It measured 3 m of one gutter, found no viewpoint for either of its two
sections, and inspected nothing.

## Why

The photo could not show that the house stands alone. Taken low enough for the walls to
show from the ground up, 8 m in front, the gable filled the picture; on either side only
the neighbours' side walls showed, receding, and the 3 m gaps between the houses ran
away from the camera with nothing at their far end in view. The gable had no door and no
window: the scene generator put them on a block's long side, which here faced a
neighbour. A real gable end to the street has the front door.

## What changed

- The owner's answer before takeoff, detached or townhouse, stands over the photo's
  judgement (`WorldMap.house_kind`, from the map's `site: {kind: ...}`;
  `HouseTask._classify`). Asking it is allowed by decision 17; the owner knows. A row's
  unit is still read off the photo, and without one it is still not inspected.
- A block's door and windows can be put on any face (`front:` in a scenario);
  close_neighbours has them on the gable end, to the street.

## Evidence

- `log/eval_m2/20261205-234958/close_neighbours`: the judgement above, then "photographing
  the gutters from the side (no gimbal camera, or a townhouse unit)", "1 eave(s): east
  gutter (3.0 m at 5.2 m)", both sections skipped, 0/2 right.

## Lesson

Some facts are cheap to ask and hard to see. Whether a house stands alone is plain to its
owner and may be out of every view the drone has before it surveys: ask, and let the
answer stand over what a model reads from one photo.

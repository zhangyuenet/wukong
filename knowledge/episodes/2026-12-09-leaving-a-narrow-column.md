---
id: 2026-12-09-leaving-a-narrow-column
date: 2026-12-09
kind: fix
topic: planning-on-a-changing-map
skills: []
conditions:
  data: simulation, offline (sim/mission_check.py, the decisions recorded and replayed),
    on the owner's private scene (never committed) with a site prior from real lidar,
    and on the public scenes; Gazebo, driveway, two runs
  platform: ideal vehicle, sensor class A+D
  sensor: forward and down-looking depth cameras, 10 m range, no noise; the voxel map
    of 0.25 m from the frames taken in flight
  scene: a 2.5 m open column on the owner's driveway, between a garage, a porch roof
    and two crowns; the driveway scene's, the same width
  phase: leaving the open column, and the survey after it
sources:
  commits: []
  runs: [log/eval_m2/20261209-122845/driveway,
    log/eval_m2/20261209-132756/driveway]
  cases: []
---

# Leaving a narrow column

## What happened

Flown offline from the owner's driveway with its 2.5 m column (the previous episode),
the drone rose to 14.9 m above the takeoff point, looked round and set off for its first
station. Each way out of the column was refused a quarter of a metre along it, as not
seen free, also after looking along it: high ring stations 1 to 3, three looks across
the roof, a roof ring station, one after another. A fourth look across the roof went
another way and reached the roof; from there 4 gutter segments were photographed and 5
skipped. What blocked each way was space just outside the column's edge, about 2.4 m
from its axis beside the way, unseen at every height from 13.9 to 15.9 m.

## Why

A way is flown only where the drone's swept body, 1.5 m round, is seen free. Looking
along the way, the depth frame, 73° wide and 58° high, shows nothing within about 2 m
beside the body's front corners: 1.5 m out at 2 m ahead is 37° off the axis. Inside a
3.5 m column those corners are still in the column, which the operator holds clear; in a
2.5 m one they are past its edge, and no look along the way ever shows them. Looking
along it again from the same spot showed the same frame.

## What changed

- `VoxelMap.blocking` says where a way is first blocked, by which voxel (the nearest one
  the body meets there not seen free), and whether anything there or next to it was hit:
  rays stop short of what they hit, so the voxel in front of a wall stays unseen, and
  that space is not worth a look.
- When a look along the way has not freed it, the drone looks at what first blocks it,
  once from each spot (`HouseTask._look_at_block`), if that is space not seen at all,
  out of the frame looking along the way (`explore.FRAME_SIDE_DEG`, 35.5°) and within
  the frame looking at it (`FRAME_VIEW_DEG`, from the camera's height). The note says
  "looking beside the way".

## Evidence

- The owner's scene leaves the column for its first look across the roof after one
  look beside the way and one more along it. Past that, it then held for the pilot: the
  site prior's placement claimed up to 3.4 m, its zones grew by that, and the way home
  failed the check. The scene was found not to be the lidar's (every neighbour's roof
  with its overhang twice, the house one hipped roof where the lidar shows two gabled
  wings and a cross gable between them); rebuilt to the lidar's roofs, its heights lie
  0.43 m from the prior's over the house on average, the placement claims 1.0 to 1.7 m
  (heights 0.55 to 0.69 m apart where measured), and nothing holds the drone. It flies 7
  stations above the roof, measures 3 of the house's eaves, photographs 3 segments and
  skips 7 (no safe viewpoint), then flies home, nothing too close: the long sides on the
  narrow lot are what is left.
- One step on the way was a piece of the house's own roof, 13 cells on the cross
  ridge's end, taken for "the rest" with a tree's 3 m margin and closing the way home:
  the scene's cross gable was a metre longer than the lidar's, so its cells stood more
  than 0.5 m over the prior's and did not agree with it. A fault of the scene, not of
  the rule: the rules telling a roof from a crown stay frozen (OBSTACLE_AVOIDANCE.md,
  decision 18).
- Offline, the public scenes: 13 fly exactly as before; row_end reaches high ring station
  2, skipped before, after a look beside; driveway, in a column of the same width,
  reaches high ring stations 2 to 5, all four skipped before, after three. Its
  `skipped_stations` blamed the west crown for them; the column's edge was the cause.
  Driveway then measured its east eave in two pieces (the next episode); with that
  fixed it passes, 26 photos, 551 m flown instead of 655.
- In Gazebo, two runs of driveway skip no station (two skipped on main in each of its
  two runs, 2026-12-08). Both fail on the porch's gutter, 4 m and 1.05 m of it missed:
  the porch's east half lies between the low ring stations' frames, the one in front of
  it falling in the west crown, and on main a roof ring station had stood over the porch
  only because high ring stations were skipped, as for the east eave.

## Lesson

A rule that lets a person's look stand in for the sensors must still leave the sensors
able to see what the person did not vouch for. The column's width was a number the
operator could only shrink; the camera's frame decided how narrow it could get.

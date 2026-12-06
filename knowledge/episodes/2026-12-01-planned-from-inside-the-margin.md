---
id: 2026-12-01-planned-from-inside-the-margin
date: 2026-12-01
kind: fix
topic: planning-on-a-changing-map
skills: []
conditions:
  data: simulation (Gazebo runs, their decisions replayed offline)
  platform: X500 quadcopter, PX4 SITL
  sensor: forward-looking depth camera, level, 10 m depth range; a 2 m margin kept from
    everything seen
  scene: tree_corner (a neighbour 3.5 m away, a spruce in front of the gap) and tree_front
    (a bare deciduous tree 9 m in front of the garage)
  phase: survey, choosing the next ring station; then planning the photos and the way home
sources:
  commits: []
  runs: [log/eval_m2/20261201-202024/tree_corner, log/eval_m2/20261201-210917/tree_front,
    log/eval_m2/20261201-231247]
  cases: []
---

# Planned from inside the margin

## What happened

Two Gazebo flights stopped the same way, with no photo. In `tree_corner`, the drone flew
towards a ring station over the neighbour's eave and stopped halfway to look along the
rest of the way. That station was skipped, and then so were all the others, the whole low
ring and every photo, with "no safe path to its viewpoint"; the report added "no safe path
home found". It flew home along its trail. `tree_front` ended the same way after its
twelfth ring station.

## Why

Replayed, both stopped where a scan had just shown something within the 2 m margin of the
hovering drone: in `tree_corner` the neighbour's roof just beside and below, in
`tree_front` the bare tree's branches. The code that flies on to queued stops already
handles this: it backs out along the trail to the first point clear of every margin,
then goes on. But the station ahead was over the neighbour's roof and rightly skipped.
The next station, and later the photos, were then planned from where the drone hovered.
The planner refuses every way that starts inside a no-fly zone, margin included, so every
goal failed. One thing seen late made the whole survey unreachable.

## What changed

Every plan made in a decision starts where the way back out leaves the margin
(`HouseTask._plan_start`): the next station, a look across the roof, and the photo route.
The flight backs out first, as before.

## Evidence

- A unit test: a roof seen 1.6 m below, the trail leading out of its margin. Planned from
  the hovering point, the log reads "high ring done after 0 stations ... survey done: 0
  stations", as in Gazebo. Planned from the way out, it backs out and goes to a station.
- Replays: `tree_corner` now backs out and heads for high ring station 5, `tree_front` for
  low ring station 13. The other 19 recorded flights replay the same, the full manual
  `tree_corner` flight (49 decisions) among them. Offline, the twelve house runs and both
  tree scenes fly exactly as before.
- Gazebo at 10 m: `tree_corner` skipped two stations over the neighbour and went on, 26
  stations, 22 photos, 23 of 25 segments right. `tree_front` flew 23 stations and took
  21 photos.

## Lesson

When a safety rule moves the robot before it acts, such as backing out of a margin it
finds itself in, every plan made in that decision must start where that move ends. A
planner that refuses any start inside an obstacle's margin otherwise turns one obstacle
seen late into "nowhere is reachable", and the robot gives up on everything at once.

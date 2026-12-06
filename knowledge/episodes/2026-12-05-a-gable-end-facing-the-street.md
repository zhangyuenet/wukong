---
id: 2026-12-05-a-gable-end-facing-the-street
date: 2026-12-05
kind: fix
topic: what-a-view-shows
skills: []
conditions:
  data: simulation, offline (sim/mission_check.py, depth ray cast from the scene)
  platform: X500 quadcopter with a forward and a down-looking depth camera (class A+D)
  sensor: the forward depth camera, level, 58 deg up and down in all, 10 m depth range
  scene: close_neighbours, a two-storey house 8.5 m in front of the takeoff point, its
    gable end to the street, roof faces at 40 deg falling to the sides
  phase: discovery, finding the house to inspect
sources:
  commits: []
  runs: []
  cases: []
---

# A gable end facing the street

## What happened

The first offline flight of close_neighbours never found the house. From 6 m above the
takeoff point, and again 3 m further on, discovery saw something 5 m ahead and no
building: "no building within 10 m all round, nor 13.0 m ahead on the takeoff heading;
something 5.0 m ahead: not moving on towards it". The flight ended there.

## Why

From in front and level with its eaves, a house whose gable end faces the drone shows a
wall: its roof faces fall away to the sides at 40 deg and are seen edge on. The height
map held a strip of cells along the gable's top, about 9 m long and one cell deep, under
the 20 m2 a building must cover. Discovery does not move towards something it cannot
tell (the corridor ahead must be empty), so it could neither find the house nor get
nearer to see more of it. Every earlier scene had its eaves, or a hip roof's slope,
towards the takeoff point.

## What changed

Discovery looks over what is in its way: it goes back the way it came into the open
column above the takeoff point and climbs straight up there, to 3.5 m above the highest
point seen ahead, and looks again (`HouseTask._look_over`). From there nothing stands in
the corridor ahead, so it moves on over the house, and class A+D's down camera sees the
roof below. In close_neighbours it climbed to 12.4 m, moved 3 m on, and found the house.
No rule about what a wall is was added; only where it looks from changed.

## Evidence

- `python3 sim/mission_check.py close_neighbours` before the change: two discovery
  decisions, then "not moving on towards it", 0 photos planned.
- After it: "going back into the open column, climbing to 12.4 m there to look over it",
  then "nearest building 7.9 m away", and the survey went on.

## Lesson

When the view from where the drone stands cannot show what it looks for, change the
viewpoint before changing the rule that reads the view. A level camera at eave height
reads a gable end as a wall; from above the same house is a roof.

---
id: 2026-12-08-taking-off-from-a-driveway
date: 2026-12-08
kind: fix
topic: planning-on-a-changing-map
skills: []
conditions:
  data: simulation, offline (sim/mission_check.py), with a site prior from real lidar on
    the owner's private scene (never committed) and one made from the scene on a public
    one (driveway), which was also flown in Gazebo
  platform: ideal vehicle, sensor class A+D; X500 quadcopter, PX4 SITL, Gazebo
  sensor: forward and down-looking depth cameras, 10 m range, no noise
  scene: a driveway between a garage, a porch roof and two crowns; no spot on the owner's
    lot has the 3.5 m open column the drone asked for
  phase: before takeoff, discovery and the overview photo, leaving and coming back down
    the open column
sources:
  commits: []
  runs: [log/eval_m2/20261208-232031/driveway, log/eval_m2/20261208-233852/driveway]
  cases: []
---

# Taking off from a driveway

## What happened

The owner's house was to be flown, in a private scene made from the lot survey and the
town's lidar, from the front driveway. The drone asked for a column 3.5 m round the
takeoff point that the operator confirms clear. The 2023 lidar shows no such spot
anywhere on the lot: the widest, in the back yard, is under crowns, and the front lawn
has 3 m. On the driveway's lawn side nothing taller than a person stands within 2.9 m.
Flown from there with a 2.5 m column, every rule that met the column closed it, one after
the other:
- the takeoff check refused the garage roof 2.6 m off, and a car parked on the driveway
  when the lidar was flown;
- once up, the overview photo from 2 m in the column was refused: the crowns beside the
  driveway, 2.6 to 3.3 m off, keep 3 m (bare, 4.5 m), the prior's grown by its error
  5.2 m, and every one of those margins covered the column;
- the prior's car and the low cells round it (shrubs, 1.7 m), with the tree margin and
  the prior's error, closed everything within 5 m of the spot up to 7 m;
- the planner did not know the column, so from inside it no station could be reached;
- a seen porch roof 2.85 m off filled cells that reach 2.4 m, inside the column, and
  then its whole margin counted there;
- the way home into the column was refused for the same margins, found by a unit test.

In Gazebo the public scene's flight found the truth check's turn: climbing to the first
station, in the column, the drone was 1.3 m from its axis at 5.7 to 6.3 m, its estimate
0.6 m. The check let a branch outside the column pass only while the drone was within
0.75 m of the axis (the planning reach, 1.75 m, from the 2.5 m edge), and reported the
crowns 2.3 and 2.7 m off as too close.

## Why

The column is the one place the drone trusts a person's look over its own sensors. The
rules round it had all been written for a 3.5 m column on open ground, where no margin
reached in, so none said what a margin means inside it. The prior's low cells were zones
because nothing low had stood near a takeoff point before.

## What changed

- The site gives the column's radius (the map's `takeoff: open_column_radius`), 3.5 m by
  default.
- Where the drone's body (1.5 m and a voxel) is wholly inside the column, a no-fly zone
  counts only by its part inside the column, in `check_plan` and in the planner: what
  stands outside is at least the body's reach away. A height field's cells count as inside
  from a cell's width in. A leg across the column's edge is checked in two parts, as the
  planner checks each point (the reviewer found a route the planner gave that the check
  refused): out of the column it may not go nearer a zone than at the edge, and into it
  not nearer than the nearer of its ends.
- The prior's other layer counts from 2.5 m (`prior.PLAIN_SIGHT`), before takeoff and as a
  zone; its cells inside the column are no zone.
- The truth checks, offline and in Gazebo, count only the branches reaching into the
  column, with the whole tree margin, while the drone's true position is its body inside
  the edge: 1.0 m (`evaluate.COLUMN_BODY`), not the planning reach, which also allows for
  the error of the position it plans from. A first version cut every branch's margin to
  the distance from the drone to the column's edge, which let a branch standing inside
  the column pass from across it (the reviewer's case).
- A scene names the survey stations its trees stand in the way of, skipped every run
  (`skipped_stations`); the Gazebo evaluation keeps a run for replay only for more.

## Evidence

- The 14 existing scenes fly the same offline as before the change, to the metre flown
  and the photo (13 pass, tree_corner misses the same 2 stretches).
- The public scene `driveway` (two_storey's house, the takeoff point at the street end
  of its driveway, branches 2.8 and 3.0 m off, a 2.5 m column, a prior 0.8 m off with a
  car on the driveway): 3.5 m is refused (a crown 7 m tall), 2.5 m flies, 7 eaves, 26
  photos, as two_storey; without the column rule in the plan check the overview photo is
  refused and the drone holds for the pilot.
- In Gazebo, `driveway` twice: 24/24 reported segments right, the main block's east
  gutter, above the garage, missed for 6.65 m of 10 m (`two_storey`, the same house,
  has missed 3.3 m of it in Gazebo before, log/eval_m2/20261201-231247); then 31/31 right
  and, by the truth check as changed, no problem (2 before, the crowns above). Both skip the high ring's stations 2 and 3, the west crown in the way
  (offline 2 to 5), and photograph every gutter of the house otherwise.
- The owner's scene now gets past takeoff, the overview and the house type, and surveys
  from above its roof: 6 stations, 3 of its 9 eaves, 4 photos, 5 segments reported not
  reachable, 82 m flown, nothing too close; the long sides are not reached (below).

## Lesson

An exception granted to a person's judgement has to be granted by every rule that
touches the same space, or the first rule that does not know of it takes it back. The
order they were found in is the order a flight meets them: the takeoff check, the plan
check of the first photo, the planner, the way home.

What the owner's scene showed next is not the column: the house is 13 m wide with its
overhangs on a 15 m lot, so its long sides are only reached from above.

---
id: 2026-12-17-three-things-that-closed-a-gutter-none-of-them-the-tree
date: 2026-12-17
kind: fix
topic: planning-on-a-changing-map
skills: []
conditions:
  data: simulation (Gazebo Harmonic); seven flights, the failed ones replayed offline,
    decision by decision, with each change switched off in turn; the 15 public scenes
    offline
  platform: X500 quadcopter of class A+D (forward and down-looking depth cameras, gimbal
    camera), PX4 SITL
  sensor: stereo depth without noise, 10 m range; PX4's position from simulation
  scene: tree_corner, a two-storey house, a neighbour 3.5 m off its west side wall to
    wall, a spruce in front of the gap between them
  phase: planning the photos of the west gutter from above, after the survey
sources:
  commits: []
  runs: [log/eval_m2/20261216-230137/tree_corner, log/eval_m2/20261217-085407/tree_corner,
    log/eval_m2/20261217-090837/tree_corner, log/eval_m2/20261217-094134/tree_corner,
    log/eval_m2/20261217-095813/tree_corner, log/eval_m2/20261217-104011/tree_corner,
    log/eval_m2/20261217-105534/tree_corner, log/eval_m2/20261217-110910/tree_corner]
  cases: []
---

# Three things that closed a gutter, none of them the tree

## What happened

In some flights of tree_corner, segments of the west gutter well clear of the spruce were
reported "not inspected: no safe viewpoint that can see it": 3 to 4 m of gutter missed.
The gutter faces the neighbour across a 3.5 m gap; a photo from above stands 0.7 to 2 m
out over that gap, 2.7 m or more above the lip.

## Why

Each failed flight, replayed, showed a different thing closing the gap, and none was the
spruce.

1. **Cells not seen, taken 12 m tall** (20261216-230137). A cell of the house's outline
   grown by a metre, not seen in the height map, stands as tall as the tallest house
   allowed, 12.0 m, unless the air over it was seen free, unbroken, from that height
   down. The rays of the whole survey reached up to 12.1 to 13.9 m over the gap. Of two
   cells side by side, both seen free from 4.9 m up, one was taken 4.5 m tall and the next
   12 m; the 12 m ones closed every viewpoint over 5.5 m of the gutter.
2. **A gap never looked into** (20261217-090837). With the first fixed, some columns over
   the gap had no ray through them at all. The edge ring puts a station above the roof
   where nothing past its edge was seen; points had been seen all along this edge, so it
   put none there. Knowing where a roof ends is not knowing the air beside it is free.
3. **The foot of the neighbour's wall, taken into the spruce's crown** (20261217-095813).
   With stations now looking into the gap, the foot of the neighbour's wall was seen: a
   line of cells 3.6 m long, one cell wide, 2 m high, no roof above it seen. It touched the
   spruce's low branches, so the two were one piece; the crown's outline, filled to its
   top of 16 m, reached 4 m up the gap, and its 3 m margin closed the gutter. The model had
   been shown 17 of those cells and had called them a building. Its answer was dropped: a
   piece becomes a neighbour's only when most of its cells were called a building, and
   most of this piece was spruce.

## What changed

- `_unknown_cells`: the air seen free counts from 2 m above the highest building seen
  over this ground, when that is lower than the tallest house allowed. A house stands on
  the ground; no part of it hangs 2 m above all that was seen of it over free air. The
  highest building, not the highest point: the spruce's crown reaches in over the house's
  outline, 11.9 m up.
- `unseen_edges(closed=)`: an edge beside which a cell not seen may still stand higher than
  the roof gets an edge-ring station too.
- `measured_pieces`: the cells the model called a building are judged as pieces of their
  own as well, and are a neighbour's where they lie on it as a whole. This reverses one
  tested case: a strip a third of which the model had called a building used to stay as
  it was; now that third is the neighbour's.

## Evidence

- Replays: in 20261216-230137 a viewpoint from above is found from N 15.9 on, where it was
  from N 19.9; in 20261217-090837 and 20261216-230137 the edge ring gains a station facing
  west over the gap; in 20261217-095813, with the 17 cells a building, from N 16.9, where it
  was from N 19.9. The spruce's own margin ends at about N 16.5.
- The 15 public scenes offline: 15 of 15 OK.
- Flights with all three changes: in none was a segment of the west gutter without a
  viewpoint for anything but the spruce's zone. None of the three passed:
  - 20261217-104011, 27 of 29: a west segment had a viewpoint and no safe path to it.
  - 20261217-105534, 17 of 26: nine segments with no safe path. After the porch's photo
    the drone stood on the edge of the spruce's margin, and the planner found no way from
    there to anywhere.
  - 20261217-110910, 26 of 27: the west eave measured 5 m of 10; what the spruce hides of
    it was in no report.
- Earlier flights on the way, each with fewer of the changes: 20261217-085407 (25 of 26,
  the spruce's shadow judged silt), 20261217-090837 (24 of 26, the second cause above),
  20261217-094134 (27 of 28, a short south gutter that is none), 20261217-095813 (25 of
  27, the third cause).
- In those three flights 3 to 4 high ring stations were skipped, where one had been.
  Replayed with the first or the third change switched off, the same stations are
  skipped, and the same segments: the changes did not cause it.

## Lesson

- "No viewpoint" names a symptom. Print which zone closes each candidate, flight by
  flight: three flights gave three causes.
- Fixing a cause upstream uncovers the next one downstream. Looking into the gap showed
  the wall's foot; say so in the goal, and do not promise the scene.
- A model's answer about some cells of a piece is still an answer about those cells.
- Before blaming a change for a worse flight, replay the flight with the change switched
  off.

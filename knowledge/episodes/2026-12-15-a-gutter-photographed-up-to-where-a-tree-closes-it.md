---
id: 2026-12-15-a-gutter-photographed-up-to-where-a-tree-closes-it
date: 2026-12-15
kind: fix
topic: what-a-view-shows
skills: []
conditions:
  data: simulation (offline flights on the scenes' geometry; Gazebo flights)
  platform: X500 quadcopter, a forward and a down-looking depth camera and a gimbal camera
    (class A+D), PX4 SITL, Gazebo
  sensor: the gimbal camera, photographing from above; the depth cameras' map for the
    margins
  scene: tree_corner (a 16 m spruce in front of a 3.5 m gap to a neighbour);
    tree_front_prior; the owner's house (private)
  phase: planning the gutters' photos; scoring them against the scene
sources:
  commits: []
  runs: [log/eval_m2/20261214-203051/tree_corner, log/eval_m2/20261215-000249/tree_corner,
    log/eval_m2/20261215-001743/tree_corner, log/eval_m2/20261215-003140/owner_home,
    log/eval_m2/20261215-004541/owner_home]
  cases: []
---

# A gutter photographed up to where a tree closes it

## What happened

tree_corner's west gutter, 10 m long, faces a neighbour across a 3.5 m gap. A spruce
16 m tall stands in front of the gap, its trunk 1.2 m out from the gutter's line and 2 m
south of the house's corner, its crown trimmed back to both houses. In the baseline flight
of 2026-12-14 (`log/eval_m2/20261214-203051`), the first 7.65 m of the gutter was in no
photo. Three of its segments were reported not inspected ("no safe viewpoint that can see
it"), and the evaluator scored all three wrong: the scene expected the first photographed
from the side and the next two from above.

Two things were wrong, one on each side.

- **The scene expected too much.** `trees.expectation` casts rays through the scene's
  boxes. A spruce there is whorls of boxes with gaps between them, and through the gaps
  86% of the gutter's south end showed from 8 m beyond the tree, from the neighbour's
  side. A real spruce has needles out to its branch tips; no camera sees a gutter through
  it, and the drone never takes that view.
- **The planner gave up whole parts.** It cut each eave into equal parts of at most 3 m
  and photographed each from straight out of its middle (only there: in
  two_storey_below_lip, views shifted along the eave came out diagonal and were
  misjudged). Where a part's middle lay in the spruce's margin, the whole part was
  skipped, though a part laid out a little further along could be photographed from just
  past the margin. Offline, two of four equal parts were skipped.

## What changed

- **The scene.** A conifer's crown (spruce, columnar) is solid in `trees.expectation`:
  in bands of 0.5 m of height, out to the furthest branch box in the band, less the
  outlines of the buildings that trimmed it (`trees.Crown`). A bare deciduous crown keeps
  its gaps. The owner chose this on 2026-12-14. Regenerated, tree_corner's truth changes
  in two segments: the west and south gutters' segments by the spruce are now expected
  skipped ("from every clear viewpoint, branches or the house hide it, nor from above").
  No other public scene's truth changes, nor the owner's.
- **The planner.** Where equal parts leave some with no viewpoint and the vehicle has
  the gimbal, `inspection._around_blocked` looks every 0.25 m along the eave for where a
  viewpoint from above exists. Each stretch of such spots is covered by parts of at most
  3 m whose middles lie in it. The part next to a closed stretch is 3 m long, its middle
  the last open spot, so its photo reaches as far into that stretch as a photo can. What
  no part reaches is left in parts of its own, which try the side views and are skipped
  if none works. The new layout is used only where it photographs more of the eave than
  equal parts do.

## Evidence

- Unit tests (`test_pathplan.py`, `sim/test_trees.py`): the parts round a closed stretch
  (no gaps, none over 3 m, the 3 m part's middle the first open spot, a short closed
  stretch covered from both sides); a gutter partly in a tree's margin loses 1.2 m less
  to it with the gimbal and is cut as before without one; a trimmed conifer is solid but
  where it was trimmed, a deciduous crown is not; tree_corner's west gutter is not
  expected seen through the spruce.
- Offline (`sim/mission_check.py`, 17 scenes): in 14, equal parts all have a viewpoint
  and nothing changes. In the other three:
  - tree_corner: the unphotographed stretch of the west gutter outside what the scene
    excuses goes from 1.65 m to 0.90 m;
  - tree_front_prior: 1 skipped segment to none;
  - the owner's house: 19 photos to 21, and two gaps go, 0.63 m of the canopy's gutter
    with leaves in it and 1.96 m of the pavilion's; its other two problems are as before.
- The 0.90 m left on tree_corner is not the planner's. What the drone takes for the
  spruce's crown reaches north to 15.1 m, the crown itself to 13.5 m: the neighbour's
  eave beside the spruce is taken for part of the crown (`heightmap.crowns` joins pieces
  up to 2 m apart), and the crown's convex outline, filled to its top, takes in the gap
  between them. Those rules are frozen (2026-12-04); this is the next item.
- In Gazebo:
  - `20261215-000249`: the west eave measured 6.4 m and carried on 6.4 m south under the
    crown, laid out in 6 parts. The part next to the closed stretch, N 16.2 to 19.2, was
    photographed from N 17.7, 3.2 m above the lip, at -86 degrees. 0.92 m was missed, as
    offline.
  - `20261215-001743`: the west eave measured 10.4 m, in 4 parts. The 3 m part, N 14.3
    to 17.3, was photographed at -62 degrees, and nothing of the gutter was missed: the
    tree's zone was smaller this time.
  - In both, the model judged that clean part to need cleaning: tiny grey dots along the
    channel's bottom, the spruce's shadow falling into it. A shadow on a clean gutter's
    bottom taken for silt is a problem already open (two_storey_below_lip); the spruce
    now gives it a place to show on every flight.
  - The owner's house, `20261215-003140`: the canopy's gutter with nothing missed, and
    0.61 m of the pavilion's south-east gutter missed. In the last five full flights
    with equal parts, 0.5 m to 1.0 m of the canopy's gutter was missed in each, and
    1.9 m to 2.95 m of the pavilion's. 4 problems, where those five had 5 to 9.
  - `20261215-004541`: nothing of the pavilion's gutter missed. 9 problems; the ones not
    seen before come from the eaves measured: the cross gable's north-east eave not
    found, the canopy's measured 2 m long, a wing's gutter found only as a short piece,
    another's photo skipped for a way too steep.
  - In all four, every part laid out next to a closed stretch was photographed from
    above as planned, at -62 to -87 degrees, and what was left was reported as not
    inspected. No margin was broken, and each flight ended at the takeoff point.

## Lesson

A rule that fits the planner, equal parts with the view straight out of each middle, is
not a property of the gutter. When the rule fails at some spots, lay the parts out round
those spots instead of giving up whole parts. And ground truth has to hide what the real
thing hides: box branches with gaps let the expectation see what no camera would, and
the planner looked wrong where it was right.

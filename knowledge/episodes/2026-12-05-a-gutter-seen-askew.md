---
id: 2026-12-05-a-gutter-seen-askew
date: 2026-12-05
kind: fix
topic: what-a-view-shows
skills: [channel-bottom-in-view]
conditions:
  data: simulation
  platform: X500 quadcopter with PX4's three-axis gimbal, PX4 SITL, Gazebo
  sensor: the gimbal photo camera (1920 x 1080, 69 deg wide), 60 to 78 deg down
  scene: basic_below_lip and two_storey_below_lip (debris below the lip, hip roofs on
    two_storey)
  phase: photographing gutter sections from above
sources:
  commits: []
  runs: [log/eval_m2/20261204-233716/basic_below_lip,
    log/eval_m2/20261204-233716/two_storey_below_lip]
  cases: []
---

# A gutter seen askew

## What happened

The first flights photographing gutters from above found every section with debris
below the lip, 9 of 9, where level photos had found none. They also brought three wrong
answers on two_storey_below_lip, which level photos had not given: a clean section
judged to need cleaning for "a small tan patch of material" in the channel, another for
"a small dark speck", and one judged unclear, its picture "almost entirely filled by a
uniform red surface". And stretches of 0.6 to 0.7 m at the ends of three sections were
not in the part of any photo that was judged.

## Why

The viewpoints were askew. The search for a viewpoint above tried, for each distance out
and height, positions straight out from the section's middle and 0.8 m either way along
the eave, and took the first free one. Lower came before square: where straight out at
2.7 m above the lip was within the roof's margin, 0.8 m along at 2.7 m was taken before
straight out at 3.2 m. From 1 m out, facing the section's middle from 0.8 m along, the
drone faced 40 to 60 deg off square. The gutter then crossed the picture diagonally. At a
hip roof's corner the other roof face and the wall below the gutter came into the
picture: the "tan patch" was the wall. The crop's rows were set at the section's middle,
so the far end of a slanted gutter fell above or below them. Of the photos of one
two_storey flight, the headings were off square by up to 62 deg.

How much of the bottom showed was not the problem: seen askew, the bottom shows as much as
seen square at the same distance out (channel-bottom-in-view). The picture was.

## What changed

Viewpoints above only straight out from the section's middle, higher where needed (up to
4.7 m above the lip); the crop's rows are set from both ends of the section. Offline,
two_storey_below_lip has 23 sections photographed from above and 3 from the side, where
it had 24 and 2; tree_corner photographs 1.1 m less of the gutter that faces its
neighbour, the part a shifted view had reached past the spruce.

## Evidence

- `log/eval_m2/20261204-233716` (kept): basic_below_lip 8/8 with one stretch of 0.6 m not
  judged; two_storey_below_lip 25/28, the three wrong answers above, two stretches of
  0.7 m not judged.
- The photo of segment 3 of basic's south gutter: heading 51.8 deg, the section square to
  north (0 deg); judged columns covered 5.9 to 7.5 m of the 5.4 to 8.2 m planned.

## Lesson

A viewpoint search that orders by how close or how low takes an oblique view whenever
the square one is a little harder to reach. Order by what the picture needs first: keep
the view square to what it must show, and give way on distance or height before on
angle. A crop worked out from the middle of the target only holds the target when the
view is square to it.

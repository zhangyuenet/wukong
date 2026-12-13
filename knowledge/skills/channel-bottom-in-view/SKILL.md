---
name: channel-bottom-in-view
description: >-
  Work out, from geometry alone, how much of an open channel's bottom (a roof gutter, a
  trough, a drain) a camera can see over the channel's raised edge, before asking a model
  whether anything lies in it. Use when a robot photographs gutters or channels to judge
  whether they need cleaning: to choose a viewpoint that shows the bottom, and to report a
  photo that cannot show it as not inspected rather than clean.
license: Apache-2.0
metadata:
  version: "1.0"
  evidence: E1
  status: candidate
  implementation: src/wukong_perception/wukong_perception/geometry.py (channel_bottom_share)
  episodes: 2026-12-04-a-gutter-seen-from-the-side, 2026-12-04-clean-from-a-photo-that-cannot-show-the-bottom, 2026-12-05-a-gutter-seen-askew
---

# How much of a channel's bottom is in view

## What it answers

For a camera at a known place and a straight stretch of channel with a raised outer edge
(a gutter's lip), the share of the channel's bottom along that stretch that has a clear
line to the camera over the edge: 0 when none of it, 1 when all of it.

The question it serves: can this photo show what lies on the bottom? A model asked "is
there anything in this gutter?" answers no when the photo cannot show where it would be
(episode 2026-12-04-clean-from-a-photo-that-cannot-show-the-bottom: 9 of 9 sections with
debris below the lip called clean from level photos). Knowing the share first lets a
robot choose a viewpoint that shows the bottom, and say "not inspected" where it does not.

It does not answer:
- whether the bottom is in the picture at all (the field of view, the crop): check that
  separately, by projecting the stretch into the image;
- what hides the channel from further away (a tree, another roof): that is a line of sight
  to the channel, not over its edge;
- whether debris is there: only whether it could be seen if it were.

## Inputs and assumptions

- The camera's position, as a point (north, east, up) in metres; its orientation does
  not matter here.
- The stretch: the two ends of the channel's centre line (north, east), the unit vector
  across it towards the raised outer edge, and the height of that edge's top in the
  camera's frame.
- The channel's inner depth (bottom to the edge's top) and the bottom's width (from the
  edge's inner face to the far side). A gutter does not carry them on a label: take them
  from its type (a 5-inch K-style gutter is about 0.13 m wide inside and 0.11 m deep) or
  measure one; wukong's simulated gutter is 0.14 m by 0.13 m.
- Only the outer edge hides the bottom. The far side (the house side of a gutter) is
  open or lower, and the camera is outside or above it. Debris itself, a cover or a
  guard are not modelled.
- A straight stretch, and a straight edge along it.

## Method

1. Sample the bottom: points along the stretch (9 are enough) and across it, from just
   inside the edge's inner face to the far side (16 across).
2. For each point, measure in the vertical plane square to the channel:
   - x, the point's distance in from the edge's inner face;
   - D, the camera's horizontal distance out from that face (positive outside);
   - H, the camera's height above the bottom.
3. The point is in view when the camera is inside the edge's line (D <= 0), or when
   the line from the point to the camera is still above the edge where it crosses it:
   H * x / (x + D) > depth. With the camera outside and below the edge's top (H < depth)
   no point is in view.
4. The share is the fraction of points in view.

Why in the plane square to the channel: a straight edge hides a point by its height
where the line crosses it, and that depends only on the distances across, not along. A
camera looking along the channel at a slant sees the same share as one square to it at
the same distance across, though the stretch then crosses the picture at a slant (see
the pitfalls).

How steep a view must be follows from step 3: a camera far above compared with its
distance out (H much larger than D) sees the bottom from x = depth * D / (H - depth)
inward. Over wukong's lip (0.13 m above a 0.14 m bottom) the strip along the house shows
from about 43 deg down and half the bottom from about 62 deg. A level camera, a few
metres out and a metre above the edge, sees none of it.

## Setting the parameters

- The share to ask of a viewpoint, and the share below which a photo counts as not
  inspected. wukong plans photos from above at least 60 deg down (`pathplan.AboveConfig`),
  where about half the bottom shows, and reports a section as only partly inspected when
  its photo shows less than a third (`gutter_task.SHOWN_ENOUGH`). Set them from what has
  to be found: wet leaves lying flat need most of the bottom, a pile filling the channel
  very little of it.
- Depth and width: from the gutter's type, or measured once on the real house.
- The camera's position must be the lens, not the vehicle's centre: a gimbal camera can
  hang 0.1 m below the body.

## Pitfalls

- **Judging from a view that cannot show the bottom.** The model said "clean" with medium
  or high confidence; nothing in the photo told it the bottom was hidden. Decide from
  geometry before asking, and never report a view below the threshold as clean
  (episode 2026-12-04-clean-from-a-photo-that-cannot-show-the-bottom).
- **Fitting the simulation to the camera.** The simulated debris was once made to stand
  above the lip so that a level camera could see it; the scores then measured that fit
  (episode 2026-12-04-a-gutter-seen-from-the-side). Write down what must be seen first.
- **A slanted view shows the bottom but spoils the picture.** From 1 m out and 0.8 m
  along the eave, facing the middle of the stretch, the share was as high as square on,
  but the gutter crossed the picture diagonally, a roof's corner and the wall under it came
  in and were taken for debris, and the ends of the stretch fell outside the part judged
  (episode 2026-12-05-a-gutter-seen-askew). The share is not the whole question: keep the
  view square to the stretch.
- **The vehicle's estimated position is not the camera's.** Use the lens's position; with
  the estimate a few centimetres off, the share moves little, but a metre's drift moves
  the viewpoint relative to the edge.

## Evidence

E1, in simulation only (Gazebo, PX4 SITL, x500 with a fixed forward camera or a gimbal
camera, wukong's generated houses). The cases are the photos of wukong's flights, each
with the lens where the vehicle's true pose put it and the stretch the photo truly
showed; the truth is the share of sample points with a clear ray to the lens, ray cast
against the scene's own lip and every other static part (`scripts/extract_cases.py`), a
different computation from the method's.

- 145 cases, all from Gazebo flights:
  - 78 `dev`: the photos the method was checked against while it was written (the
    level photos of the debris-below-the-lip baseline, and a first set of photos from
    above, some askew);
  - 67 `heldout`: the photos of a later evaluation (both scenes with debris below the
    lip, a townhouse end unit, and a house with a spruce and a neighbour 3.5 m away).
- wukong's implementation passes all 145 within 0.1; the largest difference from the
  truth is 0.05, the mean 0.008. "Nothing in view" passes 75 and "all in view" 1.
- What it tells about judging (not scored): of the 27 photos of a stretch with debris
  below the lip, the model found the debris in all 17 that showed at least a third of the
  bottom, and in none of the 10 that showed less (9 called clean, 1 reported partly
  inspected).
- Shares seen: level photos 0; photos from above, 60 to 78 deg down and 0.7 to 2 m out,
  0.56 to 0.88; one from inside the lip line, 1.

## Not validated

- Light: the share says the bottom is in view, not that it is lit. In shade, from above,
  the model took the lip's and the roof's shadow on the bottom of a clean gutter for "a
  flat grey layer" of silt three times in seven flights of the same house (wukong, PLAN_LOG.md
  M4, 2026-12-05).
- A real gutter: its lip may curl inward (a K-style gutter's front bead), its depth and
  width differ, its bottom is not flat, and it sags.
- Hangers or a guard across the channel, which hide parts of the bottom.
- Curved channels, and edges that are not straight.
- A camera inside the edge's line but below the roof's eave, under an overhang.

## Reference implementation

`channel_bottom_share` in
[geometry.py](../../../src/wukong_perception/wukong_perception/geometry.py). wukong
uses it to report a photo that shows less than a third of the bottom as only partly
inspected (`gutter_task`).

## Evaluate your own implementation

```bash
python3 knowledge/skills/channel-bottom-in-view/scripts/evaluate.py --impl my_module:share
```

`share(camera, start, end, outward, lip_top, depth, width)` returns the share of the
bottom in view; the docstring of `scripts/evaluate.py` gives the details. A case passes
within 0.1 of the truth.

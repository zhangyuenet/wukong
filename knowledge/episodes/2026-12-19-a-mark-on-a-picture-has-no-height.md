---
id: 2026-12-19-a-mark-on-a-picture-has-no-height
date: 2026-12-19
kind: validation
topic: telling-things-apart
skills: []
conditions:
  data: simulation (Gazebo Harmonic, ogre1, PX4 SITL), the vehicle's true pose recorded
    alongside; and the same method on ideal depth made from 13 scenes' geometry
  platform: simulated x500, sensor class A+D with the gimbal photo camera; claude-opus-5-5
    for the marks
  sensor: the mark on a photo straight down from 30 m; the heights from the survey's
    scans by a forward and a down depth camera, 10 m range, on a 0.2 m height map
  scene: tree_corner, a main roof with eaves at 5.5 m, a wing and a porch at 2.5 m, a
    spruce over one corner
  phase: after the survey, before the photos are planned
sources:
  commits: []
  runs: [log/eval_m2/20261219-163946, log/eval_m2/20261219-165531,
         log/eval_m2/20261219-171120, log/eval_m2/20261219-162026]
  cases: []
---

# A mark on a picture has no height

## What happened

The model marked the target's roofs on a photo from above within 0.2 m or so, and the
same mark saved on the drone's map was 1.2 m out at the 95th percentile, 1.7 m at most.
The mark was right; the map had put every corner on one level.

## Why

A corner marked on a picture is a ray from the camera, not a place. Where along the ray
it lies depends on the height of the roof there. With every corner on the highest roof's
level, the eaves of a wing 3.7 m lower came out 1 to 1.7 m too near the point below the
camera, the more the further from it.

## What changed

- `outline.measure`: after the survey, every 0.4 m along each side of the outline, a
  line of rays across the mark is followed down into the height map of the scans. The
  roof's height just inside the edge nearest the mark is the side's height there, and a
  corner takes it from the measures within 2.5 m, carried on at their slope, since a
  gable's edge climbs.
- A corner where a low roof meets a higher one becomes two, one on each level.
- A corner nobody measured takes the nearest height along the outline and says it was
  not seen.
- The score compares the saved outline with the scene's own roofs seen from above.

## Evidence

- Three flights in a row, the saved outline's 95th percentile before and after: 1.20 and
  0.50 m, 1.15 and 0.45 m, 1.15 and 0.40 m. 41 of 42 corners measured, none more than
  0.18 m off in height; the one not seen was said to be.
- What is left is mostly the photo's heading, 1.3 to 2.3 degrees off. Turning the mark
  to fit the measured edges was tried on six photos: from 0.10 m better to 0.05 m
  worse, so it was left out.
- The model's 52 outlines of 13 detached scenes (2026-12-18), with depth made from the
  scenes' geometry: 0.40 to 2.00 m before, 0.10 to 0.40 m after, heights within 0.32 m.
- Three rules came from looking at what went wrong on recorded flights:
  - The first version counted a side as measured only where a fall of 1 m was seen past
    the edge. The porch's roof had been scanned in every flight, the ground beside it in
    none (out of range), and the porch kept the main roof's height. A roof that ends
    with nothing measured past it gives its height too.
  - The porch's short side runs on under the main eave, and its height jumps from 2.6 to
    5.7 m along it. Averaged or carried on by slope, that gave 1.6 m and 4.3 m. The
    measures are now taken from the corner up to the first jump.
  - The score said a right corner was 2.7 m off: the scene's truth gives a shed roof an
    overhang at its ends that the model built from it has not.
- The flight does the same as before: 58 decisions of 58 replayed the same.

What it does not show: an outline fit to plan by before the survey, when only the near
side has been measured; real roofs, with gutters full of leaves and real depth noise.

## Lesson

A mark on a picture is a set of rays; give each its own height before measuring with it.
Take the height from the surface just inside the edge, and do not ask to see the drop
beyond it: what lies below an edge is often what the sensor cannot reach. Where the
answer is for a map, score it on the map, against the thing itself and not a summary of
it.

## Correction (2026-12-19)

What was tried on recorded flights was tried on scans most of which had another's pose
(2026-12-19-scan-100-before-scan-11). Tried again on the right ones, the rules and the
decision to leave the fit out stand, with these changes:

- The ground never measured is that before the porch's front edge. Beside the porch, next
  to the main wall, some flights have it.
- On five flights, without the cut at the first jump, the porch's corners at 2.6 m came
  out at 3.4 to 4.3 m where averaged, and on three of the five at 1.8 to 4.5 m where
  carried on by slope. With it no height is more than 0.18 m off.
- Turning the mark to fit the measured edges: on the same six photos still from 0.10 m
  better to 0.05 m worse, and so with the three flights' last photos added. It turned
  them by -1.2 to +0.3 degrees where -1.3 to -2.1 was needed: it does not find the
  photo's heading.

The three flights' own figures and the 13 scenes' do not rest on those scans.

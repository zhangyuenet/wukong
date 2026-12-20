---
id: 2026-12-19-a-survey-laid-out-by-the-part-seen
date: 2026-12-19
kind: fix
topic: planning-on-a-changing-map
skills: []
conditions:
  data: simulation (Gazebo Harmonic, ogre1, PX4 SITL), the vehicle's true pose recorded
    alongside; 15 scenes offline by ray casting, with a faultless mark from the truth
  platform: simulated x500, sensor class A+D with the gimbal photo camera; claude-opus-5-5
    for the marks in Gazebo
  sensor: forward and down depth cameras, 10 m range; a photo straight down from 30 m
  scene: tree_corner, a house 12 m deep with its porch, a neighbour whose roof edge is
    2.5 m from its own, and a spruce over one corner; two_storey, the same house without them
  phase: survey, between judging the house and planning the photos
sources:
  commits: [5f71b89]
  runs: [log/eval_m2/20261219-163946, log/eval_m2/20261219-165531,
         log/eval_m2/20261219-171120, log/eval_m2/20261219-210734,
         log/eval_m2/20261219-212417, log/eval_m2/20261219-214209]
  cases: []
---

# A survey laid out by the part seen so far

## What happened

The drone surveys a house in rings, and worked each ring out again from the house as
measured so far. In three tree_corner flights in a row it chose 4, 2 and 3 stations and
gave each up on the way. In two of the three the report also left out the end of the west
gutter, under the spruce: 3.7 and 4.7 m of it, neither photographed nor said to be
missing.

## Why

From the takeoff point the look round had seen the front 5 m of a house 12 m deep. A ring
8 m outside that part runs behind it through the place where the rest of the house is,
and beside it over the neighbour. Each scan corrected the house a little and moved the
ring, so the stations were chosen on ground the next scan took away. The ring was right
only once the house had been seen from all sides, which is what the ring was for.

The missing gutter is the same fault in the report: it could only list what had been
measured or tried. The west eave was measured 5.2 m long in one of those flights and
10.7 m in another; from inside the measurements the first is just a short eave.

The house's whole outline was known all along. The model had marked it on a photo from
above before the survey began, and it was only saved.

## What changed

- The rings go round the outline and what was measured of the house, together, from the
  first station on (`outline.around`). Measured pieces nearer another building the model
  marked do not count.
- No station is chosen over another marked building or within its margin and the 1.7 m the
  mark may lie off (`HouseTask._marked_others`).
- Each stretch of the outline with no eave along it and no gable seen there is reported as
  not inspected (`outline.unmeasured`).
- What the drone keeps away from only grows: not seen yet counts over the measured
  rectangle and the outline's both.

## Evidence

- Three tree_corner flights in a row in Gazebo: no station given up (4, 2 and 3 before),
  no gutter longer than 0.3 m neither photographed nor named in the report (2 of 3
  before); one passed. The nearest the vehicle came to a
  building was 2.2 to 2.5 m, where it had been 1.7 m; a flight takes about a minute more.
- At first one ring station was given up even so (offline): it had been moved aside to
  the very edge of the neighbour's margin as marked. A place chosen by a mark needs the
  mark's error on top of the margin.
- The right ring lost something the wrong one had found by luck. On two_storey the old
  ring, laid out by the main house before the garage was seen, passed over the garage and
  saw the main eave above it. The new one, 8 m outside the garage, never came within 10 m
  of that eave: 7 m of it were missing from the photos and from the report, since it does
  not lie on the outline. Now roof inside the outline that no scan saw is looked at from
  above it after the rings.
- The first version of that look chose the middle of the unseen roof to stand over. Roof
  not seen may stand as tall as any house, so no way led there, and with pose errors the
  eave was missed again. It now stands beside the unseen part, sees some of it, and goes
  further in.
- Offline all 15 scenes plan without a problem with the target marked from above; with the
  old layout, flown the same way, 13 do. With 2 degrees and 0.1 m of pose error on
  tree_corner, five runs gave up no station (four runs of the old layout: 1 to 5 each);
  two of the five reported a short eave that is not there.

What it does not show: a mark that leaves part of the house out, or takes in a
neighbour, in flight; what a real roof's picture does to the mark. The west gutter's
photos still depend on the viewpoints beside the spruce: none was found for 0.7 m of it
in one flight and 4.7 m in another.

## Lesson

Do not lay out a search by what the search has found so far when something else already
says how large the whole is. Plan by the whole, let measurement correct it, and keep the
two apart where safety is decided: there the whole may only add.

Then compare the two at the end. What was measured cannot tell what is missing from it;
only the outline it was measured against can.

When a layout is put right, look for what the wrong one was finding by accident.

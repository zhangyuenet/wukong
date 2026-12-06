---
id: 2026-12-04-clean-from-a-photo-that-cannot-show-the-bottom
date: 2026-12-04
kind: fix
topic: what-a-view-shows
skills: [channel-bottom-in-view]
conditions:
  data: simulation
  platform: X500 quadcopter, PX4 SITL, Gazebo
  sensor: photo camera fixed level, 69 deg wide; viewpoints from `pathplan.ViewConfig`,
    the gutter 7 to 15 deg below the camera; Claude judging each cropped photo
  scene: basic_below_lip and two_storey_below_lip, the debris of basic and two_storey
    laid flat on the gutter's bottom, 0.02 to 0.09 m thick under a lip 0.13 m above it
  phase: photographing and judging gutter sections
sources:
  commits: []
  runs: [log/eval_m2/20261204-202804/basic, log/eval_m2/20261204-202804/two_storey,
    log/eval_m2/20261204-202804/two_storey_below_lip,
    log/eval_m2/20261204-210533/basic_below_lip]
  cases: []
---

# Clean, from a photo that cannot show the bottom

## What happened

The scene generator can now lay a scene's debris flat on the gutter's bottom, below the
outer lip, as wet leaves and silt lie (`debris: below_lip`), and keep everything else the
same. The current code flew basic, two_storey and their variants on the same day. With
the debris standing above the lip it judged 8 of 8 and 26 of 26 sections right. With the
same debris below the lip it judged 6 of 8 and 19 of 26: every one of the 9 sections with
debris was called clean, and not one was called unclear. A typical finding: "The
gutter's white outer lip runs as a clean, straight line along the roof edge across the
bright section, with nothing sticking up above it against the red roof, and the grey
gutter face below shows no debris."

## Why

The photos could not show the bottom. Every one looked 7 to 15 deg down across the gutter;
the highest piece of debris in each section first shows over the lip from 20 to 40 deg
(`sim/evaluate.py`, `below_lip`). The photo of a section with 1.4 m of debris shows the
roof, the lip's top edge and the gutter's outer face, and nothing else.

The judge was asked whether anything in the section means it needs cleaning, and told that
debris "usually sticks up above its outer lip", and to answer unclear "only when the
gutter itself cannot be seen well enough". The gutter's outer face was seen well, so by
those words the answer was no. Nothing in the pipeline asked whether the photo could show
the part of the gutter where the debris would be. The 25 clean sections were right only
because they were clean; the photos did not show that either.

## What changed

The scene and the score: debris may lie below the lip, and a wrong judgement of such
debris is noted with the angle the photo looked down and the angle the debris needs. The
judgement itself is not changed yet. The viewpoint ladder decided on 2026-12-04
photographs from above with a gimbal camera (level 0), and a level view becomes a
fallback reported as partly inspected, never as clean (OBSTACLE_AVOIDANCE.md, L1).

## Evidence

- `log/eval_m2/20261204-202804`: basic 8 of 8 and two_storey 26 of 26 right, debris
  above the lip.
- The same batch, `two_storey_below_lip`: 19 of 26; the 7 wrong are the 7 sections with
  debris, each judged "no"; seen 9 to 15 deg down, the debris shows from 20 to 40 deg.
  Confidence did not tell them apart: 7 medium and 19 high in all, with clean sections of
  the same gutter medium too.
- `log/eval_m2/20261204-210533/basic_below_lip`: 6 of 8; the 2 wrong are the 2 sections
  with debris, seen 7 and 8 deg down, the debris shows from 33 and 21 deg. (Its first
  flight, in the batch above, lost the vehicle's state and landed: a simulator flake.)

## Lesson

A judge asked whether something is there answers no when the picture cannot show where it
would be. Whether a view can show the thing asked about is a matter of geometry, to be
known before the judgement (the angle into the gutter), and a view that cannot show it may
only report that it did not look, never that the thing is absent.

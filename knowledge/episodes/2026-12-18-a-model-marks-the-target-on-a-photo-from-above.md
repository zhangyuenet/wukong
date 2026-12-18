---
id: 2026-12-18-a-model-marks-the-target-on-a-photo-from-above
date: 2026-12-18
kind: validation
topic: telling-things-apart
skills: []
conditions:
  data: simulation (Gazebo Harmonic, ogre1); photos rendered by a fixed camera looking
    straight down, no flight; 15 public scenes, 5 pictures a scene, each asked twice
    (150 questions)
  platform: none flown; the photo camera's lens (1920 x 1080, 69 degrees across), the
    picture sent at 1568 x 882
  sensor: the photo camera only; no depth
  scene: 13 scenes with a detached house (neighbours 2 m and 2.5 m roof to roof in three
    of them, a spruce over one corner in one), 2 townhouse rows; plain red roofs on
    plain grey ground, one sun
  phase: before any close flying, marking which roofs are the target's
sources:
  commits: []
  runs: [log/outline_check/20261218-153500-claude-claude-opus-5-5]
  cases: []
---

# A model marks the target on a photo from above

## What happened

On `tree_corner` the drone learned the house's outline from depth scans taken beside it,
10 m at a time, and seven pull requests in a row fixed what followed from an outline that
was never whole: survey stations over the neighbour's roof, a wall taken for a tree, eaves
measured short. A search of what others do (docs/references, 2026-12-17) found that every
system fixes the target's boundary before flying close, on a picture from above, and that
an operator draws it. The owner's position is that a model can do the operator's part. This
episode measures that, before anything is built on it.

## Why

The question "does this piece belong to the target?" has no answer in a depth scan of a
wall 3.5 m from another wall. It has one in a picture that shows both roofs whole. The
model had been asked about small pieces in close photos, where it has nothing to go by,
and never the one question an operator answers first.

## What changed

`sim/outline_check.py` renders a photo looking straight down from over each scene's
target, at 18, 30 and 45 m, marks the point below the camera, asks the model for the
outline of the target's roofs in pixel coordinates, and compares it with the truth: the
silhouette of the target's own triangles in the same picture. It reports the distance
between the two outlines in metres at the eave, their overlap, and the share of the
model's outline on another building's roof. Nothing in the flight changed.

## Evidence

`claude-opus-5-5`, two answers a picture.

- Detached houses, the whole house in the picture, from 30 m and 45 m: 52 outlines of
  52 within 0.5 m of the truth; the 95th percentile of the edge error 0.06 to 0.21 m,
  the median 0.07 m. Without the grid drawn on the picture: the same (26 of 26, 0.05 to
  0.23 m).
- No outline of a detached house, in any view, lay on a neighbour's roof (130 answers).
- From 18 m the house fits the picture in 3 scenes of 13, and 12 outlines of 26 left an
  attached garage out: with the roof running off the picture, the garage beside it
  reads as another building.
- From 30 m with the camera 3.6 m off the house's middle: 20 of 26 good; 4 pictures cut
  the roof; 2 left the garage out, and both notes say it might belong.
- Townhouse rows: 2 answers of 20 outlined the one home, 16 the whole row, and 2 pictures
  showed no edge at all. The roofs show no line between homes. The model called the home
  "row" in 2 answers of 20; it was not told what the owner said, since those scenes' maps
  do not carry it.
- The roof's height guessed from the picture: 0.8 m off in the middle case, up to 4.4 m,
  and more than 2 m off in one answer of five.
- Time: 10 s in the middle case, 19 s at the longest.
- The truth had to be the roof's silhouette, not its eave rectangle: a gable's ridge is
  nearer the camera and shows up to a metre further out than the eave below it, and the
  model, rightly, draws what the picture shows.

What it does not show: real roofs. These are plain red on plain ground under one sun,
with one tree over one corner of one house. The drone's own position error, the depth
check of the outline and the flight to the overview are not in it.

## Lesson

Ask a model the question an operator would answer, on the picture an operator would
use: one view that shows the whole target and its neighbours settles what many close
views cannot. Measure it against truth before building on it, and give the truth the
same perspective the picture has. What the picture cannot show (a party wall under one
roof) no model reads from it; that part needs another view.

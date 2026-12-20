---
id: 2026-12-18-the-photo-from-above-in-the-flight
date: 2026-12-18
kind: validation
topic: telling-things-apart
skills: []
conditions:
  data: simulation (Gazebo Harmonic, ogre1, PX4 SITL); eight flights of one scene, the
    vehicle's true pose recorded alongside
  platform: simulated x500, sensor class A+D with the gimbal photo camera (1920 x 1080,
    69 degrees across), the picture sent at 1568 x 882; claude-opus-5-5
  sensor: gimbal camera straight down from 30 m; forward depth camera, 10 m range, for
    the way there
  scene: tree_corner, a two-storey detached house with a one-storey wing and a porch, a
    neighbour's roof 2.5 m from its own, a spruce over one corner; plain red roofs on
    plain ground
  phase: right after the target is found, before the house is judged and surveyed
sources:
  commits: []
  runs: [log/eval_m2/20261218-212141, log/eval_m2/20261218-213813,
         log/eval_m2/20261218-200353, log/eval_m2/20261218-202204]
  cases: []
---

# The photo from above in the flight

## What happened

The model had marked the target on photos from a fixed camera within 0.2 m
(2026-12-18-a-model-marks-the-target-on-a-photo-from-above). Asked the same in the
flight, on the photo the drone itself took from 30 m, its first two outlines were
5 m off. Neither error was the model drawing badly.

## Why

Three causes, found one flight at a time.

- The outline was put in the wrong place. Looking straight down, the gimbal reported a
  roll of -80 degrees for one photo and +59 for the next: at that pitch roll and heading
  are one turn, and the number means nothing. The projection took it at its word, so
  the outline lay turned on the map and the second photo was flown to the wrong side.
- The first photo is never over the middle. The look round from 6 m sees the porch and
  the front, and their middle is 6 m from the roof's. The picture taken there cut the
  roof at the top, and the wing beside it read as another building, as the offline
  measure had shown for pictures off the middle.
- The owner's word was told without what it means. The question said "The owner says
  the home is a detached house". On a picture showing the whole roof the model left
  the one-storey wing out, wrote that it did so "given the owner calls the home
  detached", and that the wing might belong. It took detached to mean nothing attached.

## What changed

- `HouseTask._top_view`: once the target is found, up the open column to 30 m, level
  to above what was seen, each stretch looked along before it is flown, a photo straight
  down, and the model's outline (`outline.py`, the question shared with
  `sim/outline_check.py`). Where the outline is cut by the picture or its middle lies
  more than 2 m from below the drone, the drone moves above that middle and
  photographs again, twice at most. The outline is saved (`outline.json`) and nothing
  is planned by it yet.
- Straight down, the gimbal's roll is taken as zero: the picture's top faces the heading.
- The question says what detached means for the mark: no wall or roof shared with a
  neighbour, so every roof that touches the home's roof is part of the home.
- The altitude limit is 30 m (it was 20 m, and 18 m in the scenes' maps); the scenes'
  truth is the same with it.
- `sim/outline_check.py --flight` scores a flight's marks by the pose the drone
  believed and by its true pose, and the saved outline in plan; `eval_m2.sh` runs it
  after each flight. The recorder keeps the answers, and a replay gets the photos from
  above again (58 decisions of 58 the same on one kept flight).
- Positions 30 m above the house are not counted as places the drone has been, round
  which unseen cells are taken as known.

## Evidence

Eight flights of `tree_corner`, all landed at the takeoff point.

- Two took no photo from above: the flight recorder's wrapper round the classifier did
  not pass the new question on; then the ground was measured 4 cm above the takeoff
  point, and 30 m above it was over the map's limit.
- One with the roll as reported: the truth drawn by that pose lay turned across the
  picture (95th percentile 8.9 m); the same answers with the roll as zero, 4.2 m, the
  wing left out of a picture that cut the roof.
- One with the roll fixed and the question as it was: the picture showed the whole
  roof, the wing was left out (4.5 m), the note said it might belong.
- Four with the question as it now stands: the last outline's 95th percentile 0.25,
  0.43, 0.19 and 0.17 m by the true pose, 0.32, 0.60, 0.34 and 0.27 m by the pose the
  drone believed; none of it on the neighbour's roof. These measure the mark in the
  picture, each roof at its own height.
- The outline as saved on the map, every corner on the level of the building's top as
  seen (6.2 m): 1.2 m at the 95th percentile and 1.6 m at most in the last two
  flights. The wing's and the porch's eaves are at 2.5 m, and placed 3.7 m too high
  they lie too far out from below the camera. A reviewer found that the first score
  never read the saved outline. The believed pose was within
  0.08 m and 2.3 degrees of the true one in all 15 photos of the six flights that took
  any; the heading was 1.3 to 2.3 degrees off, always the same way.
- Of those four flights' first photos, which cut the roof, one outline took in the
  neighbour's roof as "touching" (29% of it on the neighbour). The photo after it,
  showing the roof whole, did not.
- Asked again about the three earlier pictures and the one whole one with the new
  wording, three times each: the whole picture 3 of 3 within 0.41 m; the cut ones mixed.
- Offline, the three scenes whose maps carry the owner's word, with the new wording:
  6 of 6 from 30 m within 0.22 m, none on a neighbour.
- The overview took about two minutes of a flight, with two or three questions of 10
  to 21 s.
- The flights' scores: 2 of 8 passed (one of them with a photo from above). The
  failures were the scene's known ones, the west gutter beside the neighbour missed or
  not explained and high ring stations skipped; before this the scene passed 2 of 13.

What it does not show: an outline fit to plan by (its corners need their heights from
depth first); that the survey is unchanged by the overview (six flights with
it cannot tell 1 pass in 6 from 2 in 13); the drift between the overview and the close
flight; any scene but this one; real roofs.

## Lesson

A model's answer in a flight goes wrong at the joints round it before it goes wrong in
the model: a sensor reading used where it has no meaning, a picture taken from where
the look round happened to see, an owner's word passed on without what it implies.
When the model says why it decided as it did, read that first: here its note named the
wording. And an outline is to be taken only from a picture that shows the target whole.

## Correction (2026-12-19)

The wing's and the porch's corners, placed 3.7 m too high, lay too *near* the point below
the camera, not too far out: the higher the plane, the sooner the ray meets it. The sizes
of the errors stand, measured against the truth's footprints; against the scene's own
roofs they are 1.2 m at the 95th percentile and 1.6 to 1.7 m at most. Since 2026-12-19
each corner has its own height (2026-12-19-a-mark-on-a-picture-has-no-height).

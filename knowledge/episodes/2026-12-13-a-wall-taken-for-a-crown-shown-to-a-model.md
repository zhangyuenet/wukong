---
id: 2026-12-13-a-wall-taken-for-a-crown-shown-to-a-model
date: 2026-12-13
kind: fix
topic: telling-things-apart
skills: []
conditions:
  data: simulation (Gazebo flights' recorded decisions, replayed; then flown), and offline
    (sim/mission_check.py) on the public scenes and the owner's scene
  platform: X500 quadcopter, a forward and a down-looking depth camera and a gimbal camera
    (class A+D), PX4 SITL, Gazebo; the model claude-opus-5-5
  sensor: depth scans and frames in flight, 10 m range, no noise, 0.2 m height-map
    cells; a site prior from the town's open airborne lidar, placed by the scans within
    1.0 to 1.4 m; the gimbal camera's photo, 1568 pixels wide as sent
  scene: the owner's house (private); neighbours' houses about 3 m across the side
    yards, their walls and eaves seen from the side on the way to the high ring
  phase: surveying (the high ring, the ways to it, the roof ring)
sources:
  commits: []
  runs: [log/eval_m2/20261212-165651/owner_home, log/eval_m2/20261213-100843/owner_home,
    log/eval_m2/20261212-131744/owner_home, log/eval_m2/20261212-120757/owner_home,
    log/eval_m2/20261212-214553/owner_home, log/eval_m2/20261213-005405/owner_home,
    log/eval_m2/20261213-010702/owner_home, log/eval_m2/20261213-095726/owner_home,
    log/eval_m2/20261213-101517/owner_home,
    log/eval_m2/20261213-152512/owner_home, log/eval_m2/20261213-154011/owner_home,
    log/eval_m2/20261213-155315/owner_home, log/eval_m2/20261213-173855/owner_home,
    log/eval_m2/20261213-175136/owner_home, log/eval_m2/20261213-180252/owner_home,
    log/eval_m2/20261213-181249/owner_home, log/eval_m2/20261213-183124/owner_home,
    log/eval_m2/20261213-184558/owner_home, log/eval_m2/20261213-222237/owner_home,
    log/eval_m2/20261213-224113/owner_home, log/eval_m2/20261213-225523/owner_home,
    log/eval_m2/20261213-232223/owner_home, log/eval_m2/20261213-233419/owner_home,
    log/eval_m2/20261213-234453/owner_home,
    log/engine_check/20261213-145316-claude-claude-opus-5-5]
  cases: []
---

# A wall taken for a crown, shown to a model

## What happened

Two flights over the owner's house held at the back of the house (`20261212-165651`,
`20261213-100843`). From the way to the high ring the drone saw a neighbour's wall and
eave from the side: 64 cells, about 2.6 m², tops 1.8 m to 6.1 m. The frozen rules that
tell a roof from a crown made it a bare crown. Its 4.5 m margin closed every way on and
the way home. More often such a piece cost a survey station: 20 kept flights skipped a
high ring station.

## Why

The site prior has that house. A measured piece counts as the prior's building, with a
building's 2 m, only when two things hold (`prior.agreed_pieces`, the previous episode):

- 90% of the piece lies on the building at some shift of the prior within its claim;
- the piece holds positive support: half a square metre of roof measured as the prior
  gives it, on the building's inner cells.

This piece passed the first test: at the placement 38% to 58% of it lay on the building,
and at a shift of about 0.25 m to 0.5 m south and 1.25 m west, all of it did. It failed
the second, because a wall seen from the side shows none of its roof. That support is
what keeps a tree standing by a wall a tree (Codex, PR 20), so it cannot be dropped. And
no new rule that tells a wall from a tree may be written (frozen 2026-12-04, decision 18).
Geometry alone could not tell this wall from a tree beside it.

An upper bound came first: the skipping flights replayed with the support waived, as if
a model had confirmed every such piece. 9 of 11 then went on to high ring station 1, and
`-100843`'s decision 8 went on instead of holding. Such pieces were few, 2 to 4 a
flight, every one on a building of the scene, 3.6 m to 9.6 m from the drone when first
seen. The public scenes with a prior had none.

## What changed

The drone asks a model, and the model's word is only the missing support:

- **What to show** (`HouseTask._look_candidates`): what the prior would take for its
  building if it held positive support, and does not. The test is `agreed_pieces` run
  twice, with every cell confirmed and with only those the model has confirmed. Pieces
  within 2 m of each other are one look, if they hold 0.5 m² together; a piece half
  looked at already is not shown again.
- **When** (`HouseTask._look`): before a survey decision (a station's step, or going on
  along a queue of stations). It takes the nearest such group within 10 m and in sight,
  that is, with nothing in the height map above the line to half its cells. The drone
  turns to it where it hovers, takes a gimbal photo pitched at its centre, and decides
  after the answer. Six looks at most a flight.
- **How to ask** (`classify.outline`, `WhatIsIt`): the cells in the picture
  (`classify.in_photo`) and in sight from where it was taken are projected into the
  photo with the gimbal pose; if they hold 0.5 m², the photo gets their outline, grown 14 pixels, and a dot
  on each cell. The model answers building, tree, other or cannot tell, with a
  confidence. The prompt says to answer building only if all of what the dots mark is
  part of a building, and tree if any of it is a tree or shrub.
- **What it counts for** (`agreed_pieces(confirmed=...)`): only building, said with
  medium or high confidence, counts, and only for the cells shown; the rest of the
  group is looked at, not confirmed. Then the cells count as positive support, at any
  height, and a piece most of whose cells the model called a building holds support
  whatever its size. The 90% whole-piece test still decides, so the answer narrows
  nothing by itself: a tree the model took for a building must still lie on the prior's
  building as a whole.
- **Checked**: each answer is recorded and replayed. `sim/evaluate.py` scores it against
  the scene's footprints, grown by 0.5 m (`LOOK WRONG`). The question is a seventh group
  of the engine checks (`sim/engine_cases/cases.yaml`, `look`): three neighbours' walls,
  eaves and gables, and a bare tree in two scenes and a narrow conifer by a wall, all in
  public scenes, outlined from the scenes' truth on their overview photos.

The first version looked at single pieces of 0.5 m² or more, and only roof support
counted toward the half square metre. Three flights with it (below) were right in every
answer, but in each of them main's code would also have gone on. Replays then showed
that it missed the held flight's wall: seen along it, at decision 8, the wall came in
five pieces of 0.2 m² to 0.8 m², 1.4 m to 1.6 m apart. Pieces under 0.5 m² could never
hold the support, however much of them the model confirmed. The one big enough was not
in sight. The upper bound had hidden this: waiving the support waived its size too.
Joining the pieces and letting the model's word stand for the support whatever the size
is the second version.

Review of the second version found that the answer counted for the whole group, though
the model sees only what is drawn in the picture: a piece joined from 2 m away but
outside the picture, or hidden, a tree by the wall perhaps, was confirmed with the rest.
In the six flights flown with it, 7 of the 20 looks had 10% to 37% of their cells out of
the picture or out of sight, and confirmed them all; every answer was still right. Now
the answer counts only for the cells shown, and the model is asked when those hold
0.5 m², not when they are half of the group: once only shown cells count, half protects
nothing, and a big piece near the drone may not fit in the picture (in the replay of
`20261213-005405`, half of an 8.2 m² piece 2.5 m off). Replayed with this, every
decision of the six flights is as flown, and the 20 replays below give the same result.

The second review found two more holes. The answer was kept for a cell's place, not for
what stood there: branches measured over the wall after its look would have taken the
wall's answer. Now each cell keeps the height it was photographed at, and the answer
holds while the cell's measured top stays within 0.3 m of it; past that, the cell is
looked at again. Measured across the six flights, most confirmed cells kept their top,
but about one in eight moved more than 0.3 m, up or down: the same cell measured higher
as more of the wall came in, or the next cell over, taken in by the 0.2 m reach across
that the grid, moving by some centimetres between decisions, needs. What the frames on
the way measured over looked-at cells stood 1.5 m to 5 m higher, every time. In `20261213-183124` the wall of
its second look later measured 4 m to 5.6 m where it had been photographed at 2.2 m to
3.1 m, and the drone would have looked at it again at decision 18: replayed, that
flight goes otherwise from there, so it no longer stands for this code, and three
flights were flown again (below). Changed cells still joined to confirmed ones and under
a tenth of the piece are taken with it, as with roof support (`agreed_pieces`' 90%).
The other hole was the truth offline and in the evaluator: a point within 0.5 m of a
footprint was a building's whatever its height, and a tree's branches by a wall were
the wall. Now a building's point is also no higher than 0.5 m over its top and more
than 0.3 m from every tree's box (`classify.on_buildings`), and the evaluator uses the
same. Rescored by it, the 31 looks of the nine flights are still right.

Flown with these fixes, two of five flights hovered for a photo they could not ask
about: a piece was chosen with half of it in sight, as before, but the half was under
0.5 m² (`20261213-225523`: 0.56 m², 14 cells, 7 in sight). Now a piece is chosen only if
the photo as planned, aimed at its middle, would show 0.5 m² of it in sight and in the
picture, what the question then needs.

## Evidence

- **Replays of the 20 flights that skipped a high ring station**, each piece the look
  would choose answered at once by the scene's truth, against the same code with no
  look. 10 of them replay without looks exactly as flown through 12 decisions:
  - the first version kept the station in 4 (`20261213-005405`, `-010702`, `-095726`,
    `-101517`);
  - the second version keeps it in 6, the held `-100843` among them: its decision 8 now
    goes on to high ring station 1. The sixth is `20261212-131744`;
  - in 2 (`20261212-165651`, `-213531`) no bare crown lay on a building at the skip: the
    station was lost for other reasons. `-165651` held later, at decision 12; that
    replay stops at decision 9, where it takes depth frames at other times, so whether
    it would still hold is not known;
  - in 2 the piece in the way was not shown: in `20261212-120757` it was seen only in
    the frames taken on the way, which the look does not consider, and in `-214553`
    pieces of 0.2 m² and 0.3 m² stood alone, more than 2 m from any other.

  Of the 10 that replay otherwise, two more (`20261210-185712`, `20261212-090945`) no
  longer skip. Every piece answered in these replays lay on a building.
- **Engine checks**, claude-opus-5-5, three rounds:
  - the six looks, 18 of 18 right, 2 s median, 5 s slowest; the conifer by the wall
    was answered tree with medium confidence each time;
  - all 117 checks right and in time.
- **Offline**, the 15 public scenes plan line for line as on main, with either version.
  No look was taken: no piece qualified. On the owner's scene the truth answered three
  looks, all at buildings, and the survey came out as on main's code, 13 stations and the
  same eaves. Main's code reaches high ring station 1 there too, since offline the wall
  is not in the way.
- **In Gazebo, the first version**, three owner flights in a row (`20261213-152512`,
  `-154011`, `-155315`):
  - 3, 4 and 4 looks; the model called all 11 a building (8 high, 3 medium confidence),
    and all 11 lay on the scene's buildings: 8 on the east neighbour's house and its
    back wing, 2 on the owner's own roof edge, 1 on the west neighbour. They were
    0.6 m² to 5.6 m², 1.8 m to 7.0 m from the drone. The model's notes named what the
    dots fell on (a roof's eave, a gutter, a wall, a window) and said no foliage was
    inside the outline;
  - a look cost 10 s to 18 s of hovering: 5 s to 8 s to turn and take the photo, then
    5 s to 10 s for the answer and the decision after it;
  - replayed decision by decision, every one the same as flown, no bare crown cell lay
    within 0.5 m of a building of the scene at any decision; no survey station was
    skipped and none held; no margin was broken; each came back to the takeoff point,
    with 22 of 27, 22 of 28 and 20 of 25 reported sections right;
  - but replayed on main's code, all three would also have gone on at the decision
    where they first looked: the wall was not in the way;
  - in the third the high ring stood nowhere. After a look across the roof the measured
    house grew, and every high ring spot, set out from the house, then lay in the
    prior's woods, the neighbours' houses or the unseen part of the house. Main's code
    would have dropped that look across the roof, the way there being steeper than the
    camera had seen ahead, and flown to a high ring station: turning to the piece had
    shown the camera more. The ring growing out of reach is older than this change.
- **In Gazebo, the second version**, every flight in order:
  - `20261213-173855`: 2 looks, both right. High ring station 1 was skipped: its spot lay
    in the margin of the prior's trees once the prior was placed again (replayed). At
    decisions 11 to 13, 5 cells seen only in flight on a neighbour's shed stayed a bare
    crown; nothing was skipped there. Back at the takeoff point, 19 of 24 right.
  - `-175136`: 4 looks, all right, one at a neighbour's shed; no bare crown on a
    building at any decision; no station skipped; back, 22 of 26 right.
  - `-180252`: 2 looks, both right. The high ring stood nowhere: its spots lay in the
    prior's trees and buildings and in the margins of real bare trees (replayed). Then
    the virtual machine stalled, a replay of the previous flight running beside it, the
    vehicle state was lost for 3.3 s, and PX4 landed where the drone was, on the roof:
    NOT BACK. It breaks the streak.
  - Then three in a row, none stalled, each back at the takeoff point, with no margin
    broken (`20261213-181249`, `-183124`, `-184558`):
    - 2, 6 and 4 looks, all 12 answered building (7 high, 5 medium confidence) and all
      on buildings: the east neighbour's house, garage, back wing and shed, and the
      owner's own roof. Some looks joined pieces of two parts of the neighbour's house;
    - replayed decision by decision, every one the same as flown. No bare crown lay on a
      building at any decision but one: at `-181249`'s last survey decision, 64 cells of
      the neighbour's shed, which cost nothing there. No survey station was skipped for
      a crown on a building, and none held;
    - in the first two the high ring stood nowhere, as in the first version's third
      flight: after a look across the roof the ring's spots lay in the prior's trees and
      buildings and in the margins of real bare trees. Main's code, replayed, makes the
      same moves at the decision where they first looked;
    - in the third a roof ring station was skipped: once the prior was placed again its
      spot lay in the margin of the prior's trees;
    - 21 of 28, 20 of 28 and 15 of 20 reported sections right. The problems were the
      known ones: the pavilion, the canopy's end, the small gutters at the gap, a gable
      end taken for an eave; in `-183124` 0.55 m of the front gap's gutter end, with a
      pile of leaves.
- **In Gazebo, after the second review** (heights kept, the truth telling trees by a
  wall), every flight in order:
  - `20261213-220311`: 5 looks, all right; no station skipped; at its last two
    decisions 62 cells of a neighbour's corner were a bare crown, which the prior could
    not take whole even with every cell confirmed, so no look; it cost nothing. 19 of 25
    right. Its record was removed by the log cleanup before it was marked to keep.
  - `-221801`: the model judged the house a townhouse unit, with low confidence, and the
    survey stood nowhere; 1 look, right. It tests nothing here and is not counted; its
    record went the same way.
  - `-222237`: 6 looks, all right; no station skipped; 17 of 24.
  - `-224113` and `-225523`: 5 and 2 looks right, and one each photographed but not
    asked, too little of it in sight (above); 18 of 23 and 23 of 29. The fix that
    followed makes them go otherwise from those looks on.
  - Then, with that fix, three in a row, each back at the takeoff point, with no margin
    broken (`20261213-232223`, `-233419`, `-234453`):
    - 3, 3 and 5 looks, all 11 answered building, and all on buildings; one said with
      low confidence was not taken;
    - replayed decision by decision, every one as flown. In `-232223` the high ring had
      no station to fly to, and no bare crown lay on a building at any decision. In
      `-233419` high ring station 1 was skipped: its spot lay in the margin of the
      prior's trees. In `-234453`, at one decision, 29 cells of the back neighbour's
      wall were a bare crown; the drone backed out of that margin and went on, nothing
      skipped;
    - 21 of 25, 20 of 27 and 15 of 23 reported sections right; in `-234453` the front
      gap's gutter was photographed from the side and 0.75 m of its end, with leaves,
      was missed.
- New tests:
  - `test_prior.py`: the owner's wall, with the model's word, is the prior's building
    where it lies as a whole, and so is a piece of it too small to hold the evidence.
    A piece is photographed and asked about, and a building answer narrows its margin.
    Pieces of a wall 1.4 m apart are one look. A tree answer, or building with low
    confidence, leaves it. No look at a piece too far, hidden, or with no gimbal camera.
  - `test_classify.py`: the outline on a gimbal photo, the question asked, and the
    truth's answer offline.
  - `test_replay.py`: answers given back in order, failures too.
  - `sim/test_evaluate.py`: each look scored against the scene.
  - `sim/test_engine_check.py`: the look cases, and a building said with low confidence
    not taken.
  - After review: the answer holds only for the cells the photo shows; no photo when
    the photo as planned would show too little; branches measured over two pieces of
    the wall after the look take them out of it and make them asked again; the truth,
    and the evaluator, call a tree by a wall, or what stands over the roof, not a
    building's; `classify.in_photo`.

## Lesson

When measured geometry cannot tell two things apart and no new rule may be written, a
model can supply the one piece of evidence missing, while a geometric test that already
exists still makes the call. Choose what to show it from the geometry: only what that
test would accept with the evidence. Show it from the robot's own camera, with the
thing outlined. Record and score every answer against the truth, so that its error is
measured, not assumed. Keep an answer for exactly what was shown: the cells in the
picture, in sight, at the heights photographed. What is measured there later is a new
question.

A fix that removes a blocker must be shown where the blocker would have acted. Flights
in which the old code would also have passed show that the fix does no harm, not that it
works: replay each of them on the old code to know which kind it is. And an upper bound
that waives a condition wholesale may waive a second one with it; replay the fix itself,
as it chooses, before trusting the bound.

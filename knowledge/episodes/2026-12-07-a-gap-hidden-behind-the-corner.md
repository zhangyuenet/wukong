---
id: 2026-12-07-a-gap-hidden-behind-the-corner
date: 2026-12-07
kind: fix
topic: what-a-view-shows
skills: []
conditions:
  data: simulation (Gazebo flights' overview photos, each asked again offline)
  platform: X500 quadcopter, a forward and a down-looking depth camera and a gimbal camera
    (class A+D), PX4 SITL, Gazebo
  sensor: the overview photos (the forward photo camera, level, 69 deg wide), from the
    open column above the takeoff point, 2.5 to 3.3 m up; Claude judging what kind of
    house it is
  scene: two_storey, close_neighbours (neighbours 3 m off both sides), row_end,
    row_middle, basic, tree_front
  phase: judging what kind of house it is, before the survey
sources:
  commits: []
  runs: [log/eval_m2/20261207-180531, log/eval_m2/20261207-192639,
    log/eval_m2/20261207-195928]
  cases: []
---

# A gap hidden behind the corner

## What happened

A house as tall as the drone used to be photographed from where the drone had found it,
3 m on from the takeoff point and 6 m up: two_storey's ground floor fell below the
picture, and the photo was judged one storey 12 times in 31 (2026-12-06). The overview
now always comes back into the open column above the takeoff point and goes down until
the bottom of the picture meets the ground a metre in front of the house. And one photo,
69 deg wide, holds about 12 m of a front 9 m off, less than a house and its garage: the
drone now turns on the spot and takes three, straight at the house and turned 59 deg left
and right (10 deg of overlap, 187 deg in all). Each carries the ruler where it falls on
the building, the straight one the red line, and the model is told how they were taken,
"so that together they show the whole building and what lies beyond its ends".

In Gazebo two_storey was judged detached, two storeys, with high confidence. But
close_neighbours, judged detached in each of its six flights of 2026-12-05 and -06, was
judged a townhouse row, a middle unit: "its walls meet the grey home on the left and the
dark brown home on the right, whose roofs and gutters continue into it". The owner's
answer, detached, stood over it, as the scene gives it.

## Why

From in front of the house the 3 m gaps lie behind its own corners: a line of sight into
a gap, more than a few metres past the front, passes through the house. Beside each
corner shows the neighbour's side wall, running back from the street, and in the photos
turned aside it seems to run into the corner, its gutter into the house's. The prompt's
words sent the model to look beyond the ends, and there it found walls that seemed to
meet. The single photo had never been sure: asked 10 times with the earlier prompt, the
straight photo of this flight was judged detached 6 times, that of 2026-12-06's flight 4
times; with the new prompt, alone or with the turned ones, never.

## What changed

The prompt says what the viewpoint cannot show (`classify.SYSTEM_PROMPT`): "From one
spot a gap between two buildings can hide behind a corner: a neighbour's side wall,
running back from the street, then seems to meet the house's corner. Homes in a row are
joined along one front, in line with each other." The owner's answer still stands over
the judgement where the map gives it.

## Evidence

- The flight's own photos (`log/eval_m2/20261207-180531`), asked 6 times each with the
  prompt before and after the sentence: close_neighbours townhouse 6 of 6, then detached
  6 of 6; row_end and row_middle townhouse 6 of 6 both ways, the unit read off the ruler
  within 0.1 m alike (row_end -1.2 to 5.0 m, an end unit; row_middle 3.3 to 9.85 m, five
  homes); two_storey, basic and tree_front detached 6 of 6 both ways, the storeys right.
- In that evaluation every overview was taken above the takeoff point, 2.5 to 3.3 m up,
  and all seven judgements but close_neighbours' were right on the first ask.
- In Gazebo with the sentence (`20261207-192639`, `-195928`, five flights): tree_corner
  and rotated, twice, judged detached by the model. close_neighbours once detached: "sits
  forward of the grey and brown neighbours, whose ... walls only seem to meet its corners
  from this viewpoint"; and once a townhouse row, "joined with their fronts in line", the
  owner's answer then standing. Asked 30 times after, that flight's photos were judged
  detached every time. Which model answered in flight was not logged; an answer from the
  server's fallback model now is (`llm.parse`).

## Lesson

Turning to show more brings in more cues, and more illusions: from one spot nothing
behind the house's own corners is in view, and walls that run back from the street seem
to meet them. Tell the model what the viewpoint cannot show, and measure a judgement by
asking again about the flight's own photos: six flights judged right can be a coin that
fell well.

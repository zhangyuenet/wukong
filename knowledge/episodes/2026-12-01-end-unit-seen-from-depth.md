---
id: 2026-12-01-end-unit-seen-from-depth
date: 2026-12-01
kind: fix
topic: what-a-view-shows
skills: []
conditions:
  data: simulation (Gazebo run, offline mission check)
  platform: X500 quadcopter, PX4 SITL; sensor class A (one level, forward-looking camera)
  sensor: forward-looking depth camera, level, 10 m depth range; the overview photo judged
    by Claude
  scene: row_end (end unit of a four-unit townhouse row)
  phase: discovery, the overview photo judged for the kind of house; then the survey
sources:
  commits: []
  runs: [log/eval_m2/20261130-230746/row_end, log/eval_m2/20261201-092324/row_end,
    log/eval_m2/20261201-095316/row_end, log/eval_m2/20261201-093232]
  cases: []
---

# A side wall in shadow was taken for another home

## What happened

Before the survey, the drone photographs the house, draws a ruler along its front, and
asks Claude what kind of house it is. For a townhouse row, Claude also reads where the
home in front begins and ends, and whether it is at an end of the row. An end unit has a
gutter on its side too, so the survey goes round that end. At a party wall the survey
stops, and the row is taken to go on past what has been seen.

On `row_end` at 10 m, the end unit was judged a middle unit, with "a dark-walled home to
the right". That wall was the unit's own side wall, in shadow, round the corner, and the
unit's east end was read 1.4 m short. The row was taken to go on past its east end, and
the stations there fell in the space kept for the unseen rest of the row. Only 3.3 m of
the 11 m east gutter was measured, and most of it was never photographed.

Of the 52 row judgements kept from Gazebo runs, this was the only wrong one: 1 of 26 on
`row_end`, none of 26 on `row_middle`.

## Why

Middle or end was read from the photo alone, though depth had measured it. The drone
found the house from east of its end. Before the photo, its rays had crossed the space just
past that end, 1.5 to 3 m above the ground. A row that went on would have stopped them.

A first version of the check, made offline, did not fire at the photo in Gazebo. There, the
part of the row seen at the photo was 6.6 m deep and only 5.8 m wide. Its longer side ran
across the row, so the check looked at the front and the back instead of the ends. Offline
the same part came out 6.6 m wide and 5.8 m deep, so the mistake did not show. The unit's
ends lie on the ruler, along the front; that, not the longer side, is the row's direction.

## What changed

Depth now checks a "middle unit" answer:
- The row ends at one end of the outline seen if, over most of the strip just past that
  end (0.5 to 2 m past it, across the row), rays crossed lower than any home stands
  (2.5 m above the ground), or the ground was seen.
- A ray under something seen standing does not count, as through a gateway.
- If the home read from the photo ends within 3 m of such an end, it is the end unit,
  whatever the photo said. No home is that narrow.
- The ends are taken along the ruler, the line through the unit's ends.
- The check runs at the photo and at every survey step. It only turns a middle unit into
  an end unit, never back, and the report says so.

To fly the same judgement again, `run_task --house-answer` gives a recorded answer instead
of asking. The one above is `sim/answers/row_end_judged_middle.json`.

## Evidence

Unit tests:
- A row whose east end the drone looked past, read as a middle unit ending 2 m short of it,
  becomes the end unit. So does a row seen deeper than wide.
- It stays a middle unit with nothing seen past the end, or with 6.5 m between them.
- An end seen only later in the survey still counts.
- Rays under something seen standing do not count.

Offline, with the photo answered as Claude did (a middle unit, its east end 1.5 m short):
- Before, the east gutter was not surveyed at all.
- Now the unit is an end unit from the photo on, at 10 m and at 18.5 m, and all gutters
  are found.
- In `row_middle`, at most 20% of the strips past the ends were seen low, and the unit's
  ends were 4 to 14 m from them.
- All twelve runs (six scenarios, two ranges) give the same results and distances as
  before.

Gazebo, 10 m, with the recorded answer:
- First version (`log/eval_m2/20261201-092324`): not at the photo, as above, but at a later
  survey step: "an end unit after all: depth shows the row ending 1.4 m past it, at its
  east end". The east gutter was measured 11.4 m long; 11/11 sections right, no problems.
- Along the ruler (`log/eval_m2/20261201-095316`): an end unit at the photo, before the
  first station ("ending 1.3 m past it"). The east gutter was measured 11.5 m long; 11/11
  sections right, no problems.

Gazebo, 10 m, with Claude judging (`log/eval_m2/20261201-093232`): `row_end` 10/10, judged
an end unit; `row_middle` 8/8, still a middle unit.

## Lesson

A model's reading of a photo is one witness. When the drone has measured the same fact,
here whether anything stands past the end of the building, check the reading against the
measurement and let the measurement decide. Keep the check one-way, to what the
measurement can prove: free space past an end proves an end, but nothing seen proves that
a row goes on. Take directions from the reading being checked (here, along the ruler), not
from a shape fitted to a part of the building.

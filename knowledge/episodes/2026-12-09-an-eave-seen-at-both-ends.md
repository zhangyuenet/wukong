---
id: 2026-12-09-an-eave-seen-at-both-ends
date: 2026-12-09
kind: fix
topic: eave-measurement
skills: []
conditions:
  data: simulation, offline (sim/mission_check.py, the decisions recorded and replayed)
    and Gazebo (one run, its decisions replayed)
  platform: ideal vehicle, sensor class A+D
  sensor: the survey's depth scans, 10 m range, no noise, merged into a height map of
    0.2 m cells
  scene: driveway (two_storey's house, a garage against the main block's east wall,
    its roof 1.1 to 3.0 m below the main eave)
  phase: measuring the eaves after the survey
sources:
  commits: []
  runs: [log/eval_m2/20261209-122845/driveway,
    log/eval_m2/20261209-132756/driveway]
  cases: []
---

# An eave seen at both ends

## What happened

Leaving the driveway's narrow column could now reach four high ring stations it had
skipped (the episode of the same day). The flight was better for it, and the
evaluation failed: the main block's east eave, 10 m over the garage, came out as two
pieces, 3.6 m and 2.0 m, 4.6 m apart; the gutter between them was never photographed
(4.2 m missed), and the short piece was counted as an extra eave. The flight before the
change measured it whole. In Gazebo the same gutter has been missed before, 3.3 m of it
(two_storey) and 6.65 m (driveway, 2026-12-08).

## Why

Replayed to the end of the survey, the height map had nothing at all on the main roof's
last 1.4 m along the gap, nor on the garage roof under it. The high ring keeps its
distance from the whole building, garage included: on the east side its stations stood
about 8 m out from the garage's wall and 13 to 14 m from the main eave, past the depth
camera's 10 m. The roof ring goes above the roof only where no high ring station faced
the outline's edge, and the outline's east edge is the garage's, which they did face.
Before the change, with four high ring stations skipped, the roof ring stood at three
places, not two, and the eave came out whole: coverage by luck. `_merge_collinear`
joins pieces of an eave up to 3 m apart; `runs_on` follows an eave past its end across
up to 2 m not seen.

## What changed

- Two pieces on one line at one height, more than 3 m and at most 10 m apart, are one
  eave where nothing seen between them says otherwise (`heightmap._join_hidden`): walked
  from one to the other as `runs_on` walks, the roof at the eave's height or nothing
  seen, however long, and nothing as high a metre out. Seen at both ends, the gutter is
  more likely to run on than past one end, where `runs_on` stops after 2 m.
- `runs_on` now stops at a wing in front also where the line itself is not seen.
- In Gazebo the pieces stayed two: walking from one, on a single 0.2 m row only the
  garage's ridge was seen on the line, under the overhang, and the eave's height again
  just past it. `runs_on` now walks on across something lower for up to 0.6 m when the
  roof at the eave's height is seen again past it; for longer, or anything taller, it
  stops as before. The ground seen past a corner goes on for more than that.

## Evidence

- Replayed to the end of the survey, the same flight now measures the east eave 10.4 m
  long, from corner to corner (the truth: 10 m between the walls, the overhang past
  them), and its six other eaves as before, to 0.1 m.
- A unit test on a height map like it, the strip unseen: the pieces join in either order and
  either direction; they do not when the ground is seen between them, a part as high as
  the eave stands a metre in front, they lie further apart than the reach, at heights
  0.6 m apart, or a metre apart across the line. With the garage's ridge seen on the
  line between them for 0.4 m they join; for a metre they do not (without the change,
  not for 0.4 m either).
- Gazebo (`log/eval_m2/20261209-122845`): the east eave came out in two pieces again,
  3.6 m and 2.2 m, and 0.6 m of its gutter was missed. Its decisions replayed to the
  end of the survey, the two pieces are now one, 10.4 m. The next run
  (`log/eval_m2/20261209-132756`) measured it whole, 10.3 m.
- Offline, the 15 public scenes: 13 fly and measure exactly as before (one of them,
  basic_snow, refuses to take off), row_end flies otherwise and measures the same three
  eaves, and driveway passes, 26 photos, as before the narrow column's change. Walking
  across what is under the overhang changes none of them, nor the owner's scene.

## Lesson

Coverage that depends on which stations happened to be skipped is not coverage: a
change that made the flight better took away a view the eave relied on. Where the
survey's plan cannot show a stretch, the measurement has to say what the stretch's two
ends imply, and the next step is a survey that plans from what it has not seen yet,
not from the outline it faced.

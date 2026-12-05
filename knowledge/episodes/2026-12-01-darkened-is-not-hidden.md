---
id: 2026-12-01-darkened-is-not-hidden
date: 2026-12-01
kind: fix
topic: what-a-view-shows
skills: []
conditions:
  data: simulation (Gazebo run), the photo judged by Claude
  platform: X500 quadcopter, PX4 SITL; photos from the forward camera, 1920x1080
  sensor: forward-looking RGB camera; the gutter seen from about 4.5 m, slightly above
  scene: row_middle (middle unit of a five-unit townhouse row), the north side, in shade
  phase: inspection, a close-up judged after the flight
sources:
  commits: []
  runs: [log/eval_m2/20261201-114002/row_middle, log/eval_m2/20261201-121700]
  cases: []
---

# Darkened was not hidden

## What happened

Each gutter segment's photo is cropped to the segment, with a narrow strip of the
neighbouring segments either side, darkened. Claude is told to judge only the bright part.
In a townhouse row the segment at a party wall is photographed 1.5 m past it, so that the
boundary between the homes is in the picture. Claude first finds that boundary, and only
the home's side is left bright.

On `row_middle`, the home's side of north gutter segment 1 was 0.35 m of a 2.4 m segment.
The crop was 84% the neighbour's, darkened, with their debris 1.2 m past the boundary.
Claude found the boundary, said only this home's side was judged, and still answered that
the segment needed cleaning, because of "a dark brown block" in the darkened part.

## Why

The crop kept the whole segment however little of it was judged, so the darkened part
could take up most of the picture. The north side was in shade, and the darkened part
was not much darker than the bright part. Asked again, Claude ignored the block in four of
four tries. The mistake is rare, but nothing stopped it.

## What changed

The picture judged is cut to the judged columns, with the same strip of context either
side as for any segment (8% of the segment's width). What lies past the boundary is not
in the picture at all. A segment judged whole is cropped as before.

## Evidence

A unit test: a boundary seen at 85% across leaves a crop of the judged 15% and the two
strips, where it was the whole segment before (fails before the change).

The Gazebo close-up again, with the boundary as found in flight: the new crop is 246 px wide
and shows no debris; Claude answered "no" four times of four. The old crop, asked four
times, also gave "no" each time, naming the block as outside the bright part: the flight's
"yes" was a rare slip.

Gazebo at 10 m afterwards, with Claude judging: `row_middle` 8/8 and `row_end` 11/11.
Six close-ups were cut at a boundary seen, judged on 166 to 566 px; each crop was 122 to
148 px wider than that, and each was judged right. One was the same segment, this time
with nothing of the neighbour's in view.

## Lesson

To keep a vision model from judging something, leave it out of the picture. Marking it as
"not this" (darkened, outlined, described in the prompt) works most of the time, and the
rest of the time the model reports it anyway. Keep only as much context as the model needs
to find the thing it judges.

---
id: 2026-12-09-looking-where-nothing-was-seen
date: 2026-12-09
kind: fix
topic: eave-measurement
skills: []
conditions:
  data: simulation, Gazebo (driveway, its decisions replayed) and offline
    (sim/mission_check.py) on the public scenes and the owner's private scene
  platform: ideal vehicle, sensor class A+D
  sensor: forward and down-looking depth cameras, 10 m range, no noise; a ray without
    a return counts as free for 10 m (in Gazebo, nothing within the clip range)
  scene: driveway (two_storey's house; a porch 4 m wide and 2.2 m deep, its gutter 2.6 m
    up, in front of the main block; two crowns by the street)
  phase: the survey, after the low ring
sources:
  commits: []
  runs: [log/eval_m2/20261209-122845/driveway, log/eval_m2/20261209-150158,
    log/eval_m2/20261209-153449/driveway]
  cases: []
---

# Looking where nothing was seen

## What happened

With the drone leaving the driveway's narrow column and reaching every high ring
station (the episode of the same day), both Gazebo runs failed on the porch's gutter:
4 m of it missed in one, 1.05 m in the other. On main the porch had been measured in
both runs.

## Why

Replayed to the end of the survey, the first run had seen the porch roof's west half,
and past its south edge only a few rays: six edge cells over 1.8 m, with gaps, too few
for an eave. Its east half was never seen at all. The low ring stands 7 m from the
building's outline at 4.5 m. The station in front of the porch fell in the west crown's
margin and was not flown; the two either side saw the porch only at the edges of their
frames. The high ring at 9 m and 10 m out cannot see past a 2.6 m eave with a 10 m depth
range. On main, four high ring stations had been skipped, and the roof ring, which goes
above the roof where no high ring station faced the outline, had put a station over
the porch. Its down camera saw the porch and the space past its edge free. This was
the same coverage by luck as the east eave's, from the same skipped stations.

The survey planned its stations from the outline it faced, not from what it saw.

## What changed

- After the low ring, class A+D goes above the roof again where nothing past the
  building's outline was seen: `heightmap.unseen_edges` takes the roof cells on the
  outline (the building's cells with their holes filled) past which, within 1.2 m,
  edge_cells found no drop, no roof going on, and nothing lower; no point and no ray.
- `unseen_stretches` joins touching cells facing the same way into stretches: each
  cell's outward direction is averaged over 1 m first (a diagonal edge is a staircase of
  cells facing two ways), and round a corner the sides come apart. One shorter than 1 m
  (`SurveyConfig.unseen_edge`) is left; one longer than 6 m is cut. (Codex's review:
  joined round the corners, a roof with nothing seen past any side was one stretch whose
  opposite sides cancelled, two stations at its ends and none along its long sides.)
- `HouseTask._edge_stations` puts a station over each stretch, 0.5 m inside the edge
  and facing out, as a roof ring station, and flies them in turn, round the house, as
  a ring. They are recomputed from the survey's scans after each one. Not again within
  3 m of a roof station, and not for a townhouse row.

## Evidence

- Replayed to the end of the low ring, the first Gazebo run gets one station, over the
  porch (4.99 N, -8.38 E), and no other, before and after the stretches were split by
  the way they face.
- Unit tests: the outline past which nothing was seen is found, facing out, and not
  round a hole in the roof; seen free from the roof's height down there, nothing is
  found. Stretches are left when short and cut when long; a roof with nothing seen past
  any side gets a stretch per side, each piece on its edge facing out, and a diagonal
  edge one stretch. With the ground seen all round
  but past 3 m of a roof's front edge, the task puts one station there, facing out, and
  none once that ground is seen.
- Offline, the 15 public scenes: 13 fly exactly as before (driveway's low ring saw the
  porch offline; tree_corner's stations above the edge were not reachable). tree_front
  adds one station and tree_front_prior two; both pass, the porch measured 3.8 m of 4
  instead of 3.6, and the garage's south gutter 5.0 m instead of 2.6. The owner's
  scene adds five stations; its north-west eave is measured 7.0 m instead of 4.3, and
  one more segment has no safe viewpoint: its long sides are another problem.
- Gazebo (`log/eval_m2/20261209-150158`, `-153449`): driveway passes twice, 27 of 27
  and 26 of 26 right, one station above the porch each time, its gutter measured 3.8 and
  3.6 m. tree_front_prior passes, 26 of 26, with two. In one driveway run the east eave
  came out in two pieces again, the second bent 0.9 m inwards at its south end and so not
  on the first one's line; its gutter was photographed whole all the same.

## Lesson

A survey planned from the outline it faced takes "faced" for "seen". At a 10 m range a
station can face an edge and see nothing past it. Counting what was seen, the cells
past the outline with no point and no ray, finds the gaps whatever their cause: a
crown's margin, a station skipped, a part set low and in front.

This rests on Gazebo's free rays. With a real stereo camera a ray without a return
proves nothing (`VoxelConfig.no_return_free` must be 0 until measured), and from above
the roof at 10 m the ground past a low eave is out of range. The look from above may
then show the edge only by the roof's own points.

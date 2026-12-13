---
id: 2026-12-13-a-gutter-that-runs-on-under-a-higher-roof
date: 2026-12-13
kind: fix
topic: eave-measurement
skills: []
conditions:
  data: simulation (Gazebo flights' recorded decisions and scans, replayed; then flown),
    and offline (sim/mission_check.py) on the public scenes
  platform: X500 quadcopter, a forward and a down-looking depth camera and a gimbal camera
    (class A+D), PX4 SITL, Gazebo
  sensor: depth scans, 10 m range, no noise, 0.2 m height-map cells; the down camera
    73 degrees wide along the heading, 58 degrees across
  scene: the owner's house (private); two wings side by side at the front, 2 m apart
    between their roofs; at the back of the gap the cross gable's eave, 3 m long, 6 m up,
    0.2 m below the wings' eaves, its gutter running on 0.6 m under each wing's edge,
    three piles of leaves in it; a spruce twice the ridge's height by the front corner
  phase: surveying from above the roof's edge (the roof and edge rings), and planning
    the photos
sources:
  commits: []
  runs: [log/eval_m2/20261212-120757/owner_home, log/eval_m2/20261212-130113/owner_home,
    log/eval_m2/20261212-131744/owner_home, log/eval_m2/20261212-155229/owner_home,
    log/eval_m2/20261212-164431/owner_home, log/eval_m2/20261212-170222/owner_home,
    log/eval_m2/20261213-004250/owner_home, log/eval_m2/20261213-005405/owner_home,
    log/eval_m2/20261213-010702/owner_home, log/eval_m2/20261213-085543/owner_home,
    log/eval_m2/20261213-090027/owner_home, log/eval_m2/20261213-091132/owner_home,
    log/eval_m2/20261213-095726/owner_home, log/eval_m2/20261213-100843/owner_home,
    log/eval_m2/20261213-101517/owner_home, log/eval_m2/20261213-102533/owner_home,
    log/eval_m2/20261213-103644/owner_home]
  cases: []
---

# A gutter that runs on under a higher roof

## What happened

At the back of the owner's front gap, between two wings, the cross gable's gutter runs
3 m, 0.2 m below the wings' eaves. Its last 0.6 m at each end lies under a wing's
roof edge. It holds three piles of leaves. Two of them lie by the east wing, partly
under its edge.

The previous fix let the eave between the wings be measured as one line. Even so, none
of the 18 flights kept from 11 and 12 December, before that fix or after it, scored this
gutter without a miss. Each had three or four MISSED lines for it: the length not
photographed, and the piles. Two things were in the way.

## Why

**The gap was not always seen from above.** The roof ring and the edge ring survey
from above the roof's edge. Each station stands over the edge, or moves straight in
towards the ridge, up to 3 m, until the air there is free and unseen roof lies under
it. The station meant for the front gap stood where a spruce's zone covers the way
towards the ridge. Nothing straight in was free, and the station was dropped without
a word. Then the gap's roof was seen only from a station over the wing beside it. In
two flights (`20261212-155229`, `-164431`) that scan held 300 and 260 of the gap's roof
points, and the eave there came out 41 degrees off, or as two cells. 1.5 m to 2 m
along the edge, the air was free.

**The measured eave stopped short of the corner.** Where the lower eave meets the line
of the wing's eave, the wing's roof edge hangs over it. In the height map that edge,
spread by scans that do not line up exactly, covers the lower roof's last cells. In
the final height maps of four flights (`20261212-170222` as flown; `-120757`, `-130113`
and `-131744` replayed with the previous fix) the measured eave ended 0.15 m to 0.45 m
short of the wing's eave line. A photo reaches 0.3 m past each end. In `-170222`, the
one that photographed it, the photo showed less than half of either pile there, and
0.7 m of the gutter's end went unphotographed.

That is the shape of an older problem. Where a lower roof meets a taller wall, its
eave is measured short of the wall too. There the photo already reaches 1.2 m past the
end (`runs_into_taller`). The wall test looks for something at least 1.5 m higher just
past the end. A roof edge 0.2 m higher is not that.

## What changed

`HouseTask._roof_spot`: where nothing straight in is free, the station tries spots up to
`roof_shift` (2 m) along the edge, either way, and up to 3 m in, the nearest free one
first. The camera still faces out over the edge. The down camera's narrow side reaches
some 2.9 m either way from 5.3 m above the eave, so the middle of the edge stays in view.
The first search order tried every step inwards before each step aside. It picked a spot
3 m in and 1 m aside, from which the gap was out of view. Nearest first fixed that.

`inspection.under_line`: one end of an eave meets the line of a higher eave. The other
eave must be at least 0.1 m higher, turned 60 to 120 degrees, and its roof must lie past
the end (it faces back towards it). Its line must cross this one's from 0.3 m before the
end to 1.0 m past it. At such an end the photo reaches `under_margin` (0.7 m) past that
line, not 0.3 m past the end (`plan_inspection`). The "faces back" test is what keeps
outside corners out. Without it the rule fired at hip and gable corners in the kept
flights, where another eave turns away from the end.

It took three versions to get the margin right:

1. **A taller wall's margin, 1.2 m past the end.** Three flights in a row had no
   MISSED line for this gutter. The review found that two of them had not met the goal
   as stated. In those two, both ends of the eave lay under a wing's edge, so the 1.3 m
   eave was photographed as 3.7 m. That is longer than one photo's 3 m, so it was split
   into two segments. The first segment lay mostly past the gutter's real end, and its
   middle was under the north-west wing's edge, within the spruce's margin, where no
   viewpoint above is free. It was photographed from the side and reported "partly
   inspected": the bottom of that stretch never showed. A wall needs 1.2 m because
   misaligned scans spread a wall up to that far. A roof edge 0.2 m higher spreads less.
2. **0.7 m past the measured end.** One segment, photographed from above. In the second
   flight the eave stopped 0.53 m short of the wing's real eave line, beyond the
   0.15 m to 0.45 m seen before. The photo fell 0.50 m short of the gutter's end, just
   over the evaluator's limit.
3. **0.7 m past the higher eave's line.** What the measured end misses has two parts:
   - the higher edge's spread over the lower roof, which is 0.2 m to 0.35 m;
   - the gap between the measured end and the higher eave's line as measured, which is
     0.05 m to 0.2 m.

   Measuring from the higher eave's line takes out the second part. Replayed on the five
   flights so far, the eave is one segment each time, photographed from above. The
   photo reaches 0.37 m to 0.51 m past the wing's real eave line.

## Evidence

- Replayed with the change, `20261212-164431` keeps the station in front of the gap: it
  moves 1.5 m along the edge and 1 m in. Its roof ring keeps 10 stations, not 7.
- Run on the eaves of all kept flights, `under_line` finds a higher eave's line at the
  ends of the two eaves between the wings, front and back. It also finds one at a garage
  and a porch, where a lower gutter meets a two-storey wall; `runs_into_taller` already
  carries those ends, and takes precedence.
- Offline, 14 of the 15 public scenes plan exactly as on main, in all three versions. In
  `tree_corner` one edge ring station is placed on a spot moved along the edge, but no
  way there is clear, so it is skipped. That is one scan and 10 m fewer, with the same
  problem as on main (the west gutter's south 5 m), and the scene is still NOT OK.
- In Gazebo, every flight flown with each version, in order. A flight passes when this
  gutter has no MISSED line, each of its segments is reported "yes" and judged right,
  and no margin is broken:
  - First version: `20261213-004250`, `-005405` and `-010702`. All had no MISSED line
    for the gutter, but only `-010702` passes: in the other two its first segment was
    "partly inspected" (above).
  - Second version:
    - `-085543`: the model took the house for a townhouse's middle unit from the
      overview photos, the first time in 38 kept flights of this scene. It was inspected
      as one, and nothing of this gutter was photographed. That judgement comes before
      any changed code runs.
    - `-090027`: passes.
    - `-091132`: one segment from above, but 0.50 m of the end MISSED.
  - Final version:
    - `-095726`: passes.
    - `-100843`: held at the back of the house before the roof ring. A neighbour's roof
      edge was taken for a bare crown, and its margin closed every way, as in
      `20261212-165651`. Replayed on main's code it decides the same nine times and
      holds at the same point. It went back the way it came and landed at the takeoff
      point.
    - Then three in a row, none stalled, each back at the takeoff point:
      - `-101517`: 17 of 23 reported segments right, 13 problems.
      - `-102533`: 22 of 28 right, 7 problems.
      - `-103644`: 19 of 27 right, 11 problems.
  - In each of the three:
    - A roof ring station stood in front of the gap and scanned 546 to 615 of the gap's
      roof points.
    - The eave was measured 1.35 m to 1.41 m long, 0.11 m to 0.18 m from the gutter's
      line, ending 0.26 m to 0.29 m short of the wing's eave line.
    - It was photographed from above as one segment. The segment ran from the gutter's
      real far end (within 0.02 m) to 0.46 m to 0.52 m past the east wing's eave line.
    - It was judged in need of cleaning, with no MISSED line for it.
  - In the first version's flights the photo shows the gutter up to the wing's own
    gutter. In view are the first pile and the parts of the other two that are not under
    the wing's edge.
  - The other problems are elsewhere on the house (the canopy, the pavilion, the north-west
    wing's long gutter), and each of them comes in flights on main's code too.
- Caveat: the evaluator projects the gutter's lip into the photo without asking what
  hides it. It counts the parts of the piles under the wing's edge as photographed once
  they are in the frame. Nothing above sees under that edge. What the photo now shows is
  every part of the gutter that is open to the sky, and the edge that covers the rest.
- New tests:
  - `test_house_task.py`: a station with no room towards the ridge moves along the edge,
    and is dropped with `roof_shift` 0;
  - `test_pathplan.py`: a lower eave meeting a higher eave's line is photographed on past
    that line, but not at its other end, not at an outside corner, not where the other
    eave is too far or runs the same way; between two such lines 1.5 m apart, as in the
    owner's front gap, it stays one segment.

## Lesson

A measured end next to something higher is a lower bound on the gutter, whether the
higher thing is a wall or a roof only 0.2 m up. The thing above hides the corner from
the cameras, so the photo should run past the end to the higher thing's edge. Measure
that margin from the higher thing's line, the cause, not from where its spread happened
to stop the eave. Size it to that spread, too: a margin is also length, and length
decides how a gutter is cut into photos and where their middles fall.

When the one viewpoint asked for is blocked, a dropped station is a silent loss. Look
at what the viewpoint is for, here the middle of an edge in a camera's view, and try
the other spots that serve it before giving it up.

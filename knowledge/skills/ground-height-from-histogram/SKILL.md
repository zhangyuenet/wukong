---
name: ground-height-from-histogram
description: >-
  Estimate the height of open ground from a robot's 3D points (depth camera or lidar, in a
  gravity-aligned frame) with a height histogram, and recognise when the ground is not in
  view at all. Use when heights of roofs, eaves, walls or obstacles must be measured from
  the ground, especially with a forward-looking, short-range depth camera on a drone that
  may see only walls.
license: Apache-2.0
metadata:
  version: "1.0"
  evidence: E1
  status: candidate
  implementation: src/wukong_perception/wukong_perception/heightmap.py (ground_height)
  episodes: 2026-11-29-ground-window-edge, 2026-11-30-ground-raised-takeoff
---

# Ground height from a height histogram

## What it answers

The height of flat, open ground around the robot, in the robot's own vertical frame, from
a cloud of 3D points; or "the ground is not in view".

It does not answer:
- the height of sloped or terraced ground (it returns one height);
- the ground far from the expected level (it looks only within ±1.5 m of it);
- where the ground is (it gives no extent, no plane).

## Inputs and assumptions

- Points as (north, east, up) in metres, with roll and pitch already removed. Up is
  relative to an expected ground level, for example the takeoff point's ground. One
  degree of uncorrected tilt moves a point about 0.26 m at 15 m.
- The real ground is within ±1.5 m of the expected level.
- You know roughly how dense the points are. The absolute threshold below depends on it.
- A scene of buildings, walls and roofs standing on flat ground.

## Method

1. Keep the points whose height is within ±1.5 m (`span`) of the expected ground.
2. Make a histogram of their heights with 0.05 m bins.
3. Take the tallest bin as the candidate. Accept it only if both:
   - it is at least 4 times (`spike`) the mean of the non-empty bins, because walls spread
     their points evenly over heights while flat ground piles them into one bin; and
   - it holds at least `min_points` points (300 at wukong's density, see below).
4. If accepted, the ground is the median height of the points in that bin. Otherwise
   the ground is not in view: use the expected level (the takeoff ground) and say so.
5. Estimate again as scans accumulate, from all scans. Scans taken to look around count
   too: a camera facing a wall a few metres away sees no ground.

Do not use the median or the minimum of all low points. Wall points near the ground pull
the median up, and the minimum is one noisy point.

## Check first: can the camera see the ground at all?

A level camera at height `h`, with a vertical half field of view `θ` and a depth range `R`
(measured along the optical axis), sees the ground only if `h ≤ R · tan θ`.

wukong's depth camera gives 640×480 pixels with a 73° horizontal field of view, so
`θ ≈ 29°`. The lowest points it actually returns are at about 27°. Taking `θ` between
27° and 29°:
- At `R = 10 m`, it sees the ground only from below 5.1–5.5 m.
- At `R = 18.5 m`, it sees the ground from below 9.4–10.3 m.

In all 13 wukong runs at a 10 m range, the ground first came into view when the drone
went down to the low ring, at 4.5 m. From the 6 m takeoff height it never saw any. Above
that height, any peak the histogram finds is something else. This check costs nothing,
and it catches the trap below before any threshold is involved.

## Setting the parameters

Calibrate `min_points` on your own data; do not copy the value. Here is how:

1. Replay saved runs. At every moment an estimate would be made, take the points seen
   so far.
2. Record the tallest bin's count in two groups: (a) bins within your tolerance of the
   true ground, and (b) bins elsewhere that passed the relative (`spike`) test.
3. Put the threshold between the two groups.

In wukong this gave 3369 moments of 101 Gazebo runs, with every 4th pixel of the depth
image:
- Group (a) had at least 426 points.
- Group (b) had 73–74 points.
- The threshold is 300.

The threshold scales with point density: sample every 2nd pixel and it is roughly 4
times larger.

## Pitfalls

1. **The window-edge ramp** (episode `2026-11-29-ground-window-edge`).
   - Situation: the ground is out of view (10 m range, drone at 6 m). The only points
     below 1.5 m are the bottom image rows on walls near the maximum range.
   - Effect: their count rises with height, up to the edge of the window. The edge bin
     is the tallest, and with only a few bins non-empty it passes the relative test
     (73 points against a bar of 67). The ground came out at 1.48 m.
   - Consequence: wukong flew its low ring 1.5 m too high and found no eaves.
   - Defences: the visibility check above, an absolute `min_points`, or rejecting a
     candidate in the window's first or last bin. Over the 3369 moments, each of these
     removes the trap and loses no true ground.
2. **Scans that cannot see the ground.**
   - Stations facing a wall see none. Estimating from those scans alone once gave a wall
     band at 1.3 m, and every eave came out 1.3 m too low.
   - This was seen in an earlier version of wukong; none of the saved runs reproduces it
     now. Use every scan.
3. **Altitude error right after takeoff.**
   - The first scan of an 18.5 m run put a flat ground plane at 0.51 m; the next scans
     put it at 0.1–0.2 m. The vehicle's altitude estimate had not settled.
   - The estimator cannot see this. Estimating again as scans accumulate fixes it.
4. **A takeoff spot above or below the ground** (episode `2026-11-30-ground-raised-takeoff`).
   - The ±1.5 m window is centred on the takeoff level. Take off 0.8 m above the yard (a
     deck, a porch) and the window moves 0.8 m up the walls: more wall points, a higher
     mean bin.
   - Effect: in one case at a 10 m range, the true ground peak (1848 points) was no longer
     4 times the mean, and the ground was missed.
   - Defence: replace the relative test with geometric ones. Accept a flat surface only at
     a height the scans could see as ground, and only where the rays towards it return.
     The blind-test agent did this and passed every case (see Evidence).
   - Never fall back to the takeoff level when it may not be the ground's level: say
     "not in view" and let the caller decide.

## Evidence

Level **E1**: a rule, evaluation cases, and a reference implementation that passes them.

Every result below comes from simulation:
- Gazebo Harmonic with PX4 SITL and the X500 quadcopter's depth camera.
- Six scenes: three single-storey detached houses, a two-storey house, and the middle
  and end units of a townhouse row.
- Flat ground at the takeoff level.

The threshold was set on the same runs it is checked on, so there are no held-out data.

| Condition | Data | Result |
|---|---|---|
| 18.5 m depth range, 6 scenes | 88 runs | ground in view from the first scans |
| 10 m depth range, 6 scenes | 13 runs | ground never in view from 6 m, first seen at the 4.5 m low ring; the window-edge trap once in flight, and in 4 replayed moments of a later run |
| Rule before commit 09ee837 (no `min_points`) | 3369 moments | 5 wrong by more than 0.4 m: 4 window-edge, 1 takeoff altitude error |
| Current rule | 3369 moments | 1 wrong: the takeoff altitude error |
| Current rule, ground in view (a peak of 300 or more points near 0) | 3021 moments | 19 times the relative test rejected it and the estimate fell back to the takeoff level: harmless here only because the ground is at that level |

The cases in `assets/` are ten:
- Five of those moments: the trap, no ground in view, and ground in view at both ranges.
- The same five with every height lowered by 0.8 m, as if taken off from 0.8 m above the
  ground.

A case's ground counts as "in view" when at least 300 of its points lie within 0.15 m of
the true ground.

Results with `scripts/evaluate.py`:

| Implementation | Passed (of 10) |
|---|---|
| wukong's `ground_height` | 9; it misses the ground in `10m-basic-low-ring-raised-takeoff` (pitfall 4), a known failure |
| the rule before 09ee837 (`--impl wukong-spike-only`) | 8 |
| always the takeoff level (`--impl trivial-zero`) | 5 |
| never in view (`--impl trivial-none`) | 4 |

**Blind test** (2026-11-30, one run per arm):
- Two fresh agents had the same task, the same three development cases, and no access to
  wukong's code. One of them also had this SKILL.md, version 1.0 before pitfall 4 and
  the derived cases were added.
- The agent with the skill passed 10/10, including the 7 cases it never saw. It kept the
  histogram, the visibility check and estimating again from all scans. It replaced the
  4× and 300-point tests with geometric checks:
  - flat points only;
  - a height some scan could see as ground;
  - rays towards it that return;
  - nothing clearly below it.
- The agent without the skill also passed 10/10. It found its own way: flat points from
  the image grid rebuilt per scan, the lowest flat layer of each scan, and a ±1 m window
  around the takeoff level that it found "load-bearing".

| Arm | Cases passed | Time | Tokens | Lines of code |
|---|---|---|---|---|
| with SKILL.md | 10/10 | about 20 min | about 186k | 304 |
| without | 10/10 | about 36 min | about 279k | 468 |

What this says:
- On these cases the skill adds little to the pass rate. It may save effort, but one
  run per arm cannot show that.
- The cases are too easy for a capable agent that has the points, poses and scan
  indices. Harder held-out cases are needed: sloped ground, flat roofs and decks just
  above the ground, ground seen only at the edge of the range.
- Both agents' implementations pass `10m-basic-low-ring-raised-takeoff`, which wukong's
  fails. They are challengers (docs/KNOWLEDGE.md section 8). Their code is kept outside
  the repository; adopting either in wukong is development work.

One run per arm is not enough to publish (docs/KNOWLEDGE.md section 5).

## Not validated

- Real sensors: noise, no returns from dark, wet or glass surfaces, grass, other
  densities, lidar.
- Sloped ground. Ground away from the takeoff level, beyond the five derived cases: the
  19 fallbacks above would be wrong there.
- Rejecting the window's edge bins, and the blind-test agent's geometric checks: tested
  offline only, never flown.

## Reference implementation

`ground_height` in
[src/wukong_perception/wukong_perception/heightmap.py](../../../src/wukong_perception/wukong_perception/heightmap.py):
pure numpy, about 15 lines.

In flight, wukong falls back to the takeoff level (`default=0.0`) when the ground is not
in view. The evaluation calls it with `default=None`.

## Evaluate your own implementation

```
python3 scripts/evaluate.py --impl your_module:your_function
```

The function takes `(points, context)` and returns a height or `None` (not in view).
The script's docstring describes `context`:
- the scan of each point;
- the poses;
- the depth range;
- the camera: 640×480 pixels with a 73° horizontal field of view, one point from every
  4th pixel.

The script exits with status 1 if any case fails. Run the trivial baselines
(`--impl trivial-zero`, `--impl trivial-none`) too: a case they pass does not
discriminate.

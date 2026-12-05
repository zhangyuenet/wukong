---
id: 2026-11-30-eave-with-nothing-behind
date: 2026-11-30
kind: fix
topic: eave-measurement
skills: []
conditions:
  data: simulation (Gazebo run, replayed offline)
  platform: X500 quadcopter, PX4 SITL
  sensor: forward-looking depth camera, level, 640x480, 73 deg horizontal field of view,
    10 m depth range, every 4th pixel
  scene: two_storey (two-storey detached house with a hipped main roof, a garage and a
    porch)
  phase: survey, measuring the eaves from the merged height map
sources:
  commits: []
  runs: [log/eval_m2/20261130-175102/two_storey, log/eval_m2/20261130-184737/two_storey,
    log/eval_m2/20261130-185856/two_storey, log/eval_m2/20261130-191016]
  cases: []
---

# An eave seen with nothing behind it got a back

## What happened

After the scan alignment was fixed (episode `2026-11-30-scan-alignment-robust-kernel`),
`two_storey` still failed in Gazebo at a 10 m depth range, 26 of 29 sections right. The
survey found a 7.8 m "upper north gutter (2)" at 5.4 m, lying along the main south eave.
Sections assigned to it had no safe viewpoint and were skipped.

The false eave stayed when the scans were replayed at their true poses. It did not come
from the alignment.

## Why

With a 10 m range the high ring saw nothing of the main roof. The low ring, at 4.5 m,
saw the south eave from below: a strip 0.3 m deep at 5.4–5.7 m. Behind the strip, the
height map held only the wall under it and the window recesses, up to 3–5.7 m. Beyond
those, nothing was seen.

So the strip had a drop on both sides:
- in front, to the porch roof and the ground: the real eave;
- behind, to the lower wall points: a second "eave", 0.1–0.2 m behind the first,
  facing into the house.

At 18.5 m the high ring saw the roof rise behind the strip, and there was no drop.

The existing check that the roof rises inwards (`_roof_rises`) covers only lines shorter
than 3 m.

## What changed

`heightmap.eave_lines` drops an eave when all of the following hold:
- it lies back to back with another: parallel within 20 deg, facing apart, heights
  within 0.5 m, less than 1 m apart, overlapping by half the shorter one;
- it faces into the building, towards the mean of the building's edge cells;
- the other one faces away.

A roof is deeper than a metre, so two such eaves cannot both be real.

## Evidence

Replayed on this run, `two_storey` went from 1 missed and 1 extra to 1 missed and
0 extra. This held with the scans as converted, aligned, and at their true poses. The
missed one is the porch eave, which is not in view at 10 m.

On the 90 earlier Gazebo runs (13 at 10 m, 77 at 18.5 m), at true poses and aligned, the
rule never fired: missed and extra eaves are unchanged.

A unit test builds a house whose roof was never seen. Each eave strip used to get an
inward-facing twin; now it does not.

Gazebo, with Claude judging the photos and both changes in:
- At 10 m, `two_storey` passed twice, 26/26 and 28/28 (`log/eval_m2/20261130-184737`,
  `-185856`). In the first run, replaying shows that the rule removed a 3.2 m
  inward-facing eave.
- At 18.5 m all six scenarios passed (`log/eval_m2/20261130-191016`).

## Lesson

An edge detector on a height map finds a drop on every side of a thin strip. When only
the edge of a surface is seen, its back looks like another edge. Check edges against the
geometry they imply: an eave needs a roof behind it, so two eaves back to back closer
than a roof is deep cannot both be real.

---
id: 2026-12-08-a-lidar-prior-placed-by-another-survey
date: 2026-12-08
kind: validation
topic: scan-alignment
skills: []
conditions:
  data: real, offline (two surveys of Ontario's open airborne lidar of the owner's town,
    five years apart; the tiles and all made of them stay in private/)
  platform: none (the drone's measurements stood in for by the older survey's points)
  sensor: a site prior of heights on 0.5 m cells from the 2023 survey (about 30 points
    per square metre, buildings classified); "measured" points from the 2018 survey
    (about 17, leaves off, all classes)
  scene: 80 x 80 m round a takeoff point in a front yard, 14 buildings, the woods behind
  phase: placing the site prior by what is measured (prior.place)
sources:
  commits: []
  runs: []
  cases: []
---

# A lidar prior placed by another survey

## What happened

Until now the site prior had been placed only in simulation, where the prior and the
drone's scans are made from the same triangles. The first prior from real lidar was
placed by real points of the same site taken five years earlier, by another survey:
heights above each survey's own takeoff ground, as the drone measures them.

## Why

It is the nearest test of `place` on real data before the real drone: roofs with their
real edges, chimneys and overhangs, trees grown and swayed, whatever was built or taken
down in five years, and two surveys' own errors.

## What changed

Nothing in the method. Making it fast enough did change: a prior 160 x 160 cells, 3.5 m
off, took 0.4 s of the decision thread a placement, and 0.2 s more to place each
building by itself, eight times a simulated prior's, at every survey decision. The blocks'
highest points are now taken once for each of the q x q phases of a shift, not once a
shift, and only over the cells some shift puts a point in: 9 times faster, the same
placements to the last digit over 345 cases (simulated priors and this one, parts of
them, other parameters).

## Evidence

- Unshifted: placed at 0.00 m, within 0.60 m, by 1576 m^2 of buildings, heights 0.41 m
  apart on average. With only the points within 18 m of the house: 0.00 m, within 0.5 m,
  by 480 m^2, 0.24 m apart.
- The older points shifted by up to 2.6 m in random directions, 12 times: found 0.04 to
  0.18 m off, claiming 0.60 to 0.81 m; the heights 0.41 to 0.43 m apart on average,
  between Gazebo's 0.3 to 0.6 m and the offline simulation's 0.1 m.

## Lesson

Binning both sides alike, scoring heights capped and away from trees, and claiming the
spread of the near-best shifts held on two real surveys five years apart: the misfit of
real data raises the score, not the error. What it has not met yet is a drone's partial,
oblique view of the same site.

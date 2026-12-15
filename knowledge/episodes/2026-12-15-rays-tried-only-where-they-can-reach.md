---
id: 2026-12-15-rays-tried-only-where-they-can-reach
date: 2026-12-15
kind: fix
topic: software-under-load
skills: []
conditions:
  data: simulation (the offline check, sim/mission_check.py, no Gazebo)
  platform: one VMware virtual machine with six cores on a fanless Apple Silicon laptop,
    Ubuntu 24.04, Python 3.12, numpy, one BLAS thread a process
  sensor: depth frames ray-cast from the generated scenes (sim/raycast.py), 640 x 480,
    every 4th or 8th pixel, 19.1 m far limit, the forward and the down-looking camera
  scene: the 15 public scenes and the owner's (private)
  phase: the whole task offline
sources:
  commits: []
  runs: []
  cases: []
---

# Rays tried only where they can reach

## What happened

The offline check of all 17 scenes, 3 at a time, took 2985 s on 2026-12-15, the owner's
scene alone 2801 s. It was the step every change waited on before a Gazebo flight, and
a faster computer looked like the way to make it faster.

## Why

A profile showed where the time went. In `tree_corner`, 453 s of 529 s (86%) were in
`raycast.render_depth`; in the owner's scene 392 s of the first 420 s (93%), 2.4 s a
frame. Each frame tried every ray on every triangle and every tree box of the scene,
though a frame sees only a cone up to 19 m deep in front of the camera: most of the
scene is behind it, beside it, or out of range.

## What changed

`raycast.in_view` gives each triangle and each box a bounding sphere, and keeps only the
spheres some ray of the frame can hit in range: nearer than the far limit times the
longest ray, and within the angle the rays spread from their mean direction, widened by
the angle the sphere spans from the camera. `render_depth` tries the rays only on what it
keeps. Each ray's depth is the least of its hits on each part alone, so leaving out parts
no ray reaches changes no pixel.

## Evidence

- Frame by frame against the code before, 12 frames a scene from random poses (rolled
  and pitched up to 0.15 rad, both cameras, every 4th and every 8th pixel): every pixel
  the same in 8 scenes; 2.2 times faster in `two_storey` (712 triangles, no trees), 3.3
  in `tree_corner`, 5.1 in `close_neighbours`, 9.2 in the owner's scene (3960 triangles,
  2461 boxes: 3.82 s a frame to 0.42 s).
- All 17 scenes, 3 at a time, before and after, on the same branch: the output the same
  line for line but for the times, 15 OK. 2985 s to 617 s in all (4.8 times); the
  scenes' own times add up to 8601 s before and 1792 s after. The owner's scene 2801 s to
  352 s; `basic` 112 s to 38 s.
- Tests (`sim/test_raycast.py`): three frames of a scene of scattered boxes, culled and
  not, are the same to the pixel while most parts are left out; and no sphere that some
  ray meets within range is dropped, checked by solving each ray against each sphere.

## Lesson

Before buying speed, profile: here one function took nearly all the time, and it was
doing work whose result was known to be nothing. A test that cannot change an answer,
only skip work, can be checked exactly: compare the outputs bit for bit, not within a
tolerance.

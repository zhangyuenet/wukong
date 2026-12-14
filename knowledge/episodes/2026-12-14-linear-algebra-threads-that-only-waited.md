---
id: 2026-12-14-linear-algebra-threads-that-only-waited
date: 2026-12-14
kind: fix
topic: software-under-load
skills: []
conditions:
  data: simulation (the offline check, sim/mission_check.py, no Gazebo)
  platform: one VMware virtual machine with six cores on a fanless Apple Silicon laptop
    (four performance and four efficiency cores), Ubuntu 24.04, Python 3.12, numpy with
    OpenBLAS 0.3 (scipy-openblas, built with up to 64 threads)
  sensor: depth scans ray-cast from the generated scenes
  scene: the 15 public scenes
  phase: the whole task offline (discovery, survey, lining up, measuring the eaves,
    planning the photos, each decision checked)
sources:
  commits: []
  runs: []
  cases: []
---

# Linear-algebra threads that only waited

## What happened

The offline check of the 15 public scenes, one after another in one process, had become
the slowest step before a pull request: over 90 minutes (on 2026-12-14 it ran into a
90-minute timeout in its last scene). `top` showed the one process with six threads,
each at 80 to 90% of a core, about 330 MB.

## Why

numpy's OpenBLAS starts one thread per core and keeps them spinning between calls. The
check makes many small linear-algebra calls (planes of a few hundred points, 3 x 3
eigenvalues, short least squares) between long stretches of plain Python, so the extra
threads had nothing to share and only waited, busily: one scene (`basic`) took 119 s at
368% CPU with them, and 100 s at 99% with one thread, the same result to the line.

## What changed

The check sets OpenBLAS (and OpenMP, MKL) to one thread before numpy loads, unless the
environment says otherwise, and checks several scenes at once, each in a process of its
own (`--jobs`; by default 4, fewer if the cores or the free memory, at 0.75 GB a scene,
are fewer). A scene's output is printed whole, in the order given.

## Evidence

On the development VM, 2026-12-14, the 15 public scenes:

| How | Wall time | CPU | Scene processes' memory | Free memory, lowest |
|---|---|---|---|---|
| One after another, OpenBLAS's default threads | over 5400 s (timed out in the 15th) | 300 to 370% | one process, about 330 MB | about 7 GB |
| Six at a time, one thread each | 1964 s | 541% | 2.4 GB at most, 0.62 GB a scene | 5.6 GB |
| Four at a time, one thread each | 1598 s | 380% | 1.8 GB at most, 0.71 GB a scene | 6.2 GB |

- Every scene's result line (scans, way checks, photos, metres flown, OK or NOT OK) is the
  same in all three: 14 OK, `tree_corner` NOT OK, as on main. The swap stayed at
  555 MB.
- One scene (`basic`) alone: 119 s with the default threads, 100 s with one thread.
  Four at a time it took 141 s, six at a time 245 s: with six, each process still had
  about 95% of a core, but needed 2.4 times the processor time. The VM's six cores run
  on a laptop with four fast cores and four slow ones, and no fan; four processes keep
  to about the fast ones.
- For the first 25 minutes of the one-after-another run, a check of two scenes on main
  ran beside it, so its 5400 s is too long by some minutes. Scene by scene after that,
  four at a time took up to a fifth longer than one after another (`tree_corner` 810 s
  against 777 s, `tree_front` 612 s against 507 s), four of them at once.
- In flight the mission node does the same linear algebra with the same numpy, beside
  Gazebo and PX4 on the same six cores. Whether its spinning threads take time from them
  is not measured yet.

## Lesson

A numerical library's thread pool is not free on a busy machine: when the work between
calls is small and the calls are many, its threads spin instead of helping. Measure one
thread against the default before running processes side by side, then give each
process one thread and run as many processes as there are cores that are really free.
On a laptop's virtual machine some cores are slower ones: measure what a process gains
at each count, not only the count of cores.

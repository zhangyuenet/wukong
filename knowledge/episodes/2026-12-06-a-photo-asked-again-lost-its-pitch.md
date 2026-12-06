---
id: 2026-12-06-a-photo-asked-again-lost-its-pitch
date: 2026-12-06
kind: fix
topic: software-under-load
skills: []
conditions:
  data: simulation
  platform: X500 quadcopter with PX4's gimbal, PX4 SITL, Gazebo; ROS 2 Jazzy, the mission
    node in Python (rclpy), two depth streams and the gimbal camera in one process
  sensor: the gimbal photo camera, 80 deg down, subscribed on demand
  scene: close_neighbours, photos from above along both gaps
  phase: photographing gutter sections
sources:
  commits: []
  runs: [log/eval_m2/20261206-004111/close_neighbours]
  cases: []
---

# A photo asked again lost its pitch

## What happened

Four of twelve photos from above were "not inspected: the segment is not in the picture
(by the recorded pose)", though each picture showed its segment. Each had been asked for
twice: "no frame in 5 s, asking again", then saved.

## Why

A gimbal photo's pose carries the gimbal's pitch and roll as PX4 last reported them. The
first asking waits until PX4 measures the gimbal at its pitch. By the second asking, five
seconds later and with the process busy (two depth streams now), the gimbal's report was
older than it may be and read as unknown: the poses had NaN for pitch and roll. Without
a pitch nothing can be projected into the picture, so the crop failed and the sections
went uninspected.

## What changed

The mission keeps the gimbal's attitude measured at a photo's first asking and gives it
with the second (`Output.photo_attitude`): the gimbal is not turned between them.

## Evidence

- `log/eval_m2/20261206-004111/close_neighbours`, `mission/decisions.json`: the four
  photos asked twice (upper west 1 and 2, upper east 2 and 4) have pitch and roll NaN;
  the eight asked once have -1.32 to -1.41 rad.

## Lesson

When a request is repeated, repeat the conditions it was made under, not a fresh reading
of them: what was checked before the first asking holds for the second unless something
changed it, and a fresh reading under load may say less than the first.

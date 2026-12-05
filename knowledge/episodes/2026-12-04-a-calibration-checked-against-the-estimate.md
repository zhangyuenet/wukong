---
id: 2026-12-04-a-calibration-checked-against-the-estimate
date: 2026-12-04
kind: fix
topic: sensor-calibration
skills: []
conditions:
  data: simulation
  platform: X500 quadcopter with PX4's three-axis gimbal, PX4 SITL, Gazebo
  sensor: a down-looking stereo depth camera and a gimbal photo camera, newly mounted
    (sensor class A+D, sim/vehicle.py)
  scene: basic_below_lip; a scripted route from the scene's truth, hovering 1 m out from
    a gutter and 3 m above its lip
  phase: checking the mounting of two new cameras before using them
sources:
  commits: []
  runs: [log/sensor_check/20261204-214746, log/sensor_check/20261204-215536]
  cases: []
---

# A calibration checked against the estimate

## What happened

Two new cameras were checked against the scene's truth: the down-looking camera's points
against the true surfaces, and the gutter's true line drawn into the gimbal photo. The
second flight of the check, flown in the simulation the first had landed in, gave two
answers that could not both be right. With PX4's estimated pose, the down camera's points
lay 0.10 m from the surfaces (median, 0.47 m at the 90th percentile) and the gutter's line
fell where the gutter was in the photo. With the true pose, the points lay within 0.015 m,
but the line fell 490 pixels above the gutter. Read one way, the gimbal pointed 19 deg
less steeply than PX4 reported.

## Why

The drone had not taken off from where the scene's truth puts the takeoff point. The first
flight landed at "home" as PX4 estimated it, 1.22 m south and 0.46 m west of the spawn
point; the second flight's route, relative to its takeoff point, was shifted by as much.
The pose error of 1.25 m was this shift, not the estimate's drift. The gimbal was right:
on the ground, Gazebo's own pose of the camera link read -72.0 deg, as PX4 reported. The
second flight's photo showed the gutter at the top of the picture, exactly where the true
pose put it. The estimated pose had placed the line in the middle, where the first
flight's photo had shown the gutter, and that was taken for agreement before the second
photo was looked at.

## What changed

The check records the true pose alongside (`--poses`, `sim/truth_pose.py`) and scores both
cameras from it as well as from the estimate, and refuses to take off more than 0.3 m from
the spawn point. Flown again from a fresh simulation: PX4's estimate was 0.02 to 0.05 m
off; from the true pose the down camera's points lie 0.005 m from the surfaces (median,
0.010 m at the 90th percentile), and the gutter's line falls on the gutter with the debris'
ends on the debris'.

## Evidence

- `log/sensor_check/20261204-215536`: the clean check, with `KEEP`.
- The shifted flight (deleted): the true pose at takeoff was (-1.22, -0.46) m; at the
  viewpoint the estimate was off by (1.25, 0.48, 0.12) m.
- Gazebo's `pose/info` on the ground with the gimbal at -72 deg: the camera link's pitch
  relative to the body -72.0 deg.

## Lesson

Check a sensor's mounting against the true pose, never against the robot's own estimate,
and make sure the robot starts where the reference frame of the truth begins: an offset in
the frame or the estimate looks exactly like a mounting error. When two checks disagree,
measure the suspect quantity directly before changing it.

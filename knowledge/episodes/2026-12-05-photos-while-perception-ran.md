---
id: 2026-12-05-photos-while-perception-ran
date: 2026-12-05
kind: fix
topic: software-under-load
skills: []
conditions:
  data: simulation
  platform: X500 quadcopter, PX4 SITL, Gazebo; ROS 2 Jazzy, the mission node in Python
    (rclpy), perception in a worker thread of the same process
  sensor: a forward colour camera (1920 x 1080, about 12 frames a second) and a gimbal
    camera (1920 x 1080, 5 frames a second), both subscribed for the whole flight
  scene: two_storey_below_lip, the heaviest of the scenes then flown with the gimbal
  phase: planning and taking the photos of the gutters
sources:
  commits: []
  runs: [log/eval_m2/20261205-002250/two_storey_below_lip,
    log/eval_m2/20261205-004331/two_storey_below_lip]
  cases: []
---

# Photos while perception ran

## What happened

With the gimbal camera added, two flights of two_storey_below_lip went wrong in two ways
that basic_below_lip, a smaller scene, did not show.

- In one, the task decided the vehicle had no gimbal and planned every photo from the
  side ("23 segment(s) only partly inspected"), though PX4 had reported the gimbal all
  along.
- In the next, two photos from above timed out: no frame came within 5 s of the request,
  and the mission flew on. The frames came 1 to 2 s later, while the drone was turning
  towards the next viewpoint, and were saved and judged as those photos. One showed a
  "long, flat blue strip" in the channel and was judged to need cleaning; the stretch the
  other really showed was 1.5 to 2 m off the one claimed, so 2 m of gutter went
  unphotographed and a piece of debris with it.

## Why

All of it ran in one Python process. The ROS callbacks run in the executor's thread;
the planning of photos, with its perception, runs in a worker thread and holds the GIL
for long stretches. Both cameras were subscribed for the whole flight, so every frame,
about 100 MB a second, was deserialised in Python whether a photo was asked for or not.
Under that load the callbacks fell seconds behind.

- The gimbal was taken as present only if its last report was under 1 s old. At the
  moment the photos were planned, deep in the worker's computation, it was not.
- The photo's frame was late, and the request it answered was never withdrawn when the
  mission timed it out: the camera saved the next frame it got, and the node reported it
  as that photo. Had the next skill been a photo too, the late answer would have
  completed it.

## What changed

- Whether the vehicle has a gimbal is whether PX4 has ever reported one, not whether the
  last report is fresh (`Px4Link.gimbal_seen`); freshness still decides whether the
  gimbal is at its pitch for a photo.
- A camera subscribes only while a photo is asked for, and unsubscribes when idle
  (`Camera.tidy`, from the node's timer).
- When the mission stops waiting for a photo, the node withdraws the request; a frame
  that comes after its photo's time is dropped, not reported
  (`Mission.photo_pending`).

## Evidence

- `log/eval_m2/20261205-002250/two_storey_below_lip`: "photographing the gutters from the
  side (no gimbal camera...)" while PX4's log shows the gimbal configured.
- `log/eval_m2/20261205-004331/two_storey_below_lip`, upper south gutter segments 4 and
  2: "timed out, continuing", then "saved" 1.2 and 2.1 s later; segment 2's recorded
  heading 4.8 deg against a true heading of 98.3 deg at the time the photo was reported.

## Lesson

In a single-threaded executor shared with heavy work, a message's age measures the
process's load as much as the sender's state: decide what exists from whether it was
ever heard, and keep freshness for what must be current. Do not subscribe to streams
that are not used; and when a wait times out, withdraw the request, or its late answer
will be taken for the next one.

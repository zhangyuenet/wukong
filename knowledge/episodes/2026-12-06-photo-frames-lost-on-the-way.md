---
id: 2026-12-06-photo-frames-lost-on-the-way
date: 2026-12-06
kind: fix
topic: software-under-load
skills: []
conditions:
  data: simulation
  platform: X500 quadcopter with PX4's gimbal, a forward and a down-looking depth camera
    (class A+D), PX4 SITL, Gazebo; ROS 2 Jazzy with Fast DDS, the mission node in Python
    (rclpy), Gazebo's images brought over by one ros_gz_image bridge
  sensor: the gimbal photo camera (1920 x 1080, 5 frames a second), subscribed best
    effort; the two depth streams to the same node
  scene: every scene flown with photos from above
  phase: photographing gutter sections
sources:
  commits: []
  runs: [log/eval_m2/20261206-010242]
  cases: []
---

# Photo frames lost on the way

## What happened

With the down-looking depth camera's stream added to the mission node, photos from above
waited for a frame that did not come. In the first full evaluation with it, 12 of the
157 photos asked for got no frame in 5 s and were asked for again; two got none in 10 s either and were
never taken, and their sections were reported "not inspected: the flight ended before
this photo" (rotated, two_storey). In the evaluation before it, with only the forward
depth stream, none had been asked for twice.

## Why

The node kept up: its 10 Hz tick never stopped for 0.3 s while a photo waited, and most
of the waits came 4 to 10 s after the previous photo, the subscription still open. The
frames were lost between the bridge and the node. A frame of 1920 x 1080 is 6 MB, sent in
about a hundred fragments; the photo camera was subscribed best effort, like a sensor
stream, so one fragment lost lost the frame, and nothing asked for it again. The down
camera's stream, about 12 MB a second more into the same process, made losing one
likely. The bridge publishes reliably; a best-effort subscription takes it as best
effort.

The episode of 2026-12-05 (photos while perception ran) was another cause of the same
symptom: frames late behind a busy executor, not lost.

## What changed

The photo camera subscribes reliably when every publisher of its topic is reliable
(`camera.RELIABLE_PHOTOS`, `Camera._qos`): a lost fragment is sent again. A best-effort
publisher, as a real camera's driver may be, would send nothing to a reliable
subscription; with one, or before any is found, it stays best effort.

## Evidence

- `log/eval_m2/20261206-010242` (kept), every scene: 12 photos asked twice; rotated's
  "southeast gutter segment 5 of 5" and two_storey's "lower south gutter (2) segment 2 of
  2" "timed out, continuing", "no frame in time, dropped". The node's stalled-tick
  warnings (four in all) came before takeoff or during a decision, none while a photo
  waited.
- `log/eval_m2/20261205-025820` (kept), the evaluation before the down stream: 0 of 158
  photos asked twice; the slowest took 5.9 s from the photo skill's start, against 12.2 s
  in 20261206-010242.

## Lesson

A large message on a best-effort channel is all or nothing, and its odds fall with
everything else on the link. When a single message is the point, a photo asked for,
take it reliably, and check that the sender offers that rather than assume it.

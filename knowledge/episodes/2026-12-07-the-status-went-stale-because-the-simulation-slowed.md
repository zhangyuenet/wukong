---
id: 2026-12-07-the-status-went-stale-because-the-simulation-slowed
date: 2026-12-07
kind: fix
topic: software-under-load
skills: []
conditions:
  data: simulation (Gazebo flights, PX4's own logs, the time sync between PX4 and the node)
  platform: X500 quadcopter, PX4 SITL in lockstep with Gazebo, a forward and a down-looking
    depth camera and a gimbal camera (class A+D); the mission node in Python over
    uXRCE-DDS; a VMware VM, 6 cores, no GPU, on a laptop
  sensor: PX4's vehicle status (2 Hz) and local position (50 Hz) as the node receives them
  scene: two_storey, two_storey_below_lip, tree_front, tree_corner, close_neighbours_prior,
    tree_front_prior
  phase: the whole flight
sources:
  commits: []
  runs: [log/eval_m2/20261207-105735/two_storey_below_lip,
    log/eval_m2/20261207-141258/two_storey,
    log/eval_m2/20261207-160712/two_storey]
  cases: []
---

# The status went stale because the simulation slowed

## What happened

On 2026-12-07, 4 of 15 Gazebo flights ended in `-> land (lost vehicle state)`: the node
had had no PX4 status for 2 s. Most of the warnings before it read like `status 2.04 s,
position 0.04 s old`: the position was fresh, only the status was old. The same stop had
cut flights short since 2026-11-28, in spells, and was written down as an unexplained
flake.

## Why

Two causes, neither in the node's code.

- PX4's own log shows its status sent every 0.5 s of its time, without a gap. Its time
  sync with the node shows the simulation running at 0.24 to 0.37 of real time for
  seconds at a stretch (lockstep: PX4's time is the simulation's). A status then came
  every 2 s of wall time, while positions, at 50 Hz, still came every 0.1 s. The node
  judged both by wall time, the status against 2 s, so the status alone went stale. On
  the ground, with nothing else running, the simulation kept only 0.82 of real time:
  the front OAK-D's colour camera rendered 1920 x 1080 at 30 frames a second, in
  software, and the image bridge converted every frame, for a camera that only takes
  photos.
- Once, the status was 29.99 s old: the kernel's log has `nvme nvme0: I/O tag ...
  timeout, completion polled` at that second. The VM's virtual disk loses an interrupt,
  and the kernel waits its whole I/O timeout, 30 s, before it looks; the node, writing
  its log, stopped as long, and PX4 left offboard. The kernel logged about 30 such
  stalls since 2026-12-01.

## What changed

- The status is judged by PX4's own time, as the positions tell it (`px4_link.Px4Time`):
  the sum of the steps between their stamps, each counted at most 0.1 s. Not the stamps
  themselves: the DDS client turns PX4's stamps into the companion's time with an offset
  it measures again about once a second of PX4's time, which jumps by seconds when the
  simulation is slow. A status that really stops while positions come is still caught
  after 2 s; when everything stops, the position's 0.5 s catches it, as before.
- The front colour camera renders 5 frames a second (`sim/vehicle.py`), as the gimbal
  camera does: a photo waits at most 0.2 s for its frame.
- After each flight the node logs how the messages came: the longest wait for each, the
  PX4 time over it, and how fast PX4's time ran overall and over its slowest 2 s.
  `scripts/eval_m2.sh` records the machine's stalls while each scenario flies
  (`sim/system_sampler.py`) and names a disk stall in its summary.
- The disk's 30 s stall is left to the VM's settings (SATA instead of NVMe, or a shorter
  `nvme_core.io_timeout`), the owner's to make.

## Evidence

- `log/eval_m2/20261207-141258/two_storey`: PX4's time sync gives the simulation at 0.27
  of real time from 923.7 to 930.1 (the node's clock, last digits), and 0.37 and 0.24
  from 941.7 to 950.1; the stale warnings fell at 924.9, 926.4, 947.1 and 948.2.
  PX4's log for the same flight has no status more than 0.51 s after the one before.
- On the ground, 30 s each (`two_storey`, nothing flying): the simulation at 0.818 of
  real time with the colour camera at 30 Hz, 0.998 at 5 Hz; the image bridge 32% and
  14% of a core, Gazebo 70% and 58%.
- `log/eval_m2/20261207-105735/two_storey_below_lip`: the node's log jumps from 082.56
  to 112.19 with nothing between; the kernel's disk timeout is at the same second
  (10:58:32).
- With both changes (`log/eval_m2/20261207-160712`, six flights): no stale warning and
  no stalled tick; the longest wait for a status 0.56 to 0.85 s, the simulation at 0.96
  to 1.00 of real time, 0.79 at its slowest 2 s.

## Lesson

A message's age measured by the receiver's clock mixes the sender's pace with the link.
When the sender's time can run slow, as a simulation's does, judge what it sends by its
own time, told by a stream that is known to be steady, and keep one wall-clock limit for
the stream itself. And look in the sender's own log before calling the link flaky: here
PX4 had sent every status.

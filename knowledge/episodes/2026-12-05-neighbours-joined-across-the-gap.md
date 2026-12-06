---
id: 2026-12-05-neighbours-joined-across-the-gap
date: 2026-12-05
kind: fix
topic: telling-things-apart
skills: []
conditions:
  data: simulation, offline (sim/mission_check.py, depth ray cast from the scene, with
    pose errors, a random walk within 0.2 m and 3 deg of heading)
  platform: X500 quadcopter with a forward and a down-looking depth camera (class A+D)
  sensor: both depth cameras, 10 m depth range
  scene: close_neighbours, neighbours' roofs 2 m from the house's eaves on both sides
  phase: surveying, measuring the house's outline
sources:
  commits: []
  runs: []
  cases: []
---

# Neighbours joined across the gap

## What happened

With pose errors as Gazebo's PX4 has them, the offline flight of close_neighbours took
the house and both neighbours for one building, 23 m wide. Every roof ring station then
stood over a neighbour's roof, off the owner's lot, and the ring flew none. After the
survey the house "was lost": 0 photos.

## Why

Roof pieces with only unseen cells between them, up to 4 m apart, are one building
(heightmap.buildings): written for a townhouse row whose ridge was out of range from
either side. A gap is not crossed where the voxel map has its column seen free from the
roof's height down. Between eaves 2 m apart, the ground 11 m below the drone is out of
range, and with the heading off by up to 3 deg, roof points from scans taken 5 to 10 m
away land 0.3 to 0.5 m into the gap and break those columns. Without pose errors the
columns stayed free and the house stood alone. The rule is frozen (decision 18).

## What changed

The house to inspect is the building on the owner's lot, when the map gives the lot: a
building found is split where the lot ends, and the part past it is another building, a
neighbour's (`HouseTask._by_lot`). No rule about what joins was changed; the owner's
lot, given before takeoff, says where the house ends.

## Evidence

- `python3 sim/mission_check.py close_neighbours --drift 0.2 --heading-drift 3` before
  the change: "roof ring done after 5 stations" with none flown, the roof ring's
  stations 9 to 11 m east and west of the ridge, "the building was lost after the
  survey".

## Lesson

A rule that joins pieces across what was not seen cannot tell a neighbour 2 m away from
the far side of the same roof once noise reaches the gap. Information given before the
flight (whose lot it is) can settle what geometry seen in flight cannot, and costs
nothing to ask for.

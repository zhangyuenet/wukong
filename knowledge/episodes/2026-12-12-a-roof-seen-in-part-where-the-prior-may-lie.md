---
id: 2026-12-12-a-roof-seen-in-part-where-the-prior-may-lie
date: 2026-12-12
kind: fix
topic: telling-things-apart
skills: []
conditions:
  data: simulation (Gazebo flights' recorded decisions, replayed; then flown)
  platform: X500 quadcopter, a forward and a down-looking depth camera and a gimbal camera
    (class A+D), PX4 SITL, Gazebo
  sensor: depth scans and frames in flight; a site prior from the town's open airborne
    lidar, positions within 3.5 m, placed by the scans within 1.25 to 1.6 m
  scene: the owner's house (private), a neighbour's house across a side yard of about
    3 m, seen in part from the high ring
  phase: the high ring, the way to its next station and the way home
sources:
  commits: []
  runs: [log/eval_m2/20261211-231655/owner_home, log/eval_m2/20261211-225802/owner_home,
    log/eval_m2/20261212-090945/owner_home, log/eval_m2/20261212-092302/owner_home,
    log/eval_m2/20261212-093234/owner_home, log/eval_m2/20261212-094127/owner_home]
  cases: []
---

# A roof seen in part, where the prior may lie

## What happened

The owner's scene in Gazebo, with the site prior. From high ring station 0 the drone
saw part of the neighbour's roof across the side yard and, under its edge, the wall,
from the side. The frozen rules that tell a roof from a crown made it a bare crown,
298 cells, 8.2 m high. Its 4.5 m margin reached over the station and the trail home, no
way to station 1 was clear, and the survey ended there with no photo (`-231655`). In
`-225802` the same piece cost station 1.

## Why

The prior has that roof, and a piece of what was measured lying on one of its buildings
is that building (`prior.as_built`, whole pieces, 90% of the cells). Only 47% of this
piece agreed:
- The lidar's building cells stop 0.5 to 0.9 m short of the roof's edge on that side
  (`sim/scene_check.py`), and the drone had placed the prior 0.5 m further east than the
  scene's own surfaces place it, within its claim of 1.25 m. The wall under the edge
  lay about a metre off the outline as placed, and a cell (0.5 m) is all the rule
  allowed, so that a tree in a gap would not lie within reach of both buildings
  (Codex, PR 20).
- Two cells of the lidar's other class stood 1.1 m over that roof, a chimney or a vent.
  The rule took any of the prior's rest near a measured cell for a tree it might be:
  47 cells.

The same rule left out the other neighbour's wall: hedges, cars or bins along it, 0.6
to 2.2 m high in the lidar, made 63 of its 247 cells "near a tree". Over 18 owner
flights replayed decision by decision, 72 of 607 pieces lying on the scene's buildings
agreed, and none of the 50 of 100 cells or more.

## What changed

`prior.agreed_pieces`:
- A piece that holds positive support (half a square metre or more measured as the
  prior gives the building where it now lies, on its cells away from their edges, from
  0.75 m below to 0.5 m above) is the building if 90% of it lies on it at one shift of
  the prior within the placement's claim, every 0.25 m. A building is rigid; the prior
  may lie anywhere within its claim. Codex asked that measured building geometry
  positively support a crown's reclassification. A tree missing from the prior, by a
  wall, holds no such support, whatever shift puts the building under it. A wall seen
  from the side with none of its roof stays as it was.
- The rest near is what may be what was measured: a crown or a pole 2.5 m high or
  more (lower is in plain sight, and the prior's zones leave it out too). On a
  building's cell and higher than its roof it is on the roof (the lidar classes a
  chimney with the trees), and what is measured there no higher than the roof is the
  roof.

It applies to the scans' zones and to what the frames in flight add, as before.

## Evidence

- Offline, the code as it is over every recorded flight with a prior:
  - close_neighbours_prior (8 flights) and tree_front_prior (13): every piece on a
    building agreed, as before (340), and none of the other 1541 pieces;
  - owner_home (21 flights): 256 of 607 pieces on buildings agreed, and 39 of the 50
    of 100 cells or more; none of 1853 crown pieces did, and none came above 10% at any
    shift within the claim.
- Of the flights that replay unchanged on main: `-231655`'s last decision now flies on
  to high ring station 1 rather than backing out of the margin, and `-225802` and
  `20261209-212420` do the same.
- New tests (`test_prior.py`):
  - the owner's case, with the outline short and the placement 0.5 m off;
  - a crown by a wall that a shift within the claim would cover;
  - a chimney and a hedge by the buildings.
- In Gazebo, four flights (`20261212-090945`, `-092302`, `-093234`, `-094127`), no
  margin broken in any:
  - `-090945`: through, 14 of 19 reported segments right. Station 1 was still skipped,
    for the neighbour's back wings, seen only as slivers at their edges with no more
    than 0.06 m² of their roof as the prior gives it. Without positive support they
    stayed bare crowns, as they should.
  - `-092302`: through, 14 of 20 right.
  - `-093234`: surveyed through, then a stall of the whole virtual machine took it out
    of offboard mode while it photographed.
  - `-094127`: through, 11 of 18 right.

  Replayed on main's code, these four decide as flown but for late headings. The rule
  agreed 27 of their 36 large pieces on buildings, against none before, and changed
  little where nothing blocked.

## Lesson

To compare what is measured with a map placed only within a stated error, compare each
piece as a rigid whole at every position the map may have. Cell by cell, with the error
as slack, things across a gap join. Before the map overrides a call the measurement
made for safety, ask for positive support: part of the piece measured as the map gives
it, where the map lies best. Judge each class of the map by whether it could be what
was measured: a hedge is not a 6 m wall, and a chimney on a roof is not a tree beside
it. And an outline drawn from airborne lidar lies short of a roof's eaves; it is not
where a wall seen from the side stands.

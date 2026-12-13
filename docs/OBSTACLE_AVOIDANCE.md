# Obstacle avoidance design

This document is the design for the obstacle avoidance part of M4. It was settled in
discussion on 2026-11-23 and revised after the design review on 2026-11-24: evidence of
free space (L2), evacuating with the capabilities left after a failure (L5), measurable
braking conditions (L3), what PX4 return actually does (L4), acceptance criteria
(section 5). Decisions are collected in section 7, technical details to check during
implementation in section 8, and the implementation order in section 9. If the
implementation changes anything, update this document to match.

Revised on 2026-12-04 for the direction set after an external review ([PLAN.md](PLAN.md),
section 1 and M4): no person in the loop from takeoff to landing; a forward and a
down-looking stereo camera (sensor class A+D, section 3); photos from above with a gimbal camera as level
0 of the viewpoint ladder; a site prior from open data that only adds caution; an abort
lands at the nearest spot known to be safe.

## 1. The problem

To inspect gutters the drone must fly close to the house: the viewpoint is 4.5 m from
the eave, at about eave height. The obstacles common around a house are concentrated in
exactly this range:

| Obstacle | Characteristics | Can a depth camera see it reliably |
|---|---|---|
| The house itself (walls, roof, chimney) | Large, static, already measured by M2 | Yes |
| Tall trees right next to the house (e.g. pines) | Irregular crown, branches sticking out, swaying in wind, may be much taller than the roof | The crown mostly; a single thin branch not always |
| Service drop wires (from the roadside pole to the house; the attachment point is often near the eave) | 1–3 cm in diameter, sagging, often against the sky | **No**: stereo depth basically fails on thin wires and textureless backgrounds |
| Roadside power lines, telephone lines, network cables | Same as above, long spans | **No** |
| Fences, clotheslines, flagpoles, antennas, satellite dishes | Thin or small | Partly |
| Neighbouring houses, garages, sheds | Large, static | Yes |
| People, pets, birds, cars | Moving | Sometimes |

Conclusion: **avoiding obstacles with sensors alone is not enough**.

**Scope at this stage: wires are not considered.** Avoiding thin wires autonomously is a
common hard problem across the industry (survey in section 6). This project does not try
to solve it at this stage. In real-drone flights the operator avoids sites with wires;
wires will be considered after the real drone. The focus of M4:

- Observation on arrival: the drone works out the site map and the way to evacuate by
  itself; classes B and C also work out the safe altitude (L0);
- Trees, especially trees with branches reaching above the eave (the M7 site is exactly
  this case, see section 7);
- Unrecorded obstacles (L2, L3);
- Always keep a way out: evacuate with the capabilities left after a failure (section 3,
  L4, L5).

The first goal of M4: **enter only space that has enough evidence, where the drone can
brake in time and still has a way out**. Where the evidence is not enough, do not go in;
photograph that gutter another way (the viewpoint ladder, L1); if that still fails, state
in the report that it was skipped.

## 2. Principles

This follows the design principles in [PLAN.md](PLAN.md), made concrete as:

1. **Safety comes from geometry, not recognition**. Obstacle avoidance depends only on
   positions and distances: coordinates of known obstacles, points measured by depth. A
   large model, or a site prior, may add an obstacle or widen a margin by itself, written
   as a geometric shape; nothing either says can make a leg flyable, and a margin is
   narrowed only where measured geometry agrees (PLAN.md principle 6). Until 2026-12-04 a
   model's obstacle took effect only after a person confirmed it; from takeoff to landing
   nobody is asked now.
2. **Observe first, then enter**. On arriving at a place, the first thing is to observe
   the surroundings: where to enter, roughly what the way to the target looks like, how to
   leave safely. The result is the site map and the way to evacuate, worked out by the
   drone itself (L0).
3. **Do not enter space that has not been seen**. A route may only pass through space
   backed by observation: 3D cells that depth rays actually crossed and confirmed free
   (L2). Anything not seen, or not seen clearly, counts as an obstacle.
4. **Move only in directions that can be seen**. Before every move, ask: can this
   direction get valid depth right now, covering the whole space swept from now until the
   drone has stopped (latency included)? If not, do not move. This way real-time braking
   (L3) works at all times.
5. **Always have a way out**. How to evacuate is set by the capabilities left after a
   failure (L5). Each time before going deeper, confirm that the battery is enough to get
   out and land. Normal evacuation is done by the drone itself and does not depend on the
   safety pilot seeing the drone; the failures that need the safety pilot to take over are
   written into the mission's entry conditions, rather than pretending not to depend on
   the safety pilot.
6. **Strategy follows hardware**. The same software is to be used on different drones:
   first define the sensor capabilities, then choose the safest strategy for those
   capabilities (section 3). Do not assume all drones are the same.
7. **Several layers of protection, with their common failure points stated**. L1–L3 share
   the same depth camera, the same pose and the same onboard computer, so they are not
   independent of each other: if the camera fails, mapping and braking fail together; if
   the pose is off, the map and the route are off together. Only PX4 (L4) and the safety
   pilot are independent of them. Which layers remain after each kind of failure is stated
   in L5.
8. **Works without a network**. All obstacle avoidance runs on board.
9. **Try everything before giving up**. If the front view is unclear, change the angle,
   the distance, the focal length; give up only when none of these works, and state "not
   inspected, reason" in the report. Risky viewpoints are never used.

## 3. Sensor capabilities and strategy

Which directions the drone can see, and how far, decides how it can fly safely. For
example, whether it can look up decides whether it can safely climb straight up. So first
define the capabilities, then choose the strategy by capability.

**Two kinds of camera, with different roles**:

- **Depth sensors** (depth camera, lidar) measure distance and decide how to fly safely.
  The classes in this section consider only them.
- **The photo camera** decides how much of the gutter can be seen clearly. A fixed level
  one sees a gutter from at most 16° above: its outer face and what stands above the lip,
  not the bottom, where wet leaves and silt lie. So from 2026-12-04 the photo camera is on
  a tilt gimbal and level 0 of the viewpoint ladder (L1) shoots from above; the level
  views are fallbacks. Even if the photo camera can tilt, it cannot measure distance: it
  can only be used to find obstacles (the sky check in L0). It cannot prove that a place
  is free, and it cannot make a drone count as class B.

**Definition of the capabilities**, written in the drone's configuration file (for example
`config/drone.yaml`). For each depth sensor:

| Parameter | Meaning | Current simulation |
|---|---|---|
| Mounting orientation | Yaw angle, pitch angle | Straight ahead, level |
| Tilt range | Whether it can tilt, and how far | Fixed |
| Field of view | Horizontal × vertical | 73° × 58° (29° up and 29° down) |
| Effective range R | Distance at which valid depth is obtained on leaves and walls | 10 m (`geometry.DEPTH_RANGE`, the default since 2026-11-30, when all six scenarios passed with it; 18.5 m before, just inside Gazebo's 19.1 m clip, still available with `WUKONG_DEPTH_RANGE=18.5`). This is the simulation's clip value; the real drone's value is measured for obstacle size and lighting (section 6), not copied from the manufacturer's spec |
| Latency t_d | From depth image exposure until the brake command takes effect: capture, transfer, computation, PX4 execution | Measured in simulation (section 8) |

**Each move is judged by the coverage at that moment**. Before each move, ask the question
of principle 4: does this direction have valid depth right now, covering the space needed
to stop (L3)? This depends on where the sensor points at that moment, not only on what is
mounted: once a tilt gimbal turns up, there is no coverage ahead, so only vertical moves
are allowed, not horizontal ones; with one depth camera each at the front, top and bottom
there is no such limit. Classes A, A+D, B and C below are examples of common configurations,
used to choose the default return and failure handling; they do not replace the judgement
for each move.

From these parameters follow three key capabilities: whether it can see straight up (to
confirm what is overhead before climbing), whether it can see straight down (to confirm
what is below before descending), and how wide and how far it sees horizontally. These
three give the classes below:

| Class | Typical hardware | What it sees |
|---|---|---|
| **A Fixed forward** | One fixed level depth camera (the current simulation) | Ahead, 29° up and 29° down, R about 10 m; straight up and straight down are blind spots |
| **A+D Forward and down** | One fixed forward and one fixed down-looking depth camera: the planned real drone (2026-12-04) | Ahead as A, and the column below; straight up is a blind spot |
| **B Sees up and down** | A depth camera on a tilt gimbal, or one depth camera each at the front, top and bottom | Gimbal: stop and turn, one direction at a time; three cameras: front, up and down at the same time |
| **C Omnidirectional** | 360° lidar (e.g. Livox Mid-360) plus a downward-looking sensor | All around horizontally at the same time; a Mid-360 in the standard mounting covers only −7° to +52° vertically and cannot see below, so descending relies on the added downward-looking sensor. R to be measured |

**Strategy for each class**:

| | A Fixed forward | A+D Forward and down | B Sees up and down | C Omnidirectional |
|---|---|---|---|---|
| Movement | Nose points in the direction of motion; climb and descent slope no more than the camera's vertical half field of view minus a margin (e.g. 20°); straight vertical climbs and descents only above the takeoff point | As A, and straight down wherever the down camera sees the column below free; straight up only above the takeoff point or back up a column it came down | When moving vertically, the sensor points up or down | Directions the sensor can see (for the Mid-360, not below) |
| Safe altitude | Not needed: return does not depend on it, and M4 does not measure it for class A | Not needed, as A | During observation, confirm that the space above H_safe is free and write that into the map; from low down it can climb while seeing above | Same as B, observation much faster |
| Return | Back the way it came, nose forward; it may take shortcuts through places it has seen | Back the way it came, as A, climbing back up the columns it came down | Climb straight up to H_safe (sensor up), fly straight back, descend straight down above the takeoff point | Same as B |
| Onboard computer failure | PX4 hovers, the safety pilot takes over; landing on the spot is only the last resort | Same as A | In M4 the same as A; PX4 automatic return is used only after it passes its own acceptance test (L4) | Same as B |
| Return battery | Computed from the length of the way back, plus a margin for waiting for the takeover and for landing | Same as A | Computed from the climb, the straight line and the descent, with the same margin | Same as B |
| Speed limit | The distance from detecting an obstacle to standing still (latency included) is less than the distance covered by valid depth (L3) | Same as A | Same as A | R is large, so it can be faster |

**Why class A returns the way it came**: class A's weak spot is the vertical direction; it
sees neither up nor down. Returning the way it came adds no new vertical movement: every
part is a path already flown, flying back the nose points forward, and braking works as
usual. "Climbing to the safe altitude", by contrast, is exactly a vertical movement it
cannot see, and it could rely only on what it saw earlier from the side. With a range of
only 8–10 m, seeing all of a column twenty or thirty metres tall from the side takes
several looks at different heights; that is costly and not reliable. Also, the camera is
fixed to the body and the drone tilts forward as it accelerates; the slope limit must
leave a margin for this.

**Why classes B and C climb to return**: once the vertical direction can be seen, a climb
has braking protection just like horizontal flight. Climb plus straight line is the
shortest path; there is no need to remember the way in, and it does not matter if the way
in is blocked by something new (a kite, a balloon).

**Class A+D, forward and down** (the planned real drone, 2026-12-04): the forward camera
sees what class A's does, and the down-looking one the column below. It cannot see
straight up, so it is not class B: it returns the way it came, as class A, needs no
H_safe, and an onboard computer failure leaves it hovering for the safety pilot. The down
camera adds a straight descent wherever the column below is seen free, which work from
above the roof needs (the drone comes down to a viewpoint over the gutter rather than
climbing to one), and a landing spot seen from above before landing on it (L5). A
straight climb has no live view: it is allowed only above the takeoff point (confirmed
before takeoff, L0) and back up a column the drone came down on the way in, which the
down camera saw on the way down; like the takeoff column, such a climb rests on what was
seen, not on L3. Elsewhere it climbs at class A's slope. An up-looking camera would make
it class B; that is weighed with the camera models before M6. Implemented 2026-12-05
(step 6b, `HouseTask._steep_ok`): a straight descent is planned anywhere and flown once
the voxel map has what it sweeps seen free, the down camera looking down from its top
first where it has not; a straight climb only in the open column or back up a column
flown down, as far as its top.

**Onboard computer failure**: PX4 return flies in a straight line to the nearest safe point
(L4). It cannot see obstacles and does not know our way in. Class A cannot use it and can
only hover and wait for the safety pilot; PX4's low-battery action must also be set to
land, not to return. For classes B and C to use it, the actual PX4 return trajectory when
triggered from any point on the route must first be verified (L4). This has its own
acceptance test; before it passes, classes B and C are the same as class A.

**Costs class A accepts** (confirmed): climb and descent slopes no more than about 20°
(about 18° with a 10 m range, see section 4, L2 "Swept space on a slope is lower"),
straight vertical climbs and descents only above the takeoff point; on an onboard computer
failure there is no automatic evacuation, it can only hover and wait for the safety pilot,
so class A missions have the safety pilot's presence as an entry condition (L5). The cost
of the slope rule was measured (2026-11-28, offline at 18.5 m, section 9, step 3): almost
none for detached houses; for the others the flight was 3–28% longer (row_end 325 → 336 m,
row_middle 285 → 350 m, two_storey 360 → 461 m). Confirmed again to keep the rule.

**One implementation**: return is always "find the shortest path in space confirmed free".
The space class A has confirmed is basically only the corridor it flew, so the result is
going back the way it came; classes B and C have confirmed the whole mission area above
H_safe, so the result is a climb plus a straight line. The classes differ in which space
they can confirm; there is no need for several sets of return code. The table above is the
result this algorithm should give, and it is also written as tests (section 5).

## 4. Layered design

```
Before flight  L0 Observation on arrival: after takeoff, observe first; work out the site map and the evacuation method (classes B, C also the safe altitude); the site prior only adds caution; nobody confirms
               L1 Plan check: check_plan checks the geometry against all known obstacles (exists; add shapes)
In flight      L2 Perception mapping: 3D grid; only cells that rays actually crossed count as free; unknown means obstacle
               L3 Real-time braking: the space swept before standing still must have valid depth and be free, otherwise brake
               L4 PX4 fallback: geofence, PX4's own failsafe (set by sensor class)
Abnormal       L5 Handling: evacuate with the capabilities left after a failure; return method by sensor class (section 3)
```

### L0 Observation on arrival (the first step of every mission)

A person arriving at a place first takes a look: where the trees are, where to go in,
where to come out. The drone does the same: after takeoff it first observes and works out
the following, and only then starts the inspection:

1. **Site map**: a 3D grid (L2), including the house, every tree (tree height, height of
   the crown bottom, crown extent), other obstacles, and which space has been confirmed
   free.
2. **Evacuation method**: by sensor class (section 3) and the failure table in L5.
3. **Safe altitude H_safe** (classes B and C only): defined below; classes B and C must
   also satisfy the invariant below.

**Definition of the safe altitude** (classes B and C):

> The safe altitude H_safe is an altitude value (relative to the takeoff point). Within
> the mission area, the space from H_safe up to the altitude limit has all been confirmed
> free, so at this altitude or higher the drone can fly, without any detection or
> judgement, along the shortest route (a straight line) to above any position in the
> mission area.

- **Only for classes B and C**. Class A return does not depend on it, and M4 does not
  measure it for class A: class A's camera sees only 29° up, with a 10 m range, so
  proving that the space above the whole mission area is free is costly and not reliable
  (section 3).
- **It is not a minimum flight altitude**. The drone can fly below H_safe, for example
  near a ground-floor window, lower than both the tree crowns and the roof. Below H_safe,
  where it can fly is judged from the site map and real-time perception (L1–L3).
- **Mission area**: the convex hull, in the horizontal plane, of the takeoff point and all
  planned waypoints, grown outward by a margin, and not beyond the geofence. "Any
  direction" holds only within this area; outside it nothing has been seen and nothing is
  guaranteed.
- **How it is obtained**: the top of the highest obstacle within the observed area, plus a
  margin. The precondition is that all the space above H_safe within the area has been
  **seen** by depth measurement and confirmed free; not seen does not mean nothing is
  there. The sky check can only raise it, never lower it.
- **One value per site**: computed for the site and the mission area; it differs between
  sites, and within one mission it does not change with position.
- **Holds only for static obstacles present at the time of observation**. Things that
  appear after the observation (kites, balloons, birds) are not covered. While the onboard
  computer works, L3 works as usual as an extra layer, but H_safe does not depend on it.
  The margin must cover the positioning error.

**Invariant: vertical evacuation is always possible** (classes B and C). The safe altitude
answers "how to fly once up high"; the invariant answers "when low, how to reach the safe
altitude without any judgement": at every position on the route, the vertical column
overhead up to H_safe (plus a margin) must be confirmed free. What it limits is **whether
anything is overhead**, not the drone's altitude: a position 3 m in front of a
ground-floor window, with no eave and no branch overhead, is allowed; positions under a
tree crown or under a porch roof are not.

- While the onboard computer works, classes B and C point the sensor up when climbing, so
  they see anyway; the invariant is there for an onboard computer failure. Setting the
  return altitude to H_safe is only one of the conditions for a blind PX4 return to be
  safe: which path it actually takes also depends on parameters such as the return type,
  rally points and the return cone, and must be measured in simulation (L4).
- **The invariant must hold before entering**: a failure may happen on the way there, not
  only after arrival. So before flying to a low position, the column above every position
  along the way must already have been confirmed free from outside; a class B drone
  looking up again after arriving is only a recheck.
- Class A does not require the invariant; class A evacuates by returning the way it came
  (section 3).

**How to observe**:

- The owner gives the lot before takeoff, where neighbours are close (on the map, `lot`;
  a site prior may give it later): every planned leg stays over it (`Limits.lot`, checked
  by `check_plan` and kept by the planner), decision 21. Only an emergency leaves it.
- The operator confirms that the open column above the takeoff point is clear. Class A's
  camera cannot see straight up, nor can class A+D's forward and down-looking cameras, so
  this is the only step that relies on human judgement, a question before takeoff that zero
  intervention allows (decision 17); it is also the only place where class A may climb or
  descend straight up and down.
  - **Its radius** is 3.5 m by default (section 9, step 3: the camera sees both sides of
    the body only about 2 m ahead). Where the spot allows less, the site gives its own
    (the map's `takeoff: open_column_radius`; a scenario's `open_column_radius`): the
    owner's driveway, between a garage, a porch roof and two crowns, has 2.5 m, and no
    spot on that lot has 3.5 m (2026-12-08).
  - **Leaving a narrow one**: a way out is flown, like every way, only where the swept
    body is seen free. Looking along it, the depth frame (73° wide) leaves the body's
    front corners unseen for about 2 m, and at the edge of a 2.5 m column they are no
    longer inside it: on the owner's driveway every way out was blocked there, by
    unseen space at the body's front corners (2026-12-09). So when a look along the way has not freed it,
    the drone looks at what first blocks it, once from each spot, if that is space not
    seen at all (no hit there or next to it: rays stop short of what they hit), out of
    the frame along the way and within the frame looking at it (`VoxelMap.blocking`,
    `HouseTask._look_at_block`).
  - **Margins stop at its edge**: where the drone's body (the explore radius and a
    voxel, 1.75 m) is wholly inside the column, a no-fly zone counts only by its part
    inside the column (`Limits.column_radius`, in `check_plan` and the planner). What
    stands outside is the column's edge away, at least the body's reach, and the
    operator's look holds the column clear; a crown's 3 m margin reaching in from beside
    a driveway would otherwise close it, and with it the way home. A height field's
    cells count as inside from a cell's width in: what stands just outside the column
    puts cells across its edge. A leg across the column's edge is checked in two parts,
    as the planner checks each point (Codex, PR 27): inside, by what stands inside; out
    of the column it starts at the edge, where a plan may start, within a margin, and
    goes no nearer than there; into it, no nearer than the nearer of its ends, so that
    the way home may come in past a crown beside a driveway, and from within its margin.
- Extend M3's scan: first rise above the takeoff point and turn a full circle to look
  around (M3's existing look-around), then move only into space already seen, looking as
  it goes, high first, then low (the same as M3's layered scan). M3 looked only for the
  house; now everything that is neither the house nor the ground is recorded.
- Tree height: approach the tree from outside the crown margin, and rise until the
  treetop is visible. Crown bottom: look from the side at eave height. Both are heights of
  depth points; there is no need to recognize that this is a tree.
- **Sensor limits**: class A's depth camera sees only 29° up and 29° down, with a 10 m
  range (the simulation's clip value, see section 3). The mission area reaches out to
  45 m; it cannot all be seen from one point, only while moving, so observation is fairly
  slow. When the house is more than 10 m from the takeoff point, the look-around above the
  takeoff point cannot see the house either; the drone must first move towards the house,
  looking as it goes (section 8). Class C's lidar can make this step much faster
  (section 6).
- **Sky check**: a supplement not limited by the depth range, **which can only find
  obstacles, not prove space free**. With the camera level, at altitude H, anything
  higher than H must appear above the horizon. So if something that is not sky appears
  above the horizon, there may be an obstacle higher than H nearby: raise H_safe, or go
  over and measure it. Conversely, "all sky" can neither write unknown space as free nor
  lower H_safe: "is this sky" is recognition, and backlit treetops and thin branches may
  both be taken for sky. Rules of use:
  - Anything uncertain counts as an obstacle;
  - Only while hovering with the body level;
  - It cannot make a drone count as class B (class B requires measuring distance upward).

  Distant hills and buildings also appear above the horizon and are taken as obstacles;
  this only errs on the conservative side, and they can be excluded by the parallax
  between two positions (section 8). Class A does not need H_safe, so the sky check is not
  on M4's critical path.
- **The site prior** (decision 20; `wukong_mission/prior.py`, 2026-12-06): what open
  data shows of the site before takeoff, as heights over a grid of 0.5 m cells in two
  layers, buildings and everything else (trees, poles), each cell keeping the highest
  surface in it, as a lidar's surface does. It says when the data was taken and how far
  off its positions may be (`position_error`, 2.5 m by default: the takeoff point's
  position comes from a satellite fix; 3.5 m from the open lidar, whose datum differs from
  the fix's by about a metre), and may carry today's weather. The map points at it
  (`prior:`); in simulation it is made from the scene with errors put in
  (`sim/prior.py`), from the owner's town's open lidar by `wukong_mission/lidar_prior.py`
  (PLAN.md M4, step 6). A scene drawn after a real site is checked against that site's
  prior before it is flown (`sim/scene_check.py`, 2026-12-10): a wall or a crown drawn
  where the lidar sees nothing makes the drone avoid what the site does not have. What the
  prior does, never more than add caution:
  - Before takeoff: snow lying on the site means no flight (the gutters may be under it);
    something 2.5 m tall or more that it shows in the open column above the takeoff point
    asks for another spot. It shows it where it shows it: the operator looked at the
    column and confirmed it clear, and the prior checks that look rather than doubting it
    as far off as the prior may be. Lower things (a car, a bin, a fence) are in the
    operator's plain sight and may have moved: the town's lidar shows a car parked on the
    owner's driveway (`prior.PLAIN_SIGHT`).
  - It is placed by what the drone measures (`prior.place`): from the first look round,
    each time there are new scans and afresh, every shift within its stated error is
    scored by how far its buildings' heights lie from the points measured, binned into
    the same cells the same way; the shifts scoring nearly as well as the best, more of
    them where heights fit worse, and a step more, say how far off it may still be, at
    least 0.5 m. A prior that lines up with nothing within its stated error stays
    unplaced.
  - Once placed, from the survey on, its buildings other than the house to inspect, and
    everything else on it, are no-fly zones beside those of what the drone has seen,
    with the margins of their kind, each grown by how far off the prior may still be.
    Known before they are seen, they keep stations and ways off woods and neighbours,
    and they hold what the depth cameras miss, such as a bare tree's twigs. The house is
    left out: the drone measures it closely, and photos from above need margins as tight
    as measured geometry allows; it is the prior's building overlapping the outline
    measured. Unplaced, the prior adds no zone: grown by all of its position error, its
    margins reached the takeoff point of `tree_front_prior`. Discovery flies by no zones
    at all: it moves only where the voxel map has seen the way free and nothing stands
    ahead, near the open column. Two things of it are no zone (2026-12-08): of the rest,
    what stands lower than 2.5 m (a car, a fence, a hedge: solid to the depth cameras
    whenever the drone flies that low, and it may move; a car parked on a driveway when
    the data was taken, grown by the tree margin and the prior's error, closed the space
    round the takeoff spot up to 7 m), and its cells in the open column where it now
    lies, which the operator's look stands for, as before takeoff.
  - A margin is narrowed only where measured geometry agrees (decision 20), in three
    ways:
    - A building cell the drone has measured as tall as the prior gives it is left to
      the zones of what was seen, whose margins are measured, rather than keeping the
      prior's error on top (across close_neighbours' 2.4 m gap that half metre kept the
      roof ring off the east eave).
    - A building of the prior measured in part is placed by itself, near where the
      whole prior lies, and the rest of it keeps its margin grown by its own error, where
      that is smaller (`prior.place_each`): a building is rigid. In Gazebo the whole
      prior was placed within 1.04 m, and the unmeasured part of close_neighbours_prior's
      east neighbour, its margin grown by that, closed every viewpoint of the house's
      east gutter over the 2.4 m gap; placed by itself, within 0.75 m.
    - A piece of what the drone measured lying on one of the placed prior's buildings,
      90% of its cells or more within the prior's error, but no more than half a metre,
      of the building, with none of its crowns or poles that near, and no more than
      0.5 m above the building's roof, is that building and keeps the buildings' margin,
      whatever the rules that tell a roof from a crown made of it (decision 18 froze
      them). Lower is the building too: its walls and gutters, seen from the side. A
      whole piece, not cell by cell, and not further: a tree missing from the prior,
      standing by a wall or in a 3 m gap, lies mostly off the buildings, and stays a
      crown (Codex, PR 20). Without this, offline, a piece of close_neighbours' own
      roof, seen from the side, was taken for a crown and filled out to 1 m above the
      roof, and its 3 m margin closed the trail home along the west eave; behind
      tree_front's garage, its walls and edges were taken for a bare crown, and its
      4.5 m did the same. A branch over a roof stands higher than the prior's roof, and
      stays a crown.
      The prior may lie anywhere within its claim, and a building is rigid: a piece that
      holds half a square metre measured as the prior gives the building where the prior
      now lies, on its cells away from their edges, is that building if 90% of it lies
      so at one shift within the claim (`prior.agreed_pieces`, 2026-12-12). The owner's
      lidar outlines stop 0.5 to 0.9 m short of a roof's edge; with the prior placed
      0.5 m off, a neighbour's wall under its edge, seen from the side, lay more than
      half a metre off, its roof seen in part stayed a bare crown, and its 4.5 m closed
      the way home. The positive support is what keeps a tree missing from the prior, by
      a wall, a crown, whatever shift puts the building under it (Codex, PR 20). The
      crowns or poles near are the prior's rest 2.5 m high or more, not on a building's
      cell higher than its roof: lower is in plain sight (a hedge, a car, a bin by a
      wall), and higher on a roof is on it (a chimney, which the lidar classes with the
      trees); neither is what was measured beside it.

    The rest of the prior, its trees above all, stays wherever it is, seen or not: of a
    bare tree the depth cameras see some branches and, between them, the ground. A tree
    taken down since stays an obstacle, which costs a viewpoint, never a margin.
  - What the drone has flown through is free of what the prior shows, wherever the
    prior is placed since (2026-12-11): a leg along the path flown, all of it within
    0.1 m, is not held to the prior's zones, only to those of what was seen
    (`check_plan`'s `flown`; `Mission` keeps the points, each takeoff and go-to reached,
    and `HouseTask.trail` holds the same). Placed afresh at every decision, the prior
    moves, and its stated error, the spread of the shifts that fit nearly as well, can
    grow as more of the site is measured where heights fit worse. In the owner's scene
    in Gazebo it went from 1.37 m to 1.75 m and moved 0.5 m west over the survey; a
    neighbour's chimney, classed with the rest by the lidar and so keeping a tree's
    margin, came within 4.3 m of a leg flown, inside its 4.75 m, and that leg was the
    only way home seen free: the survey ended with no photo. Each placement holds as it
    claims, so a leg clear of the prior where it lay then is clear of it wherever both
    say it may lie; and the drone has been there. What was seen since still counts on
    every leg, flown or not (row_end, 2026-11-30).
- The observation result is stored in a local site map (`config/local/`, not committed).
  The next time the same site is flown, it is read as a prior, like the open data fetched
  before takeoff, and rechecked after takeoff (trees grow, new things may have been put
  there, snow lies on the roof); where the observation disagrees with the map, take the
  more conservative value. Until 2026-12-04 a person confirmed the map once from a top
  view; from takeoff to landing nobody is asked now ([PLAN.md](PLAN.md) section 1).
- **The altitude limit** is to be raised from 20 m to 30 m (`Limits.max_altitude` and the
  PX4 geofence; not done yet, the code still has 20 m). This covers big trees of about 25 m plus a margin. The M7 site needs
  about 20 m (section 7, decision 1: its spruce is about twice the ridge's height). When H_safe exceeds the limit, a class B or C mission is not
  feasible; tell the user why.

### L1 Plan check (extending the existing check_plan)

The existing `check_plan()` already supports boxes, rotated boxes and cylinders. To add:

- **Two-part trees** (trunk plus crown, vertical cylinders): a conflict when the shortest
  distance to a route segment is less than the radius plus the margin. The space below
  the crown is treated as crown too: branches droop and sway in the wind, and under the
  crown the drone cannot see above.
- **Margins by type** (implemented 2026-12-02): house 2 m (existing), tree 3 m. Both are
  parameters (`Limits.margin`, `Limits.tree_margin`); these values
  are provisional and will be tuned on the real drone. A bigger margin is not always
  better: the margin only needs to cover the positioning error, branch sway and control
  overshoot; any bigger and the viewpoint is pushed too far away, the photos are not
  sharp, and fewer gutters can be inspected. Recognition is kept to what geometry shows:
  a building is told by its roofs, and everything else seen keeps the tree margin, a
  crown, a pole or what cannot be told alike. A no-fly zone may carry its own margin,
  and the pre-flight check and the planner use it. One exception (2026-12-03): while
  surveying, a bare crown keeps 1.5 m more (`SurveyConfig.bare_clear`). Its twigs, 2 or
  3 cm thick, are too thin for the depth camera, so more of it may stand past what was
  seen. A crown is bare when under 40% of its outline's cells hold a point
  (`heightmap.bare_crowns`): branches with gaps, seen from above as lines across the
  outline. The photos, planned once the crown has been seen from all round, keep 3 m.
  What only the frames in flight saw of a bare crown keeps the crown's margin, and what
  they saw of a neighbour, more than 1 m outside the house's outline, the buildings' 2 m
  (L2, 2026-12-03).
- **Getting out from inside a margin** (implemented 2026-11-28): with a short effective
  depth range, some things are seen only when the drone is right in front of them, and by
  then the drone may already be inside their margin. The plan must get out first: no leg
  comes closer than its start (in steps of one eighth of the margin), and until it is out
  it may only move: no hover, scan, photo or decision. Class A goes back along the way it
  came, nose forward, to outside the margin, and plans again from there. When the start is
  inside the body of a no-fly zone (the body in the height grid is at most one cell larger
  than what was seen, and 0.1 m from the wall counts as inside), no point on any leg may be
  deeper than the plan's start (tolerance 2 cm; depth is the distance to the nearest point
  outside the zone, sideways or upward); deeper than the margin, no plan is accepted
  (changed 2026-11-29 after code review: before, inside the body any direction was
  allowed, so a plan could fly further in first and then come out). The way back may
  itself come nearer something seen since than the drone is: a leg flown before, past a
  corner seen only now. The check refuses it, and then the drone moves straight out, the
  shortest level move that leaves every margin, goes nowhere nearer, and sweeps only
  space seen free (`HouseTask._step_out`, 2026-12-03). On tree_corner, with the
  neighbour's front in the way (L2), the drone went round the neighbour's far side, more
  of it seen there put it within the margin, and with no way out but the trail it landed.
- **Checking the route by sensor class**: the space each leg sweeps (body and rotor discs,
  plus margin) must lie in cells confirmed free (L2); class A also checks the slope of
  each leg, and vertical legs only above the takeoff point (class A+D also descends
  straight down where the column below is seen free, and climbs back up a column it came
  down); classes B and C check the
  invariant, and against the map from before entering (L0). The check is continuous: when
  sampling points along the route, the body at each sample point is enlarged by half the
  displacement between neighbouring sample points, so on a diagonal leg the corners of
  cells swept between sample points are not missed either.
- **Viewpoint ladder**: like a person, if one way does not work, try the next (revised
  2026-12-04: level 0 is new, the others moved down one):
  0. **From above** (implemented 2026-12-05, `pathplan.above_viewpoint`,
     [PLAN_LOG.md](PLAN_LOG.md) M4): the gimbal
     camera looks down into the gutter from above and just outside the eave. Over the
     simulated lip (0.13 m above a bottom 0.16 m wide) the bottom shows from about 40°
     above for the strip along the house, about 58° for half of it, and nearly straight
     down for most of it. The 2 m margin is kept from the roof plane, not only from the
     eave: straight above the gutter at 2.5 m is 2.2 m from a 28° roof but 1.9 m from a
     42° one, so on a steep roof the viewpoint moves out and up (0.5 m out and 2.7 m up is
     2.3 m from a 42° roof, looking about 80° down). Above a narrow gap between two houses
     it keeps the margin from the neighbour's eave too. This is the only view into a
     gutter that faces a close neighbour. Where nothing 0.7 to 2 m out is free (the
     lot's line just past the gutter, a neighbour's roof or chimney within its margin),
     nearly straight above the gutter, 0.2 or 0.45 m out, and higher, up to 7.7 m above
     the lip, lowest first (2026-12-09, a narrow lot; knowledge episode "a long side on
     a narrow lot").
  1. **Front, camera level**: the standard viewpoint until 2026-12-04, 4.5 m from the
     eave. It shows the gutter's outer face and what stands above the lip; a section seen
     only this way is reported as partly inspected, never as clean.
  2. **Side**: move along the eave to outside the crown margin and shoot at an angle, or
     move further back and higher (the shooting distance still within what the camera
     allows). Implemented 2026-12-03 (`pathplan.side_viewpoint`): when no front
     viewpoint works, viewpoints 2 to 6 m along the eave at the front's distances and
     heights; the one seeing most of seven points along the section, if it sees at least
     3 of them, by the prediction below on the survey's points (`PointSight`). Only
     where the space round it, out to the house margin, was seen free (L2): it goes
     where less was looked at, and there a building never seen is neither a no-fly zone
     nor in the way of the prediction. And the part of the photo that is judged must
     hold nothing of another building's roof edge, where its gutter is
     (`pathplan.shows_others`): the crop the judge gets, from the viewpoint facing the
     section, each edge point taken 0.45 m higher and lower too (the altitude estimate's
     error in Gazebo; a gutter nearer than ours moves in the picture more than ours).
     Along the gap between two houses the neighbour's gutter, facing ours and nearer the
     camera, was in that part and judged as ours. A crown within the tree margin of
     another building may hide some of that building, its edge too: there it counts as
     the building's edge at the lowest edge near it (`HouseTask._against`; in Gazebo
     the spruce trimmed to tree_corner's neighbour hid the neighbour's front corner, 2.6
     m from the nearest part of it seen). Until 2026-12-03 a point counted as seen only if
     the line to it kept the margin from every other building: that gave up every view
     of a gutter facing a neighbour 3.5 m away, also those where the neighbour's gutter
     is below or beside the part judged.
  3. **Telephoto from afar**: shoot down with a gimbal from further away and higher,
     relying on telephoto or zoom to see clearly. This needs a gimbal and an optical zoom
     (a digital zoom adds no detail). In the M4 simulation, add a tilt gimbal and a
     variable field of view.
  4. **Nothing sees clearly**: mark it in the report as "not inspected: blocked by
     branches", and state: branches reach above the eave, this section is likely to
     collect leaves and pine needles; trimming the branches and a manual check are
     recommended.

  Before flying to each level, first make a geometric prediction: cast rays from the
  candidate viewpoint to the sample points of this gutter section; the fraction of rays
  that pass through occupied grid cells (tree crown) is the fraction blocked; then compute
  the gutter's resolution in the photo. Candidates whose prediction fails are skipped
  directly, without flying there to try. Real tree crowns have gaps and the camera's
  resolution is high, so a partly blocked gutter can often still be seen clearly; the
  prediction therefore excludes only what clearly will not work: **for the occlusion
  prediction, unknown cells count as transparent**. In the safety check, unknown always
  counts as an obstacle; the two uses are opposite and must not be mixed in the code.
  For the side view this is a 0.25 m voxel grid of the points the survey saw: a ray is
  blocked only by a voxel holding a point. The front view still uses the height map,
  which stands everything from the ground up to the top seen: right for a roof, but under
  a crown it hides what the gaps between branches show (on tree_corner it hid the south
  eave's west end from every viewpoint clear of the spruce, where the scene's branches
  hide little of it).

  After shooting, Claude judges whether the inside of the gutter can be seen clearly in
  the photo (the judgement gets one more result, "unclear"); if unclear, go up one level.
  Claude only decides "whether to try another way and shoot again", not whether the drone
  can fly: every viewpoint and route still goes through the safety check. Hover while
  waiting for Claude's answer; on a timeout or with no network, continue by the geometric
  prediction and judge the photos afterwards.
- **Route detours**: when M2's ring route meets an obstacle, switch to a feasible path:
  the existing grid A* plus the constraints of trees and sensor class.

### L2 Perception mapping (extending M2's orbit scan)

M2's orbit scan already gets a point cloud of the whole area; at present it is used only
to fit the house. Extend this to:

- Write the depth measurements into a **3D grid** (for example 0.25 m voxels).
- Points inside the fitted house box are classed as house, ground points are removed, and
  **all other points are obstacles**; there is no need to know what they are (this fits
  "safety comes from geometry, not recognition").
- The grid has three states: occupied, confirmed free, unknown. **A route may only pass
  through space confirmed free**; unknown space counts as an obstacle. The sparse parts
  of a tree crown are therefore safe too: not seen clearly, not flown.
- **What counts as confirmed free**: only the cells that valid depth rays actually
  crossed, up to the cell before the hit point. Space hidden behind, invalid depth (sky,
  reflections, overexposure when facing the light), and anything beyond the range are all
  unknown.
- **Pixels without a return**: in Gazebo this means nothing within the camera's clip
  distance, so the whole ray is free. A real stereo camera also gives no return where it
  cannot match (sky, strong light, a textureless wall), and there it proves nothing. But
  if no return always counted as unknown, open space would have no confirmed free space at
  all: at 6 m high, nothing within a 10 m range is hit, and class A could hardly move. So
  this is a parameter (`VoxelConfig.no_return_free`: how many metres of a ray without a
  return count as free): in simulation it is the effective range R; on the real drone the
  value must be measured (section 8), and it also affects hardware selection (section 6).
- **Occupied wins**: once a cell has been hit, later free rays cannot easily turn it back
  to free. A stereo camera may match the wall behind a thin branch, and that ray then
  "passes through" the branch. So confirming free needs observations from several frames,
  preferably from several angles, and a cell that has been hit needs more evidence to be
  cleared. A new hit turns the cell occupied at once, and earlier free rays (including the
  two kinds of "free" below that do not come from rays) no longer count, because something
  may have come in; only free rays after the last hit can clear it.
- **Transform with the pose at imaging time**: each depth frame takes the full pose at its
  timestamp (position, heading, pitch, roll) and is then transformed to world
  coordinates. The existing `DepthCamera` processes the next frame with the pose passed in
  when the snapshot was requested (position and heading only), which suits hovering
  scans; in flight the body tilts forward 5–15°, and a 10° error at 10 m is about 1.7 m.
- **Cannot see close up**: a level camera cannot see close beside, above and below the
  body. When checking the space a route sweeps, the half of the margin behind the drone is
  not checked (the drone is already there, and leaving it will not enter it); close space
  ahead must have been seen from an earlier position (it is seen when flying in along a
  straight line), or be the operator-confirmed open column above the takeoff point, or a
  place the body has been. These two kinds of "free" that do not come from rays count as
  one observation only; a later hit turns them occupied as usual.
- L0's observation on arrival and the mapping in flight use the same grid. Return also
  finds its path in this grid ("One implementation" in section 3). Implementation:
  `wukong_perception/voxels.py`.
- **What the frames in flight see of a bare crown is in the way too** (2026-12-03): the
  no-fly zones L1 keeps its margins from are made of the scans alone, and the grid's
  occupied cells only keep space from counting free. Offline, tree_front flew south
  between two ring stations along the bare crown's east side; the frames on the way saw
  its branches, the scans there faced the house, and a way check came 2.5 m from the
  branches, 5.4 m from every zone. Now an occupied cell 0.8 m or more above the ground and
  more than 0.5 m from every zone is what the zone nearest it along what was seen is:
  from the cells within a zone's margin on through cells within 0.5 m of each other. Of
  a bare crown, it is a zone of its own with the crown's margin
  (`HouseTask._seen_in_flight`). The survey, the photo plan and each move, once the
  frames of the way there are in the grid, plan against it. The rest seen only in flight
  was left out: taken in whole, it stopped tree_corner (section 9).
- **And what they see of a neighbour** (2026-12-03): what is nearest a building along
  what was seen and lies more than 1 m outside the house's outline as measured so far
  keeps the buildings' 2 m (early in the survey that is some of the house's own roof as
  well: a building all the same). In Gazebo the way to a tree_corner ring station stopped for a look over the
  neighbour's front roof, seen only in flight, 1.6 m from it. Within 1 m of the outline
  it is the house's own, left out: the frames in flight are not lined up as the scans
  are, and a roof seen in them can stand a little off. A dense crown's is left out too:
  the scans see it whole. Replayed, no recorded house flight makes another decision for
  it.

**No "free-ray capping"**: M3's `heightmap.FreeSpace` records, for each horizontal cell,
the lowest height a ray crossed, and takes everything in the cell to be lower. This holds
only for things standing up from the ground (walls, trunks). Branches, eaves and porch
roofs hang above: rays pass under them, and there is still something above; a branch may
also be right beside a ray. So it cannot be used to authorize M4 routes. M3 currently uses
it to cap the cells not seen within the building extent (`house_task.py`); for houses the
risk is small (the protruding parts have usually already been measured from outside), but
there is no guarantee. Replace it too once the 3D grid is done (section 8).

**Near-ground blind zone the camera cannot see (found in M3)**: class A's camera looks down
at most 29°. At 6 m high, the nearest ground it can see is about 11 m away. With a 10 m
range, at 4.5 m high it can see only a ring of ground 8–9 m away, and above about 4.8 m it
cannot see the ground at all. So the space below and close to the drone is always "not
seen" space. Remedy: class A descends diagonally at a slope of no more than 20°, so that
the space it will pass through is in the camera's view and seen before it flies there;
classes A+D, B and C look down when descending; if needed, take another look from a
different height. Positions that still cannot be proven free are not visited, and the
gutter there is photographed another way by the viewpoint ladder, or skipped. Because of
this, class A cannot reach some low viewpoints; this is an accepted cost.

**Swept space on a slope is lower (2026-11-29)**: the body is taken as a vertical cylinder,
so on a slope the space it sweeps is lower than the route (higher when climbing) by about
1.3 m: the half height of 0.75 m, plus the 1.5 m radius times the slope. The camera can see
this part only from far enough back on the same slope, and that must still be within the
range; the space below where the slope starts can only be seen during the straight flight
before the slope. Simulated in open space (10 m, one frame per metre in flight): descending
straight from a hover, it cannot descend at all; after first flying level in a straight
line for 3 m, at 18° it descends 6.5 m in one go, at 19° it stops after 3.9 m, at 20° it
stops after 3.1 m. At 18.5 m, 20° can descend all the way in one go, but again only after
flying level first. So class A's climbs and descents: the slope is no more than the slope
the camera can see while flying (`explore.seen_slope_deg`, computed from the effective
range: 20° at 18.5 m, 18.1° at 10 m); when the swept space is not yet confirmed free and
there is no long enough straight level flight in the same direction just before, first fly
level in a straight line in its direction for 3.5 m (`ExploreConfig.lead_in`). Preceding
legs in the same direction and with the same slope count as one slope; count back to the
level flight before the start of the slope; climbs and descents with a different slope do
not count as level flight (changed 2026-11-29 after code review). The rule has not been
relaxed; it only matches more closely what the camera actually sees.

**Straight up is also a blind spot**: class A's camera also sees upward only within a
limited angle, and branches right above the drone are not seen close up. So class A does
not climb vertically (except above the takeoff point), nor does class A+D (except also
back up a column it came down); classes B and C point the sensor up when climbing.

### L3 Real-time braking (the last perception-based line of defence in flight)

L1 and L2 are both "think first, then fly"; L3 handles what the thinking missed: branches
blown in by the wind, unrecorded obstacles, things that appeared after the observation
(kites, balloons), positioning drift pushing the route off.

- **The sensor faces the direction of motion**. At present M2 turns towards the photo
  target while moving (`look_at`), so the camera cannot see ahead. Change to: while
  moving, the nose points in the direction of motion, and the drone turns to the target
  after reaching the viewpoint. The turn itself is done in place. When class B moves
  vertically, turn the sensor up or down.
- **Braking condition**: from the current speed v, the drone first travels v·t_d
  (latency, section 3) before it starts braking, then the braking distance d_b(v) before
  it stands still. Over this whole stretch, the space swept by the body (radius plus
  margin) must:
  - be within the valid coverage of the latest depth frame, and be confirmed free;
  - be at least the margin away from the nearest depth point.

  If not, brake and hover at once. Pixels in the corridor without valid depth (sky, facing
  the light, reflections) count as unknown, and unknown means brake; they are not taken as
  free. This also applies during return.
- **Speed limit**: the depth stream may stop at any moment, and a stop is confirmed only
  after the timeout t_out; during that time the drone keeps flying at its speed. So the
  maximum speed must satisfy: the distance covered by the last valid depth frame ≥
  v·(t_out + t_d) + d_b(v) + margin. For example, at 3 m/s with a 0.5 s timeout: 1.5 m more
  during the timeout, 1.5–2 m of braking, plus latency and margin, about 4–5 m in all,
  within 10 m. The real drone's speed is set after its effective range and latency are
  measured (section 3).
- **Deciding that depth has failed**: no **new** depth frame for more than t_out
  (provisionally 0.5 s): hover at once; still not recovered after several seconds: handle
  it by L5. "New" is judged by the image timestamp, not by message arrival: a steady stream
  of old frames whose timestamps do not advance also counts as a stop. If the image has
  data but there is not enough valid depth in the corridor (e.g. facing the light), handle
  it by the braking condition above.
- **Common failure points**: L3 and L2 share the depth camera, the pose and the onboard
  computer (principle 7). If the camera fails, both layers fail together; if the pose is
  off, both layers are off together. What then remains and what to do: see the failure
  table in L5.
- **L3 does not work on thin wires** (section 1).

### L4 PX4 fallback

- **Geofence** (PX4's `GF_*` parameters): a horizontal radius and a maximum altitude
  centred on the takeoff point (for classes B and C at least H_safe plus a margin). The
  fence is what happens after crossing a line, not a wall: on a breach PX4 triggers the
  set action (`GF_ACTION`, v1.17 default 2 = hover; `GF_PREDICT`, for predicted breaches,
  is off by default); by then the drone is already over the line, and braking still takes
  some distance. So the fence must be larger than the mission area by the braking distance
  and the positioning error, and it cannot be taken as a guarantee that "it will never
  cross".
- **PX4's failsafe**: on loss of the offboard signal, low battery or loss of position,
  PX4 acts by itself. It cannot see obstacles and does not know our way in. Return in
  v1.17.0 (checked in the source code): `RTL_TYPE` defaults to 0, flying straight to the
  nearest safe point (the takeoff point or a rally point); it first climbs to
  `RTL_RETURN_ALT`, default 60 m, higher than our altitude limit (20 m now, 30 m
  planned), so it must be changed; within `RTL_MIN_DIST` (default 10 m) of the return
  point, it lowers the return altitude according to `RTL_CONE_ANG` (default 45°). Return also depends on a valid
  global position and a home position that has been set. Set by sensor class (section 3):
  - **Classes A and A+D**: offboard loss (`COM_OBL_RC_ACT`) set to hover, and the safety pilot
    takes over; the low-battery action set to land.
  - **Classes B and C**: in M4 at first the same as class A. To change to PX4 return on
    offboard loss, first verify: when return is triggered from any point on every leg
    about to be entered, the space swept by PX4's actual climb, level flight and final
    descent has all been confirmed free; `RTL_RETURN_ALT = H_safe` is only one of the
    conditions. Method: in SITL, trigger return from many places and in many states
    (hovering, moving, while turning), record the actual trajectory and compare it with
    the map. This has its own acceptance test; if M7 uses class A hardware, it is not
    needed.
  - The safety pilot can take over at any time by switching mode on the RC. Class A
    and A+D missions depend on the safety pilot (the entry condition in L5), and so do class B
    and C missions until PX4 automatic return passes its acceptance test.
  - Other PX4 return parameters, and how to change parameters in flight, are checked
    during implementation (section 8).
- PX4's built-in Collision Prevention works only in Position mode and does not apply to
  offboard, so we implement L3 ourselves.

### L5 What to do after braking, and which way to return

**Return method by sensor class** (section 3; replaces the A* path search in the existing
`route_home`):

- **Classes A and A+D: back the way it came**. Fly the flown path in reverse, nose
  forward, with L3 working as usual; it may take shortcuts through places it has seen.
  A leg flown again is checked against what was seen since, not against the site
  prior's zones, which a placement may move (L0, the site prior).
  Class A+D climbs back up the columns it came down (section 3). Finally descend
  straight down above the takeoff point (flown on takeoff). If braking stops it: hover,
  add the new points to the grid, and go around within the space seen; if it cannot go
  around, hover and wait for the safety pilot.
- **Classes B and C: climb straight up to H_safe** (sensor up), **fly straight back** to
  above the takeoff point, **descend straight down**. If braking stops it on the straight
  line: hover, add the new points to the grid, and go around at H_safe (the known
  obstacles at this altitude are all below, so going around is simple), or climb a little
  higher.

**Mission entry conditions**: class A and A+D missions, and class B and C missions before PX4
automatic return passes its acceptance test, require the safety pilot to be present and
able to take over with the RC at any time. How to take over when the safety pilot cannot
see the drone (e.g. behind the house) is to be settled before the real drone (section 8).

**Battery**: each time before going deeper (entering a new leg of the route), first
confirm that the remaining battery is enough: to get out from there in this class's way,
plus the time waiting for the safety pilot to take over, plus landing and a margin. If it
is not enough, do not enter; return instead. Waiting until the battery is below what
return needs is too late: by then there is no room for waiting or detours. Landing on the
spot is only the last resort: below a class A drone there is often an unseen blind zone.
In the cold the battery holds less; the budget counts it.

**Where to land** (2026-12-04): an abort lands at the nearest spot known to be safe, not
straight down wherever the drone is, which may be above a roof or beside a crown. Safe
spots are the takeoff point and open ground seen free from above, with nothing
overhanging. Placing the drone does not show that the column above it is clear: the person
who places it confirms that before takeoff (L0), and a site prior that shows a crown over
the spot asks for another spot. Planned routes stay over the owner's lot; the owner agrees
with the neighbours before the real flights that in an emergency the drone may cross their
lots and land on open ground in their yards, so those count as safe spots only in the
"Seconds" row below, or when home cannot be reached in time. The site map keeps the safe
spots, with the time to reach each. How soon to land decides how far to go:

| Situation | Time | What to do |
|---|---|---|
| The battery runs down as planned | Foreseen | The budget above keeps enough at every moment to reach a safe spot with a margin; at that line, go home. It never becomes an emergency |
| The weather turns (wind rising, a storm coming) | Minutes | Before takeoff the forecast is checked and the mission refused in a storm or strong wind; in flight, PX4's wind estimate over a limit sends the drone home early |
| A sudden battery fault or a strong gust | Seconds | First move level away from walls and crowns into open space (a few seconds), then land at the nearest safe spot; no climb, no gap |
| A motor or power failure | None | PX4 comes straight down; a hardware failure, counted apart |

A hold that nobody takes over goes back the way it came after 60 s
(`MissionConfig.handover_wait`, `Mission._back_out`) and lands at the takeoff point. Every
leg of the way back was flown already; it cannot guard against something moved into the
way since, the risk accepted as for a depth failure below. Until 2026-12-12 it landed
where it held, and in the owner's scene in Gazebo that was once on the roof. Before the
real drone it still needs a nearer safe spot for when the battery cannot reach home. A
safe abort is never a safety failure ([PLAN.md](PLAN.md) section 1, outcomes); landing
on a roof or in a tree is.

**What remains after a failure**: for each failure, state the remaining capabilities, the
allowed actions, how long to wait, and who is in control.

| Failure | Remaining capabilities | Allowed actions | Wait limit | Control |
|---|---|---|---|---|
| GPS degrades, local pose still trustworthy (under trees, next to walls) | Depth, local pose, L2, L3 | Hover, do not enter new space; back out to open space within the space confirmed free (classes B and C can climb while seeing above; GPS is usually better higher up); return after recovery | Tens of seconds (dead reckoning on inertial navigation alone does not last long; M4's visual positioning will extend it) | Onboard |
| Local pose also untrustworthy | Attitude and altitude | The drone's position relative to the corridor and obstacles is unknown, so any horizontal move is unsafe: keep hovering, notify the safety pilot | Hand over at once | Safety pilot; if nobody takes over, PX4's loss-of-position failsafe (section 8) |
| Depth failure (no new frames, old frames, not enough valid depth) | Pose, old map; no L3 in this direction | Brake and hover at once, do not enter new space, notify the safety pilot. When depth in other directions still works (class A+D, or class B with several cameras), move only in those directions, by principle 4. If nobody has taken over by the timeout, back out slowly along the way it came: relying on the old map and the margin, it cannot guard against a branch blown into the corridor; this is an accepted risk | E.g. 10 s | First wait for the safety pilot; onboard after the timeout |
| Onboard computer failure | PX4 only | As in L4: hover; classes B and C return by PX4 once they pass the acceptance test | Battery | Safety pilot (or PX4) |

**Other situations**:

| Situation | Handling |
|---|---|
| L3 brakes, unknown obstacle ahead | Hover, add the new points to the grid, replan a detour (still meeting this class's constraints); if it cannot get past, skip the current target |
| Several brakes in a row | End the inspection, return |
| Return route blocked by something new | Brake, go around within the space seen; if it cannot go around, hover and wait for the safety pilot; if nobody takes over, back the way it came |
| Battery not enough to enter the next leg | Do not enter, return (see "Battery" above) |
| Battery close to what return needs (unexpected drain, e.g. a headwind) | Return at once |

## 5. Simulation verification (M4)

Add to M2's scene generator:

- **Trees**: a trunk cylinder plus a crown. The crown is made of many branches with gaps,
  not a solid cone or sphere: the depth camera sees sparse points, and photos can see part
  of the gutter through the gaps; only then can the viewpoint ladder and "where it is
  sparse and not seen clearly, do not fly" be tested. Trees can be right next to the house
  and taller than the roof; **the crown can reach above the eave, and branches can droop
  to eave height**. Sizes are random within a set of ranges (tree height 6–25 m).
- **Scenes approximating the M7 site** (decision 1; since 2026-12-01): M3's two-storey
  detached house with, in `tree_corner`, a neighbour 3.5 m away wall to wall, a spruce
  about twice the ridge's height in front of the gap, its branches down to the ground and
  trimmed back to both houses, and a narrow conifer against the front wall; in
  `tree_front`, a bare deciduous tree 9 m in front of the wall and a street light 12 m in
  front. Each scene states in advance which gutters are expected to be photographed and
  which are expected to be skipped (see the completion rate below), computed from the
  scene (`trees.expectation`).
- **A scene nearer the owner's house** (2026-12-04, generic, no real dimensions): close
  neighbours on both long sides, the steep roof faces sloping down towards them; tall
  woods behind the back yard; a small pavilion with its own gutters at the back; a pool.
  An 8 m ring cannot go round it. The expectation of what can be photographed is
  computed for views from above.
- **Gutter debris below the lip** (2026-12-04): wet leaves, silt and water lying on the
  bottom, not only clumps standing above the lip; the simulated debris had been made to
  stand above it so that the level camera could see it (`sim/scenario.py`). A scenario
  with `debris: below_lip` lays the same pieces flat on the bottom, 0.02 to 0.09 m thick
  (`buildings.lie_below_lip`); `basic_below_lip` and `two_storey_below_lip` are the first.
  Standing water is not modelled yet.
- Others: sheds, fences.
- **Sensor classes**: class A first (the current configuration, the most limited; once
  class A is safe, the other classes only relax things), then add up-looking and
  down-looking depth cameras in Gazebo for class B (simpler than a gimbal), and run all
  the cases once for each class. Class B's PX4 automatic return has its own acceptance
  test (L4). Class C is added when M6 leans towards lidar. From 2026-12-04 the next class
  is the planned real drone's, A+D: a forward and a down-looking depth camera; class B's
  up-looking camera waits for the camera models. Class A+D is simulated by `x500_wukong`
  (`sim/vehicle.py`, `SIM_MODEL=gz_x500_wukong`), with the photo camera on a gimbal.
- **Depth range changed to 10 m**, the simulation's clip value (section 3). The clipping
  is in perception (`geometry.DEPTH_RANGE`): the cameras in Gazebo and `sim/raycast.py`
  still output up to 19.1 m, and, as on the real drone, software discards readings beyond
  R. The M2 and M3 scenes must be rerun at 10 m (section 8); then run one tree scene at
  8 m, to see how much margin the design has for a shorter effective range.
- **Photo camera**: add a tilt gimbal and a variable field of view, for levels 0 and 3 of
  the viewpoint ladder. PX4's `x500_gimbal` model has a gimbal but no depth camera; the
  two are joined into one model.
- **Seasons** (later): snow on roofs and ground, which raises both and on which stereo
  depth may find nothing; gutters under snow, which are not to be inspected.
- **Fault injection**: stop publishing depth, keep publishing old frames, mask part of the
  depth (simulating facing the light), kill the onboard mission node, GPS degradation
  (PX4's `failure` command), battery drop.
- Wires: not at this stage.

**How to evaluate**: with the simulation ground truth (`sim/evaluate.py` already records
the true pose, and the scene has the true geometry of every tree and every branch), check
three things:

1. **Safety**: the minimum distance from the actual trajectory to the real obstacles is
   no less than the margin; after each brake, how far the stopping position still is from
   the obstacle (the braking margin).
2. **Failures**: each failure is injected in each phase (observation, going to a
   viewpoint, photographing, return), and the result matches the table in L5.
3. **Completion rate**: each scene states in advance the gutters expected to be
   photographed and those expected to be skipped. An expected one that is not
   photographed means the drone was overly conservative, and counts as a failure just
   like taking a risk.

Test cases, each with a clear expectation:

| Case | Expected |
|---|---|
| Observation on arrival | Every tree within the area is in the map; class B H_safe is not lower than the real highest obstacle plus the margin, and not much higher either |
| Route constraints (offline check) | The space each leg sweeps lies in cells confirmed free; class A: the direction of motion of each leg is within the camera's field of view, vertical legs only above the takeoff point; classes B and C: the column above each point up to H_safe is at least the margin away from the real scene (trees, house mesh) |
| A branch hangs above free rays (the rays pass under or beside the branch) | The branch's cells are still unknown or occupied; the route does not pass through them |
| A tree crown blocks the front viewpoint of a gutter section | Photographed another way by the viewpoint ladder; or skipped, with the reason and the recommendation stated in the report |
| A crown reaches above the eave, and the gutter section below needs inspecting | Same as above; does not enter below the crown |
| A tree between two scan stations | The ring route goes around it |
| An unknown obstacle appears in flight (an object placed on the route) | L3 brakes, detours or skips, no collision |
| Return | Classes A and A+D back the way they came, class B climb plus straight line; no collision when there are trees on the return route |
| The return route is blocked by a new obstacle | Brakes, goes around or hovers waiting for the safety pilot, no collision |
| Battery | Before entering a leg, if the battery is not enough, does not enter; when return is triggered next to a tree, classes A and A+D back out the way they came, class B climbs vertically without hitting the tree |
| Depth failure: publishing stops, old frames keep coming, no valid depth in the corridor | Brakes at once, no collision before standing still; then handled by the table in L5 |
| The onboard mission node is killed in flight (while hovering, while turning with speed) | PX4 hovers (class B the same as A before automatic return passes its acceptance test), no collision while stopping |
| The failsafe is triggered before observation is complete | Handled with the capabilities left at that time (L5), no collision |
| GPS degradation | Hovers, does not enter new space; continues or returns after recovery |
| Wind (affecting both the trees and the drone) | The margin is enough, no collision |

**Completion criteria**: in all cases the drone does not collide and does not enter the
margin of any obstacle; **every gutter expected to be photographed is photographed**, and
for those expected to be skipped the report states the reason; every fault injection
result matches the table in L5. Meeting only the first condition (for example by refusing
to enter everywhere) does not count as complete.

## 6. Impact on hardware selection (M6)

- The hardware decides the sensor class (section 3): one fixed OAK-D Lite is class A;
  adding a down-looking depth camera makes class A+D; adding up-looking and down-looking
  ones, or putting it on a tilt gimbal, makes class B; a 360° lidar plus a downward-looking sensor is class C. The higher the class,
  the shorter the return and the faster the observation; PX4 return on an onboard
  computer failure must first pass the acceptance test in L4. Weigh this together with
  weight, computing power and price when selecting. Chosen on 2026-12-04: a forward and a
  down-looking stereo camera (class A+D), no lidar for now; working from above the roof
  needs to see below. An up-looking camera, which would make it class B (a climb to
  return, H_safe), is weighed with the camera models.
- Candidates: stereo depth cameras (OAK-D series; cheap, short range, no good for thin
  wires; the effective range on foliage outdoors must be measured, the manufacturer's
  ideal range cannot be used directly); solid-state lidar (e.g. Livox Mid-360, 360°
  horizontal, −7° to +52° vertical in the standard mounting, cannot see below; the
  manufacturer's range is about 40 m (10% reflectivity); the manufacturer claims it can
  avoid thin wires, but no independent quantitative test was found); mmWave radar (better
  on wires, low resolution).
- **Measured effective range**: the real drone's R is measured by obstacle size (trunk,
  branch, leaf cluster), lighting (front light, backlight, overcast) and the coverage of
  valid pixels, and the speed limit (L3) is set from it. Snow too: on a smooth white
  surface stereo matching may find nothing. This is measured by hand with the candidate
  cameras before the drone is bought ([PLAN.md](PLAN.md) M6).
- **Photo camera**: on a tilt gimbal for level 0 of the viewpoint ladder, from above
  (2026-12-04); a gimbal camera with a 3-axis stabilizer costs a few hundred dollars,
  10–20% of the drone. Level 3 also needs an optical zoom: with a longer focal length the
  gutter can be photographed clearly from further away from the tree, leaving more margin
  (L1).

**Survey of wire detection (2026-11, kept for later reference)**:

- Consumer drones and most autonomous drones (Skydio, DJI Mavic, Air, Mini) officially
  and explicitly do not guarantee that they can see wires.
- Only a few industrial and agricultural models can avoid wires autonomously, and they
  rely on rotating lidar plus mmWave radar, not cameras: DJI Matrice 400, Matrice 4 with
  the LR-01 obstacle avoidance module, Agras agricultural drones. Even these models have
  preconditions: a nominal wire diameter of 12 mm or more (the Matrice 400 spec is given
  for 21.6 mm steel-core aluminium stranded conductor), flying straight at the wire. The
  manuals list dark wires thinner than 12 mm (e.g. network cables) and diagonal wires
  nearby during climbs and descents as failure cases. Residential telephone and network
  cables are usually under 1 cm.
- Research directions: wire segmentation with a monocular camera (CMU), event cameras
  (SkyShield, F1 about 0.71), several solid-state mmWave radars for omnidirectional
  coverage ([ICRA 2026](https://arxiv.org/abs/2602.03229), self-reported detection within
  10 m, down to 1.2 mm). The authors all position them as an added safety layer, not the
  only means.
- Electromagnetic field sensing works only for wires carrying current; it cannot detect
  telephone or network cables. The magnetic field near power lines also disturbs the
  drone's magnetic compass.
- After the real drone, if sites with wires are to be flown, a mmWave radar array is the
  added layer most worth evaluating, but it still cannot replace site records.

## 7. Decisions

(Discussed 2026-11-23; on 2026-11-24 items 1, 5, 6, 8, 9, 10 were revised after the design
review, and items 12–16 were added)

1. **The M7 site**: a typical North American detached house with two storeys above ground
   and a pitched roof; no wires come into the house overhead. The neighbours' houses
   stand about 3.5 m away, wall to wall. Trees (corrected on 2026-12-01 from the owner's
   photos; it was "one pine about as tall as the ridge"): a spruce about twice the
   ridge's height at a front corner, in front of the gap to the neighbour, its branches
   down to the ground, trimmed so that it does not reach over the roof; a narrow
   conifer against the wall beside it, up to about the eave; a deciduous tree on the
   front lawn, its trunk about 9 m from the wall; a street light about 12 m from the
   wall. H_safe is about the spruce's top plus a margin, around 20 m (only used by
   classes B and C; it was put at 13 m, from the ridge, before the correction). Added on
   2026-12-04: the neighbours stand on both long sides, and the steep roof faces slope
   down towards them, so the two longest gutters face narrow gaps; tall woods stand
   behind the back yards; a small pavilion with its own gutters stands at the back; the
   spruce's height, judged from the ground, is to be measured (open lidar, then on
   site). After the tree scene passes in simulation,
   verifying the sensors and the evacuation conditions at this site can start; only if, on
   site, it can find what was missed, refuse to enter and keep a margin to get out, does
   it show that this design is practical.
2. **Margins**: provisionally house 2 m, tree 3 m, tuned on the real drone. Margins are
   considered together with the shooting distance; bigger is not always better (L1).
3. **Wires**: not considered at all at this stage. In real-drone flights the operator
   avoids sites with wires; revisit after the real drone.
4. **Viewpoint ladder**: look from above with the gimbal camera first (2026-12-04); if
   that is blocked, from the front or the side with the camera level, reported as partly
   inspected; then from afar with telephoto; if still unclear, state it in the report and
   recommend trimming the branches: a place the drone cannot see clearly is likely also a
   place that clogs easily. The point is to make full use of the equipment's capabilities,
   like a person, and find the one way that works among several (L1).
5. **Observe first, then enter**: the first thing on arrival is to observe the
   surroundings and work out the site map and the evacuation method by itself (classes B
   and C also the safe altitude). Normal evacuation does not depend on the safety pilot
   seeing the drone; the failures that need the safety pilot to take over are written into
   the mission's entry conditions (L0, L5).
6. **Definition of the safe altitude**: see the quotation and notes in L0. Key points: at
   this altitude, without detection or judgement, the drone can fly along the shortest
   route in any direction within the mission area; it is not a minimum flight altitude,
   the drone can fly below it, and there where it can fly is judged in real time; it holds
   only for static obstacles present at the time of observation; it is used only for
   classes B and C.
7. **Tree height and crown bottom height are measured by the drone itself**, as part of
   the observation on arrival; they are no longer collected by hand with a tape measure or
   satellite images. Open lidar data fetched before takeoff gives a first estimate, which
   only adds caution. Until 2026-12-04 a person confirmed the observation result once;
   nobody does now (L0).
8. **Strategy follows hardware**: first define the sensor capabilities, then find the
   safest strategy for each capability. Classes A, B and C (section 3) are examples of
   common configurations; whether each move can be made is judged by whether the sensor at
   that moment can cover the space needed to stop. General rule: move only in directions
   that can be seen. Class A (fixed forward) returns the way it came; classes B and C
   (sees up and down, omnidirectional) climb to the safe altitude, return by the shortest
   path, and satisfy the invariant "vertical evacuation is always possible". Class A's two
   costs are confirmed as accepted: slopes no more than about 20° and straight vertical
   climbs and descents only above the takeoff point; on an onboard computer failure it can
   only hover and wait for the safety pilot.
9. **Sky check**: used only to find obstacles (raise H_safe, trigger an extra
   measurement); it cannot prove space free and cannot lower H_safe; only while hovering
   with the body level (L0).
10. **M4 simulation hardware configuration**: class A first, then add up-looking and
    down-looking depth cameras for class B; class C waits for M6. The depth range is
    changed to 10 m (the simulation's clip value); the photo camera gets a tilt gimbal and
    a variable field of view (section 5). The gimbal was left behind the tree work until
    2026-12-04, when it became level 0 of the ladder; the next class is now A+D, a forward
    and a down-looking depth camera, as planned for the real drone.
11. **The altitude limit** is raised from 20 m to 30 m (L0; not implemented yet,
    `Limits.max_altitude` is still 20 m).
12. **Confirmed free comes only from 3D cells that valid depth rays actually crossed**:
    space hidden behind, invalid depth and anything beyond the range are all unknown;
    occupied wins over confirmed free. "Free-ray capping" is not used to authorize routes
    (L2).
13. **Evacuate with the capabilities left after a failure**: for each of four cases (GPS
    degrades; the local pose is also untrustworthy; depth failure; onboard computer
    failure), the capabilities, actions, wait limit and control are stated (L5). Class A
    missions have the safety pilot's presence as an entry condition; each time before
    going deeper, confirm the battery for getting out, waiting and landing.
14. **Class A does not measure H_safe**. Class B and C PX4 automatic return has its own
    acceptance test on the actual trajectory; before it passes, they are the same as class
    A (L4). The geofence is the action after a breach, not a guarantee.
15. **Braking is written as measurable conditions**: latency and the timeout for a depth
    stop are counted in; no valid depth counts as unknown; new or old is judged by the
    image timestamp; depth is transformed with the full pose at imaging time (L2, L3).
16. **Acceptance checks safety, failures and completion rate together**: an expected
    gutter that is not photographed also counts as a failure (section 5).

(Added 2026-12-04, after an external review; [PLAN.md](PLAN.md) section 1 and M4)

17. **No person in the loop from takeoff to landing**. Before takeoff a person may give
    the instruction, answer questions, place the drone and confirm that the column above it
    is clear; nothing more. The safety pilot
    the law requires may still take over at any time, and every takeover is recorded.
18. **Rules that tell what a thing is are frozen**: no new hand-written rules of that kind
    (a bare crown by its filled share, a roof by its plane fit, a crown standing for a
    building's edge). The safety geometry keeps being fixed.
19. **Photos from above** with a gimbal camera are level 0 of the viewpoint ladder, and
    simulated debris may lie below the lip (L1, section 5).
20. **A site prior from open data only adds caution** (principle 1): it may add an
    obstacle, widen a margin or choose a strategy, never make space free. Google Maps
    Platform content is not used (PLAN.md section 14).
21. **An abort lands at the nearest spot known to be safe**, by how soon it must land
    (L5); a safe abort is never a safety failure, and scoring never limits safety. Planned
    routes stay over the owner's lot; only an emergency crosses a neighbour's lot or lands
    in a neighbour's yard, as the owner agrees with the neighbours in advance.

## 8. Things to check during implementation

1. **Impact of the 10 m range on M2 and M3** (tried offline on 2026-11-25):
   - The look-around above the takeoff point cannot see a house 12 m away: changed to move
     forward 3 m at a time in the direction the nose pointed before takeoff (the operator
     puts the drone down facing the house) and look again; if something is seen in the
     corridor ahead, do not move forward.
   - With the camera level and the drone at 6 m high, the ground cannot be seen: changed to
     use the ground at the takeoff point when the ground is not seen.
   - The ground outside the foot of the wall is not seen, the outside of the roof surface's
     edge is "not seen" rather than "lower", and the eave cannot be recognized: use rays
     that hit the wall and pass low outside the eave as evidence (`clear_below` in
     `edge_cells`, used only to recognize eaves, not to clear routes). From 2026-11-28 the
     voxel map is used: the column outside the eave must be confirmed free from above all
     the way down to below the eave. Looking only at the lowest free cell is not enough:
     the depth camera can see in through windows and doors, and in Gazebo rays through a
     window cross the room under the roof 0.2 m above the floor; taking evidence that way
     (as `FreeSpace` also does) pulls the eave off by 1 m; the 1.4 m shortfall at the hip
     corner of row_end in the 11-25 run may also have this cause (not rechecked). It has
     also been used all along with the 18.5 m range (replaying 58 Gazebo runs, the results
     were the same as without it). Changed 2026-11-29 after code review: "from above" used
     to count from the highest free voxel in the column (`VoxelMap.open_down_to`, deleted);
     when the roof was not seen and there were only rays through windows, the highest free
     voxel was in the room, and the roof surface seen next to it was wrongly judged to end
     there; now it counts down from the height of the roof surface next to it
     (`VoxelMap.open_down_from`, the same as for merging a townhouse row).
   - **Townhouse rows at 10 m** (2026-11-28): from the front only the front slope is seen,
     from the back only the back slope; the strip along the ridge is more than 10 m away
     from both sides, so the row is split into a front piece and a back piece. The "target
     building" was only the piece near the takeoff point: its highest point too low
     (row_middle 6.8 m, actually 8.5 m), its outline only up to the ridge, and the stations
     on the back fell inside the house. Changed (section 9, step 3, the 2026-11-28 evening
     entry): pieces separated only by cells not seen count as one building; before
     crossing the roof, first take a look from above the roof surface already seen. Now
     the roof can be seen in full and the back stations are outside the house, but **the
     far eave is still not measured accurately**: at 10 m the high ring is 8 m from the
     outline and 1.1 m above the highest point, and can see only 29° down; the outline is
     also short because the strip outside the eave is not seen, so the far eave is often
     outside the field of view. It should be seen from below by the low ring, and the far
     low ring has to descend 5–6 m on a slope behind the house: the forward camera, after
     hovering and turning to descend, cannot see close below the body, so the stretch was
     often judged "seen but still not confirmed free" and skipped. As a result the north
     eave of row_middle was measured 0.5 m too high and 1.3 m too far in, and the photos
     missed it. The 11 m eave at the east end of row_end was once seen for only 3.6 m, for
     another reason (fixed): the four stations at the east end (two in the high ring, two
     in the low ring) all fell inside "house not seen", and the planner had no route. A
     row is treated as possibly extending 15 m beyond the part seen (`row_extension`), and
     so is an end unit; at 10 m the ground beyond the east end is not seen, so those cells
     always counted as house. Now the row no longer extends at the end where the target
     unit is the end of the whole row; see section 9, step 3, the second 2026-11-28
     evening entry. Why the far low ring could not descend was found on 2026-11-29: it was
     not that the camera could not see below the body, but that the space swept on a slope
     is about 1.3 m lower than the route: with a 10 m range, a 20° slope can descend only
     about 3 m before stopping (section 4, L2 "Swept space on a slope is lower"); turning
     from a hover and descending directly, it cannot descend at all. Changed (section 9,
     step 3, the 2026-11-29 entry): the slope is made gentler for the range (18.1° at
     10 m), a slope not yet confirmed free is preceded by 3.5 m of level flight, and a
     stretch that is too steep has more ways to gain horizontal distance. Offline at 10 m
     all six scenarios pass, the row_middle north eave 12.5 m, 5.4 m high (true 5.4 m);
     Gazebo at 10 m row_middle 8/8, row_end 12/12. Detached houses in Gazebo at 10 m
     (2026-11-29): basic, clean, rotated pass, two_storey did not: scan alignment turned a
     scan with few wall points about 8° the wrong way, adding a false eave. Fixed on
     2026-11-30 together with a second cause of false eaves at 10 m (section 9, step 3,
     the 2026-11-30 entry): in Gazebo at 10 m all six scenarios now pass (five in
     `20261130-175102`, two_storey twice in `-184737` and `-185856`). The owner then made
     10 m the default (`geometry.DEPTH_RANGE`, 2026-11-30); `WUKONG_DEPTH_RANGE=18.5`
     (`mission_check.py --depth-range 18.5`, `DEPTH_RANGE=18.5 ./scripts/eval_m2.sh`)
     runs the old range. The first round at the default failed both townhouse rows
     (section 9, step 3, the 2026-11-30 (2) entry): **rows at 10 m are not yet reliable**,
     each passed 4 of the last 5 Gazebo runs.
2. **PX4 return details**: the v1.17.0 defaults have been checked (L4): `RTL_TYPE` 0,
   `RTL_RETURN_ALT` 60 m, `RTL_CONE_ANG` 45°, `RTL_MIN_DIST` 10 m, `GF_ACTION` 2,
   `GF_PREDICT` 0. Still to check: the value and behaviour of `COM_OBL_RC_ACT`; how return
   chooses when there is no rally point and the takeoff point is invalid; the handling on
   loss of position (`COM_POSCTL_NAVL`); whether to turn off the return cone
   (`RTL_CONE_ANG` set to 0).
3. **Changing PX4 parameters in flight**: whether `RTL_RETURN_ALT` can be set in flight
   over uXRCE-DDS. If not, set it before takeoff from the H_safe in the site map; the
   first time a site is flown, set a conservative value first.
4. **Excluding distant hills and buildings in the horizon check**: by the parallax between
   two positions; the exact method is to be verified during implementation. It only
   affects false alarms (on the conservative side), so it is not urgent.
5. **The spruce's exact position and size, and how far it is from the takeoff point**:
   estimated before takeoff from open lidar data, measured by the observation on arrival
   on M7's first flight, and written into the site map (until 2026-12-04 a person was to
   confirm it). (Its lowest branches reach the ground; which corner it
   stands at is known from the owner's photos, decision 1.)
6. **Latency t_d**: in simulation, measure the time from depth image exposure (the image
   timestamp) until PX4 starts to brake; measure it again on the real drone. One known
   part (2026-11-26, Gazebo): when an image reaches ROS, it is 8–48 ms (simulation time)
   earlier than the latest pose sample.
7. **Replace M3's free-ray capping**: `house_task.py` uses `FreeSpace` to cap the cells
   not seen within the building extent; once the 3D grid is done, switch to the grid and
   rerun M3's six scenarios as a regression.
8. **How to take over when the safety pilot cannot see the drone** (e.g. behind the
   house): what can be seen on the ground station, which mode to switch to, what to do
   first; to be settled before the real drone.
9. **Whether pixels without a return count as free on the real drone**
   (`VoxelConfig.no_return_free`): measure in open space, facing the sky and facing a
   textureless wall. If a stereo camera cannot do it, class A can hardly move in open
   space and needs an active ranging sensor (e.g. lidar); consider this in the M6
   selection.
10. **Heading error in the voxel map** (found 2026-11-27): frames and scans in flight are
   added to the voxel map with PX4's heading at the time, and in Gazebo the heading error
   is about -6° right after takeoff and about ±2.5° afterwards, which at 10 m is 0.4–1 m;
   the evidence of "free" is turned off by the same amount. Class A has some margin from
   "occupied wins" and the 1.5 m swept volume, and there has been no problem yet, but this
   should not be relied on. Photos are affected too: the judgement region of a photo is
   computed from the pose at the time of shooting, and with the heading off by 3–4°, a
   gutter 4 m away shifts about 0.3 m in the image (on 2026-11-27, basic missed the last
   0.3 m of a gutter because of this). Options: apply the heading correction found by the
   latest scan alignment to the following frames and photos (within the same period the
   error changes slowly), or, when taking a photo, align the depth frame from the same
   moment to the existing scans; the real drone's magnetic compass may be worse next to
   houses.

## 9. Implementation order

1. Try the 10 m range (section 8, item 1, 2026-11-25): the preparation that does not depend
   on the range is done (when the house is not seen, move forward and look again, and the
   space each step sweeps must be confirmed free in the voxel map; when the ground is not
   seen, use the ground at the takeoff point); the problem it exposed is that M3's scan
   depends on a long range, so the switch is postponed to step 3.
2. Acceptance first: tree scenes, the minimum distance and completion rate checks in
   `evaluate.py`, and for each scenario a list of the gutters expected to be photographed
   and expected to be skipped. This way both risk-taking and over-conservatism are
   measured from the start.
   - Done (2026-12-01; `sim/trees.py`): trees in the scene generator (YAML `trees:`):
     spruce (whorls of drooping branches, down to the ground), columnar conifer (dense,
     against a wall), deciduous (bare branches forking down to 3 cm twigs) and a street
     light, every part a box; branches can be trimmed back to a building's outline.
     `sim/raycast.py` hits tree boxes with a slab test (as triangles they would make every
     render several times slower; a test shows both give the same depth) and leaves them
     out of `load_triangles`, so the six house scenes render exactly as before. Each tree
     scene states in advance which target segments can be photographed
     (`trees.expectation`, written into truth.json at generation): from a viewpoint 2 m from
     every building and 3 m from every tree's envelope (an upright cylinder round the trunk
     holding every branch: under a crown is crown, L1), with the drone's camera limits and
     shifts up to 3 m along the eave, at least 80% of the segment's lip in view, branches
     hiding what they hide but their gaps not. `evaluate.py`: a "skip" segment need not be
     photographed, but the report must say it was not inspected (`UNEXPLAINED` otherwise);
     a "photo" segment missed counts as before; with true poses, `TOO CLOSE` when the flight
     came within 3 m of a branch and `UNDER A CROWN` inside an envelope. `mission_check.py`
     checks every leg the same way. Scenes: `tree_corner` (two_storey's house; a neighbour
     3.5 m away wall to wall; a spruce twice the ridge's height in front of the gap,
     trimmed to both houses; a narrow conifer against the front wall) and `tree_front`
     (the same house; a bare deciduous tree 9 m in front of the garage, a street light 12
     m in front). Expected skips: tree_corner the west gutter's middle (between the
     houses), tree_front the garage's front gutter (behind the crown).
     **Baseline, flight logic unchanged.** Offline at 10 m: tree_corner: the spruce's
     whorls became eaves at 9.4 m, the spruce joined house and neighbour into one
     building whose gutters were photographed, and the front and east gutters were missed
     whole; tree_front: four legs 2.9 m from the pole (the drone keeps 2 m from whatever it
     sees), the east gutter mostly missed. Gazebo at 10 m with Claude judging
     (`log/eval_m2/20261201-142710`, KEEP): tree_corner was judged a townhouse end unit
     (the neighbour 3.5 m away, the spruce between), its window left no eave, no photo;
     tree_front's way home along the low ring came within 2 m of the pole, the step was
     rejected and the drone flew home, no photo, after coming 2.7 m from a branch and 2.6
     m from the pole. Both flights replay the same (43 and 30 decisions). Failure modes to
     work on: a crown joined to the house (and to the neighbour); the house type judged
     from a photo with a neighbour this close; a 3 m margin for what is not the house; the
     report saying why a segment cannot be photographed.
   - Done (2026-12-01): a crown is no part of the house. A building used to be any
     connected region of cells over 2.5 m, bridging gaps of 0.5 m and unseen cells of 4 m,
     and a crown is such a region. Now a building is made of roofs
     (`heightmap.roof_cells`): surfaces within 0.2 m of a plane over 1 m windows, sloping
     at most 1.5, with at least 0.4 m^2 left 0.4 m in from their edge (measured in Gazebo:
     roofs slope 0.2 to 0.65 and lie within 0.1 m of the plane; conifers slope 2 to 7 and
     lie 0.4 to 1.3 m off; a bare tree's branches make flat patches of 3 m^2 at most,
     under 0.1 m^2 inset). Cells well seen but on no such surface are rough; a thick rough
     region, with 0.6 m round it, is a crown and joins nothing. What stands against a roof
     (within 0.6 m, at most 0.5 m above it) belongs to that roof but joins it to nothing
     else, and a building must hold a roof. Unseen cells are crossed only up a roof's
     slope, within 30 degrees: what is out of view on a deep roof is its ridge, and down
     from an eave is the gap to the neighbour. Two details came from recorded flights. A
     window mostly off a roof fits its few cells closely whatever the slope: at an eave
     the gutter and the last of the roof looked level, so the way up was any way. A cell's
     slope is therefore that of the window holding it with the most cells seen. And branch
     tops by a gutter fit a plane with it as well as a roof does, so outside a roof's core
     a cell is roof only on the core's plane carried out to it.
     The baseline flight's scans now make a target of 19.2 x 13.0 m with its top at 7.8 m
     (house, spruce and neighbour were one building 32.8 x 15.6 m with its top at 16.1 m).
     Offline at 10 m, tree_corner surveys the house alone: 7 eaves, all its own, where it
     photographed three of the neighbour's gutters before. It still misses 1.3 m of the
     south gutter at the spruce, and 3.3 m of the west gutter beyond what the scene
     expects skipped: every viewpoint of the west gutter is rejected. tree_front is as
     before: its front stations are blocked by the tree and the pole, and dropped. The
     six house scenes fly offline exactly as before at both depth ranges, and the recorded
     row flights replay the same (101 of 103 decisions; two notes differ by 1 degree).
     Over the 131 kept Gazebo runs the eaves after the survey are the same, but for
     tree_corner's baseline with one false eave fewer. The outline on the way differs by
     more than 0.5 m in 136 of 3731 partial maps: 41 are tree_corner's; the other 95, in
     rows and two_storey, are all but one smaller for a while: a piece of roof seen apart
     from the rest, across unseen cells that are not up a roof's slope, waits until more
     of it is seen. No building is lost. A segmentation takes about 0.1 s (0.05 s before).
     Gazebo at 10 m with Claude judging (`log/eval_m2/20261201-202024` and `-210917`,
     KEEP): clean 10/10, row_end 11/11, basic 8/8, rotated 10/10; row_middle and
     two_storey did not finish a flight in three tries each. Nine of fifteen flights that
     evening were cut short by `lost vehicle state`, the simulation stalling (DEV_SETUP.md):
     the truth-pose recorder, a separate process, stopped with it, and batches on
     2026-11-28 lost three and two flights the same way. Replaying a whole flight's
     decisions, the segmentation never kept another thread waiting more than 40 ms. Both
     tree scenes were judged detached this time and now fail on what comes next.
     tree_corner's high ring, planned round the 4 m of the house seen so far, went over
     the neighbour's roof on the west side (the neighbour is as tall as the house) and
     found no way on from there: four stations, no photo. tree_front's high ring ended
     past the deciduous tree, with no way through space seen free to the low ring, a
     viewpoint or home: twelve stations, no photo. Next: stations and paths that another
     building or a tree blocks.
   - Done (2026-12-01): plans start outside the margin. Both tree flights above stopped
     for one cause, found by replaying them. A scan showed something within the 2 m
     margin of where the drone hovered (tree_corner: halfway to a station over the
     neighbour's eave, its roof just beside and below; tree_front: the deciduous tree's
     branches by high ring station 12). The
     queued way on backs out along the trail first, as it should; but the next station,
     and the photos, were planned from where the drone hovered, and the planner refuses
     every way that starts inside a margin. So one thing seen late made every station,
     every viewpoint and the way home unreachable. Now every plan made in that decision
     starts where the way back out leaves the margin (`HouseTask._plan_start`), and the
     flight backs out first. Replayed, both flights go on (to high ring station 5, to low
     ring station 13); the other 19 recorded flights, the whole manual tree_corner flight
     among them, replay the same; offline, the twelve house runs and both tree scenes fly
     exactly as before. Gazebo at 10 m with Claude judging (`log/eval_m2/20261201-231247`,
     KEEP): row_middle 7/7; tree_corner skipped two stations over the neighbour and went
     on, 26 stations and 22 photos, 23 of 25 right, nothing of the neighbour's, never
     within 3 m of a branch; it misses the south eave's west end behind the conifer and
     the west gutter's south end (no viewpoint found), and the report does not say why
     the middle of the west gutter was not inspected (UNEXPLAINED). tree_front: 23
     stations and 21 photos, 23 of 28 right, the east half of the south gutter without a
     viewpoint; and on the way home a level leg straight to above the takeoff point
     crossed the bare deciduous tree's crown, 1.5 m from a branch (TOO CLOSE, UNDER A
     CROWN): its twigs are too thin for the depth camera, the rays between them counted
     the space free. That flight makes the same decisions without this change: the
     danger was there, behind the stop. two_storey 25/25, with 3.3 m of the east gutter
     missed where it meets the garage: the same decisions without this change, the same
     eaves with the segmentation before the crown change; the eave line was fitted 0.9 m
     askew there this time. Flown again, two_storey 28/28 (`20261202-000122`, KEEP). With
     row_middle 7/7 above, the two house scenes the crown change still owed have passed in
     Gazebo. Review (Codex): the angle a station is counted round from must stay where the
     drone is, not move to where it backs out to: backing out retraces the way round, and
     counting it again could end a ring early. Replayed, the stopped tree_front flight now
     takes high ring station 13 at 356 deg before going lower, where it went lower at
     once. Flown again (`20261202-002615`, KEEP): tree_corner 23 of 25 as before;
     tree_front 25 of 26, the whole south gutter photographed, but its photo legs came
     1.4 m from the bare tree's branches and under its crown. Next, by the user's order: eaves behind a crown against the
     wall; a viewpoint for the west gutter's south end; the 3 m margin for trees and
     never under a crown, which the bare tree now shows is a safety matter.
   - Done (2026-12-02, moved ahead for safety with the user's agreement): 3 m from trees
     and never under a crown. Replayed, the tree_front photo legs above were planned
     2.7 to 3.2 m from what the planner had, but 0.4 to 0.8 m from branches seen: the
     photo plan took its obstacles from the map the eaves are measured on, which holds
     only the scans looking at the house. The scans after takeoff and along the way had
     seen most of the crown (from the survey scans alone it reached 0.3 to 2.7 m from the
     trunk on its south and west sides; from every scan about 5 m, as it is). Now:
     (1) the photo route is planned against every scan; whether something hides a gutter
     is still judged on the survey's map, since scans taken before the pose settled
     showed clean's east roof again 1.2 m beyond its eave and moved two viewpoints;
     (2) what was seen is two no-fly zones, the buildings told by their roofs (a piece of
     roof of any size: one 8 m^2 piece of two_storey's back roof, not yet joined to the
     rest, turned a ring station away when it kept the tree margin) keeping 2 m and the
     rest 3 m (L1, margins by type; a zone may carry its own margin); (3) a group of the
     rest reaching 2.5 m or more is filled to its convex outline and up to its top
     (`heightmap.crowns`), as an upright cylinder would be, but not over a building: one
     60 degree side of the deciduous crown was seen only near the trunk; lower groups, a
     fence or a bush, are kept as seen, so a fence round a garden does not fill the
     garden; (4) a way home along the trail that a thing seen later puts within its
     margin goes round that leg, to a later point of the trail or above the takeoff
     point, if class A may fly the way round (`HouseTask._rejoin`). Without (4) the first
     Gazebo flight (`log/eval_m2/20261202-103510`, KEEP) stopped: the survey went down a
     slope 2.8 m from the street light's lamp, seen only later, the way home then failed
     the check, every plan with it was refused, and the drone landed where it was;
     replayed, the way round keeps 4.0 m from the lamp. The six house scenes fly offline
     as before (the same photos and skips, distances within a metre); the recorded house
     flights replay with the same survey, the photo routes differing only in legs between
     viewpoints (or a viewpoint 0.5 m along the eave). Offline, tree_front no longer
     comes within 3 m of the pole (main: thirteen legs at 2.8 to 3.0 m); one high ring
     station still comes 2.8 m from twigs on the tree's far side, never seen from the
     ring. Gazebo at 10 m with Claude judging (`log/eval_m2/20261202-120732`, KEEP):
     tree_front flew through, for the first time never within 3 m of a branch or the pole
     nor under the crown; but with the tree's zone about 8 m round the trunk and the
     pole's 3 m round it, every ring station in front of the house was refused, the south
     roof was seen only from the scans after takeoff, which do not measure eaves, and
     10.5 m of the south gutter and the porch gutter were not found (20 of 20 reported
     right). tree_corner 23 of 27, never within 3 m, missing what it missed before (the
     south eave's west end behind the conifer, the west gutter's south end). In the first
     batch tree_corner had one scan turned 10 degrees by the alignment (its east eave came
     out 2.8 m long) and two_storey measured 8.4 m of its south eave; replayed with the
     code before this change, the same scans give the same eaves. The house scenes pass
     (`20261202-122925`, KEEP, and `-131352`): basic 8/8, clean 10/10, rotated 10/10,
     row_end 11/11, two_storey 26/26, row_middle 8/8 (flown again after a simulator
     stall). Next: survey stations
     in front of a tree (between the tree and the pole, lower or higher), then eaves
     behind a crown against the wall and a viewpoint for the west gutter's south end.
   - Done (2026-12-02): a flat patch of branches is crown, not roof. Probing the stations
     in front of tree_front's house showed 2.5 m^2 of the bare crown, 5.2 m up, taken for
     a building: a piece of roof of any size counts as one, so it kept 2 m and was cut
     out of the crown's filling. In the middle of the crown its neighbours' 3 m covered
     it; at the crown's edge it would have left 2 m. Now a piece of roof lying mostly
     within a crown's outline is the crown's. Every recorded flight replays as before, and
     both tree scenes fly offline as before.
   - Done (2026-12-02): stations moved out of a margin. With the tree margin, every ring
     station in front of tree_front's house fell in the tree's zone or the pole's, though
     about 3.8 m of the low ring lay free between them: the stations, 9 m apart, did not
     fall in it. A station in a no-fly zone now moves to the nearest free spot within
     4.5 m (half the spacing), no further out than its ring and at most 3 m nearer the
     outline, facing the outline (`HouseTask._station_near`). A moved station stands at
     the edge of a margin, and past a tree's edge may be twigs never seen: offline, the
     high ring's south-east corner moved to 6.8 m from the bare tree's trunk, beside the
     side of the crown the ring had never seen, and came 1.8 m from its twigs. So a moved
     station keeps 1.5 m more from what is not a building (`station_clear`); buildings are
     seen whole. Tried and dropped: a crown filled as a circle round its top out to the
     farthest branch seen, so that its unseen side would count. The circle grew suddenly
     as more was seen, took in where the drone was, and both tree scenes stopped offline.
     The house scenes fly offline and replay exactly as before (no station of theirs is
     in a zone). Offline, tree_front now finds the whole south eave and the porch and
     misses 2.3 m of the south gutter (all of it but 2.6 m before); one unmoved high
     ring station still comes 2.8 m from twigs never seen. Gazebo at 10 m with Claude
     judging (`log/eval_m2/20261202-152746`, KEEP): tree_front 22 of 22 right, never
     within 3 m; the south eave measured 7.6 m long (2.4 m before), 5.2 m of the south
     gutter (its east part, towards the tree) and 1.5 m of the porch gutter not
     photographed. The low ring's station between the tree and the pole was not flown:
     the high ring had ended in front, and the low ring's first station must be 15
     degrees on. tree_corner 22 of 27, never within 3 m, missing what it missed before.
   - Done (2026-12-03): eaves behind a crown against the wall. In every Gazebo flight of
     tree_corner 1.4 to 3.5 m of the south eave's west end went unphotographed, behind a
     narrow conifer against the wall that rises above the eave, with the spruce in front
     of the corner. Three causes. The eave stopped at the conifer, where the roof's edge
     shows no drop, 1.8 to 3.8 m short of its corner in four of five flights: an end is
     now carried to the corner the next eave fixes, from up to 4 m, when the roof goes on
     at the eave's height just inside (gaps in the data up to 1 m) and nothing of the
     building stands just outside (`heightmap._hidden`). With the eave measured whole, no
     viewpoint: those in front lay in the spruce's margin, and from further along the
     height map closed the gaps between the spruce's whorls: now the ladder's side view
     (L1 above). And the spruce past the corner counted as a taller wing, moving the last
     photo 1.2 m round the corner: only the house itself counts now. The first side views
     also reached the west gutter, across the 3.5 m gap from the neighbour: one stood in
     front of the neighbour's never-seen front, 1.8 m from it (true poses), and from in
     front of the houses the neighbour's gutter, close to the line of sight, was judged
     as ours twice (`INTRUDED`); from behind, one clean segment was reported dirty. So a
     side viewpoint must be seen free to the house margin and its lines of sight keep the
     margin from other buildings; the west gutter is left to a viewpoint of its own.
     Tried and dropped: unknown voxels hiding outside crowns (it changed nothing: those
     lines of sight crossed space seen free). Every recorded house flight makes the same
     decisions; offline the six house scenes at both depth ranges fly exactly as before.
     Offline, tree_corner photographs the whole south eave (main: 1.27 m missed), the west
     gutter as on main; tree_front nothing missed (main: 2.3 m of the south gutter), as
     before one high ring station 2.8 m from twigs never seen. Gazebo at 10 m with Claude
     judging: tree_front (`log/eval_m2/20261203-003824`, KEEP) 25 of 25 right, nothing
     missed for the first time, the side view finding the south gutter's east part
     behind the bare tree (only the garage's front gutter, never measured, unexplained as
     on main). Its earlier flight with this branch (`20261202-235457`) came 2.7 m from a
     branch at high ring station 11, in the survey, which this change does not touch.
     tree_corner with the final code (`20261203-030739`, KEEP): the south eave measured
     whole and all its segments right, 23 of 26, never within 3 m of a branch; left
     the west gutter facing the neighbour and the report's silence on its middle. Over
     eight flights at the stages of this change the south eave's west end was
     photographed in four (none of five before), judged right in three; in the others
     a 0.6 m gap in the roof data stopped the eave (allowed for since), the prediction
     gave the best side view 3 of 7 points where the scene shows 6 (`20261203-023730`,
     KEEP; the threshold was half, now 3 of 7), or the eave was not measured there (the
     survey skipped five stations once; scans badly misaligned once, with a replay
     competing for the processor). Once a view past the branches was judged dirty
     where the gutter is clean. Same code: two_storey 26 of 26; of all recorded house
     flights only one changes, one whose scan turned 10 degrees made a false eave: one
     segment of it is now photographed from the side. As on main, the drone came 1.6 to
     1.9 m from a building at times, in tree_corner's high ring over the neighbour's
     unseen front and beside tree_front's garage: margins kept from what was seen.
   - Done (2026-12-03): a bare crown keeps 1.5 m more while surveying. In a Gazebo flight
     of tree_front (`log/eval_m2/20261202-235457`, KEEP) high ring station 11 lay 3.3 m
     from what had been seen of the bare tree, outside the margin, and hovered 2.7 m from
     twigs 2 cm thick, too thin for the depth camera; the same station came 3.3 to 3.6 m
     from them in three other flights. Only a station moved out of a margin kept 1.5 m
     more from a tree. Now a crown is bare when under 40% of its outline's cells hold a
     point (`heightmap.bare_crowns`; in Gazebo tree_front's deciduous crown held points in
     22 to 27% all through the flight, tree_corner's spruce in 87 to 94%, its conifer in
     78 to 100%), and while surveying a bare crown keeps 4.5 m (`SurveyConfig.bare_clear`)
     at stations and on the ways between them (L1, margins by type). The photos keep 3 m:
     planned against every scan once the crown has been seen from all round, their
     viewpoints and legs kept 4.9 m or more from the tree in the four tree_front flights
     with the tree margin, replayed. Tried and dropped: every station keeping 1.5 m more
     from whatever is not a building. On tree_corner the station in front of the gap
     between the spruce and the neighbour moved next to the station before it and was
     passed over; the high ring skipped four stations and, offline, the south eave's west
     end went unphotographed again. A dense crown is seen whole. Replayed, the stopped
     station moves 2 m west, 4.5 m from the twigs; the 25 recorded house flights and all
     13 of tree_corner make the same decisions; offline the six house scenes at both depth
     ranges and tree_corner fly exactly as before. Gazebo at 10 m with Claude judging:
     tree_front (`log/eval_m2/20261203-110350`, KEEP) passed for the first time, 25 of 25
     right, nothing missed or unexplained, never nearer than 4.4 m to the bare tree;
     flown again (`20261203-113051`, KEEP) 25 of 25 right, 4.7 m at the nearest, the
     garage's front gutter unexplained as on main. tree_corner (`20261203-110350`) failed
     on what main does, its decisions the same with main's code: the east eave measured
     3.0 m where the garage roof meets the wall, the south eave short at its east end,
     the west gutter. Not fixed, next by the user's order: a crown's side the camera never
     faced. Offline, tree_front flies south along the bare crown's east side with the
     crown to its right, outside the camera's 73 degrees, and a way check on the way to
     a station comes 2.8 m from branches (2.5 m with this change, its ring a little
     different): a move must have its 1.5 m swept cylinder seen free, not the 3 m round
     it.
   - Done (2026-12-03): what the frames in flight see of a bare crown is in the way too
     (L2). The side of the crown in the bullet above had been seen: flying south along
     it, the camera faced along it, and the frames taken in flight put its branches in the
     voxel map, 2.4 m from the way check. The no-fly zones were made of the scans alone,
     which faced the house there; the nearest was 5.4 m away. In the Gazebo flight that
     passed (`20261203-110350`) the frames in flight held 77 voxels of that side no zone
     held. Now what the voxel map holds of a bare crown, and no zone does, keeps the
     crown's margin (`HouseTask._seen_in_flight`; there 48 columns keeping 4.5 m). Tried
     and dropped, both on tree_corner, whose neighbour's front roof, 3.5 m from the house,
     is seen only in flight: everything seen only in flight, each voxel with the margin of
     the zone nearest it within that margin, or 3 m. Most of that roof kept 3 m, and in
     three Gazebo flights the high ring skipped three or four stations by it, once
     measuring the house's outline 25 degrees off and its south eave 3.6 m of 13
     (`20261203-151421`, KEEP). Then each voxel taking the zone nearest it along what was
     seen, buildings 2 m: the ring went round the neighbour's far side, the drone found
     itself in the margin of more of it seen there, its way out along its trail came
     within 2 m of the neighbour's corner, every plan was refused, and it landed
     (a Gazebo flight whose log the clean-up took before it was marked). On main the drone came 1.6 and 1.7 m from that roof in two
     flights (true poses): left as it is, for the survey to pass that neighbour first
     (next, with the west gutter). Unit tests: a branch of a bare crown seen only in a
     frame in flight, which the way to a photo passed 2.77 m from, is passed more than 3 m
     off; of a roof edge seen in flight between a bare crown and a roof, the crown's end
     keeps 4.5 m, the roof's end nothing new, nor a dense crown's side, a post or the
     ground. Replayed, 40 of the 50 recorded flights make the same decisions with the same
     waypoints: all 25 house flights, all 13 of tree_corner, 2 of tree_front. Offline the
     six house scenes at both depth ranges and tree_corner make exactly the same
     decisions; tree_front keeps 3 m from every branch (main: four legs at 2.5 m) and
     photographs the garage's front gutter main left unexplained, but its new ring shows a
     false 2.4 m piece of the east eave at its corner: a piece turned 12 degrees, measured
     against the eave from its own direction, is not merged (a fault on main too, seen in
     a recorded row_end flight). Gazebo at 10 m with Claude judging, tree_front only (the
     other scenes make the same decisions): `20261203-173747` (KEEP) passed, 26 of 26
     right, never nearer than 4.2 m to the tree. `20261203-175001` (KEEP), 24 of 24 right,
     failed: the bare crown's west branches, 10.5 to 11 m up and seen only in flight,
     counted down to the ground with 4.5 m and closed the way to the low ring's last
     station, in front of the house; main's way there kept 7 m from the tree (replayed).
     The south eave's east 4.3 m went unmeasured, the garage's front gutter unexplained.
     `20261203-172647` (KEEP) landed where it was: the low ring had gone round the tree's
     south-east side, and the way home along the trail came within 4.5 m of the crown
     seen since, no other way seen free. main's code makes the same 42 decisions and
     fails the same way: the 4.5 m kept from a bare crown while surveying (the bullet
     above) can turn the trail home into a way that fails the check. Open: both, and the
     eave merge.
   - Done (2026-12-03): past a close neighbour (L1, L2). In two Gazebo flights of
     tree_corner with main's code (`20261203-030739`, `20261203-110350`, KEEP) the way to
     high ring station 4 went over the neighbour's front roof and stopped there for a way
     check, 1.6 and 1.7 m from it by the true poses, about 30 poses each within 2 m. That
     roof was seen only by the frames in flight: replayed to the decision before, the
     voxel map held 448 columns of it no zone held, the nearest 1.56 m from the way
     check. Now what the frames in flight see of a building more than 1 m outside the
     house's outline keeps 2 m (L2), and from within a margin, where the way back along
     the trail would come nearer what was seen since, the drone moves straight out (L1):
     with the neighbour taken in, the ring goes round its far side, where the first try
     of the bullet above was hemmed in and landed. The gutter facing the neighbour: a
     side view keeps another building's roof edge, or a crown within the tree margin of
     one, out of the part of the photo judged, rather than its lines of sight 2 m from
     other buildings (L1, viewpoint ladder). The eave merge: the shorter piece is measured
     from the longer one's line, and the joined line weights the pieces' directions by
     length squared and their places by length, facing the way it runs; the line along
     the first piece with a bearing mixed by length had skewed a later join by up to 4
     degrees. Measured again from the scans of the 175 kept Gazebo runs, 71 runs' eaves
     change: 44 missed become 39, 26 extra 12, the worst offsets 3.2 m smaller in all,
     larger by 0.11 to 0.26 m in three.
     The first Gazebo flight took 3 s per decision at the median (main 0.8 to 1.5 s): the
     zones seen in flight were worked out on top of the last ones at every move, and the
     planner inflated new 0.25 m zones each time; the vehicle's state went stale 13 times
     and PX4 left offboard mode in the low ring (`20261203-213647`, KEEP, never within
     2.9 m of the neighbour). Now they are worked out from the scans' zones, and a zone
     unchanged since the last decision is the same object, its inflation kept.
     Replayed: 18 of the 55 recorded flights make the same decisions; every tree_corner
     flight changes at the high ring station by the neighbour; the house flights change
     only in the photo plan (the eave merge), basic, clean and rotated not at all.
     Offline: the six house scenes at both depth ranges make the same decisions (row_middle
     flies 4 m more for photos); tree_front passes (main fails on the false eave at its east
     corner); tree_corner keeps 2 m from every building and photographs 23 sections (main
     22): the west gutter's north end now, from behind the neighbour; for its south end
     every view from before the neighbour holds the neighbour's gutter in the part judged
     once the altitude is 0.45 m off, and it is left unphotographed, as on main.
     Gazebo at 10 m with Claude judging, after the speed-up: in four tree_corner flights
     the drone never came within 2.27 m of the neighbour by the true poses, nor within
     3.89 m of a tree, and judged 21 of 21, 26 of 26, 23 of 24 and 21 of 22 right; the
     west gutter's north end was photographed in all four (`20261203-220943`, `-230117`,
     `-235016`, `20261204-000232`, KEEP). In `20261203-230117` the south end was
     photographed from before the neighbour, the spruce having hidden the neighbour's
     front corner, and the neighbour's gutter was in the part judged (`INTRUDED`): hence
     the crown rule; replayed with it that view is given up, and the last two flights left
     the south end unphotographed. In three of the four the east eave above the garage
     roof was measured 3.6 m, 3.0 m or not at all, the high ring passing 17 m east rather
     than 20 m (main: 4 of its last 11 flights). tree_front passed (26 of 26, never within
     3.99 m of the pole or the tree), as did two_storey, row_middle and row_end, the house
     scenes whose photo plans the eave merge changes. Twice the vehicle state went stale
     while flying, not deciding, and a tree_front and a row_end flight landed early
     (`20261203-220943`).
     Open: the west gutter's south end (the scene expects a photo there: its check does
     not ask what else the photo holds); the ring round the neighbour's far side, a long
     way and a narrow one; the trail home within 4.5 m of a bare crown seen since (next).
3. Class A observation on arrival and the 3D grid (L0, L2): evidence of confirmed free,
   occupied wins, transforming with the pose at imaging time; the scan changes to explore
   step by step only through space already confirmed free (for example crossing over the
   roof to see the back of a townhouse row). Once it can reach the back of the house,
   switch to 10 m and rerun the six M2 and M3 scenarios as a regression.
   - Done (2026-11-25): the voxel map `wukong_perception/voxels.py`; cutting the part of a
     route that is confirmed free, flying nose forward, returning the way it came:
     `wukong_mission/explore.py`.
   - Done (2026-11-25), off by default (`SurveyConfig.seen_free_only`): M3's scan and
     photos fly only in space confirmed free. The route to each station or viewpoint is
     still planned on the optimistic map, and the part whose swept space is already
     confirmed free is cut off; if the whole route can be reached, fly it in one go;
     otherwise fly the confirmed part first, turn towards the rest of the route, scan once
     and decide again; if it still cannot go on after looking, skip it (recording the
     reason). Climbs and descents: straight up and down in the open column above the
     takeoff point; elsewhere at a slope of no more than 20° (`explore.sloped`: back up
     before climbing, overshoot when descending and fly back, borrow horizontal distance
     from the neighbouring leg, or climb or descend in another direction); when none of
     these works, first go back along the route home to above the takeoff point and climb
     or descend there. Take the route home when it is all confirmed free, otherwise return
     the way it came. Class A decisions are not checked against the building's cells not
     seen (those only guide planning; the voxel map decides whether it can fly). Offline
     (`mission_check.py --seen-free`, one depth frame per metre along the route): at 18.5 m
     all three M3 scenarios pass, with no station or photo skipped and 10–40% more flight
     distance; at 10 m no route comes too close to the real house, but the coverage is not
     enough: the eaves on the back of the townhouse rows are not found or not photographed
     in full; that is the next step. Before turning it on, the `DepthCamera` in Gazebo must
     take frames in flight, with the full pose at imaging time (before, it took frames only
     while hovering, so the climbs could not be seen; see the 2026-11-26 entry below).
   - Done (2026-11-25): M2's three scenarios now follow M3's flow (the approximate position
     from the map replaces "the nearest building"), so when the switch is turned on and the
     range switched to 10 m, all six scenarios go through the same checks.
   - Done (2026-11-26): mapping while flying. The `DepthCamera` in Gazebo takes a frame
     every 1 m moved or 15° turned and adds it to the voxel map, transformed with the full
     pose at imaging time (`wukong_flight/pose_history.py`: PX4's position and attitude
     samples interpolated in time). Clocks: Gazebo timestamps images with the simulation
     clock, which in SITL is PX4's own clock; the timestamps PX4 sends over uXRCE-DDS have
     already been converted to the companion computer's clock with the offset in
     `timesync_status` (the real drone's camera also uses this clock). When the simulation
     runs slower than real time, this offset resets about every 10 s (the timestamps jump
     by about 10 s), and for a few seconds afterwards each update changes it by tens of
     milliseconds more; frames imaged across an offset change are not used, about 15%. On
     arrival an image is 8–48 ms (simulation time) earlier than the latest pose sample.
     Compared with the scene's true geometry, the median error of the hit points in frames
     taken in flight is 0.05–0.08 m, the same when tilted by more than 10°, and the same as
     for hovering scans; the larger deviations that remain come from PX4's own altitude
     estimate (in one place 0.3–0.45 m too high). Scans now also use the pose at imaging
     time, so "still" only means not moving: in Gazebo a hovering x500 bobs up and down at
     about 0.1 m/s, and its heading settles 0.5–1° from the target; with the old thresholds
     (0.1 m/s, 1°), after turning at each station class A often waited more than ten
     seconds, and twice it waited the full 30 s, timed out and landed on the spot. Now the
     thresholds are 0.15 m/s and 2°, and if they are not reached within 10 s, it scans
     anyway. The time to add a frame to the voxel map dropped from about 0.29 s to 0.06 s
     (results identical cell by cell). Gazebo regression (`seen_free_only` on, 18.5 m,
     Claude judging, `log/eval_m2/20261126-232209`): basic 9/9, clean 10/10, rotated
     12/12, row_middle 6/6, two_storey 26/26 pass; row_end coverage is complete, but an
     extra 2.6 m diagonal eave was recognized at the hip corner and a photo without a
     gutter was taken (11/12), and the eave height was 0.3 m too low throughout, suspected
     scan drift (the first item of M3's open issues); in this run row_end also had 2 scans
     that used the pose at request time (see the 2026-11-27 entry below), and the existing
     records cannot tell how much comes from drift, from this fallback and from eave
     extraction. None of the six scenarios timed out, and no station or photo was skipped;
     8 scans waited the full 10 s and then scanned anyway, 13 scans still had no pose at
     imaging time after waiting the full 1 s and used the pose at request time; 2–17% of
     the frames in flight were not used because of offset changes. In an earlier offline
     run, the east eave of two_storey also broke into two pieces because of drift, missing
     0.65 m. The switch is still off by default.
   - Done (2026-11-27): mapping while flying, fixed after review. (1) Which clock the image
     timestamps use is given explicitly by `run_task --depth-clock` (`px4` for Gazebo,
     `companion` for a real camera), no longer guessed by which clock is closer: when the
     two clocks are close (e.g. 200 ms apart), a wrong guess raises no error, and at 3 m/s
     the position is off by 0.6 m. (2) PX4 estimator resets: the pose is not interpolated
     across a reset; position resets are followed the way PX4's own flight tasks do it
     (`pose_history.FrameShift`: received positions minus the translations of all resets
     so far, sent setpoints plus them), so the start, the plan and the voxel map stay
     aligned after a reset; if the counter jumps by more than one between two messages
     (the translation of one reset was not seen), brake and land on the spot. (3) A scan
     that cannot get the pose at imaging time uses the pose at request time, and is used
     only for the house shape, not as evidence of "free" (it enters the voxel map with
     `free=False`, adding only hit points; it does not enter `FreeSpace` either); the wait
     is raised from 1 s to 3 s, because for a few seconds after PX4 resets the clock offset
     no pose is available. (4) The voxel map takes frames with `take_frames()`; frames
     taken are not kept, at most 1024 frames wait (about 60 MB), and ray end points are
     stored as float32. Gazebo regression (`seen_free_only` on, 18.5 m, Claude judging,
     `log/eval_m2/20261127-105603`): basic 8/8, rotated 12/12, row_end 13/13, row_middle
     6/6 pass. two_storey 28/29: the upper storey's south eave was recognized as diagonal
     and the east eave broke into three pieces, the lower storey's south eave and the
     garage's south gutter were offset from each other, one photo missed its gutter, and
     3 m on the garage's south side (including a section with leaves) was not
     photographed; this is the known eave recognition problem (suspected scan drift), and
     this time every scan used the pose at imaging time. clean: from photos of the gable
     wall with no doors or windows, the classifier twice judged "detached house, one
     storey" but with low confidence (medium in the 11-26 run); when uncertain, the
     mission does not inspect and returns home directly; when the house type was judged
     from the scene truth instead (`OFFLINE=1`, `log/eval_m2/20261127-114651`), both 12 m
     eaves were found and all 10 sections photographed. None of the six scenarios timed
     out, and no station or photo was skipped; no scan needed the pose at request time (13
     last time). In 5 scenarios an attitude (heading) reset happened in flight; each time
     1–5 frames were not used because of it, rather than interpolating across the reset; no
     position reset happened. In one photo round of two_storey there was no decision in
     between and about 400 frames were taken: with a limit of 256, 142 frames were dropped
     (all after the last decision, so they would not have been used anyway), so the limit
     was changed to 1024.
   - Done (2026-11-27): `seen_free_only` is now on by default; `run_task --fly-unseen`
     (`FLY_UNSEEN=1 ./scripts/eval_m2.sh`, `mission_check.py --fly-unseen`) plans the M3
     way, for comparison only; `mission_check.py` always takes one depth frame per metre
     along the route. When the house type judgement has low confidence, it inspects anyway
     and notes this in the report (twice the plain gable of clean was not inspected
     because of this).
   - Done (2026-11-27): the source of "scan drift" was found and handled. With
     `sim/scan_replay.py`, the scans Gazebo saved (`scans.npz`) were fitted one by one to
     the scene's true mesh: the position error is only about 0.1 m (height 0.1–0.35 m),
     but the heading error differs from scan to scan, about -6° right after takeoff and
     about ±2.5° afterwards (3° at 15 m is 0.8 m); after correcting only the heading and a
     very small translation, the median distance from the points to the true surfaces
     drops to a few millimetres. Aligned with the true pose, the eaves of the 2026-11-27
     two_storey run are all correct (before: 1 missed, 3 extra). The old registration
     (`register.py`) assumed the heading error was much smaller than the position error
     and only translated, so it was worse than not aligning at all. Now
     `register.align_scans` rotates each survey scan about the drone's position at that
     time, allowing only a very small translation (the position is trusted, so what it
     finds is each scan's own error, not just the differences between scans), and aligns
     it to the walls, roofs and ground of the other scans; the first round uses only the
     coarse planes, later rounds add the finest level. Compared with the true errors, the
     RMS heading residual after alignment is 0.3–0.4° (before: 1.4–2.4°); 30 scans take
     about 5 s, computed only once, when the survey ends and the eaves are measured.
     (2026-12-07: with the down camera a survey lines up about 46 scans, and making the
     other scans' planes afresh for each took 9 s offline, over 30 s once in Gazebo with
     the rest of the decision; the planes are now kept as sums over all the scans, one
     scan's taken away, 1.5 s for the same; knowledge episode of that date.)
     Remeasuring the eaves on 38 Gazebo runs that saved the ground truth
     (`scan_replay.py`): without alignment 15 eaves missed and 38 extra, with the old
     translation-only registration 22 and 54, with the new registration 1 and 2; without
     drift the correction is no more than 0.1°, and the results are exactly the same as
     without alignment. The two that remain: once, the south end of two_storey's east eave
     extended 1 m too far, and the east end of the south eave snapped to it and was pulled
     diagonal (not when aligned with the true pose); once, row_end got an extra 3.6 m
     short parallel eave on the east side. Offline `mission_check.py --heading-drift 4`
     (4° off at the start, then wandering within ±4°): clean without alignment missed
     8.1 m and 4.3 m, with alignment it passes; two_storey without alignment had 5 eaves
     not recognized, with alignment the photos cover everything, with an extra 3.3 m
     diagonal eave at the southwest corner (two extra photos); with `--heading-drift 3` all
     six scenarios pass, and without drift all pass too. Gazebo regression (the new
     defaults, 18.5 m, Claude judging, `log/eval_m2/20261127-155439`): clean 10/10,
     rotated 10/10, row_end 11/11, row_middle 6/6, two_storey 26/26 pass, with no extra or
     missed eaves, and the heading corrections of the scans between -3.5 and +3.0°; basic
     8/8 judged correctly, but the debris in the last 0.3 m of the south gutter was not in
     the judgement region: when this photo was taken, PX4's heading was off by about
     3–4°, at 4.4 m from the gutter, which is about 0.3 m. Registration corrects only the
     eave positions, not the heading at the moment of later photos. This time clean's
     house type judgement had medium confidence, so the relaxed threshold was not needed.
     None of the six scenarios timed out, and no station or photo was skipped. The voxel
     map still uses unaligned frames; see section 8, item 10.
   - 2026-11-28, how to climb and descend (in Gazebo row_middle the low ring flew 173 m for
     6 stations, the high ring 78 m for 7 stations; the extra was mostly detours for the
     20° slope). First, two places were found that did not follow class A's rules
     (section 3, section 7, item 8): when the route home was all confirmed free, it was
     used directly, without checking the slope (when the planner had to cross the roof, it
     climbed straight up on the spot; on return in Gazebo it climbed 4.7 m straight up
     behind the townhouse row), and was not flown nose forward; when no gentle slope was
     found, it fell back to the original planned route, assuming that its vertical parts
     would never be confirmed free, but once they had been seen from the side they were
     flown as they were (offline, two_storey had a 45° climb). Now the route home likewise
     climbs or descends straight up and down only above the takeoff point, and elsewhere at
     no more than 20°, nose forward; a stretch that is too steep is not flown even if it is
     confirmed free, and no way check is made towards it (a look will not make it gentler);
     instead the drone climbs or descends through the open column, or skips. Among the
     possible ways (a gentle slope, or first climbing or descending in the open column), the
     one with the least cost is taken: the cost is the length, plus, when it is not all
     confirmed free, one way check counted as 20 m (about 8 s in Gazebo). When there is not
     enough horizontal distance for a gentle slope nearby, going back to above the takeoff
     point to climb or descend and then flying over may be shorter; this counts only when
     that route really climbs or descends in the open column (otherwise, starting from the
     takeoff point, it might also go around the whole row at the same height: a long way,
     and all through space not seen). `mission_check.py` prints the number of way checks
     and the number of legs steeper than 20° outside the open column. Offline (18.5 m, all
     six scenarios pass, none has a leg steeper than 20°): flight distance basic 298, clean
     291, rotated 322, row_end 336, row_middle 350, two_storey 461 m; before the change
     298, 291, 323, 341, 352, 396 m. two_storey's extra 65 m is one photo: from the
     viewpoint of the lower eave (3.5 m high) to the viewpoint of the upper eave (6.6 m
     high) is only 3.1 m horizontally, next to the house, with no room for a gentle slope;
     before, it climbed steeply as planned, now it first goes back to above the takeoff
     point. The cost of the slope rule (`mission_check.py --steep-seen-free`, only for
     measuring: when the swept space is already confirmed free there is no slope limit,
     straight vertical climbs and descents included): 295, 291, 322, 325, 285, 360 m; for
     detached houses almost no difference, for townhouse rows and two-storey houses 3–22%
     shorter (row_middle 350→285 m, two_storey 461→360 m). Decided to keep the rule: in
     steep climbs and descents the camera cannot see where the drone is going, and it can
     only rely on the "free" seen earlier from the side, while the frames the voxel map uses
     still carry a few degrees of heading error (section 8, item 10); the saving is only
     about 1 minute per townhouse row mission. Gazebo (18.5 m,
     log/eval_m2/20261128-091707, KEEP): all six scenarios pass, with no leg steeper than
     20° outside the open column; the run before the change, 20261127-155439, had two
     (row_middle 31° on the way home, two_storey 44° while photographing). Flight distance
     (true trajectory) basic 362, clean 344, rotated 371, row_end 354, row_middle 399,
     two_storey 534 m; before the change 354, 351, 374, 357, 399, 459 m. two_storey's extra
     75 m (the mission 0.8 min longer) comes, as offline, from that photo: first back to
     above the takeoff point, then fly at a slope of about 12° to the upper eave's
     viewpoint. When a way check faces open space, nothing within the range is hit and the
     log says "scan … failed", but the space seen has already been recorded in the voxel
     map (the same before the change). To shorten flights later, do it within the rule: in
     the survey, finish scanning the high and low rings on one side before crossing the
     roof; group the photos by eave height.
   - 2026-11-28, started trying the 10 m range (`mission_check.py --depth-range 10`). At
     first only basic passed; fixed one by one:
     (1) False "steeper than 20°" reports: a slope planned at the limit, cut where it is
     confirmed free and rounded to centimetres, came out a few millimetres over; now an
     excess within 1 cm does not count (`explore.SLOPE_TOLERANCE`).
     (2) Each leg in the plan passes the check on its own: a straightened leg on the way
     home along the way it came, or the last leg cut where it is confirmed free, has
     different sample points from those used when the planner checks the whole route, so it
     may touch a corner's margin and be rejected by `check_plan`; now a leg is straightened
     only when the straightened leg passes the check, and the cut point is pulled back when
     it does not pass (`_checked_part`).
     (3) When given an approximate position and unable to get closer outside the circle,
     seeing 8 m² counts as finding the house (at 10 m, rotated saw only a corner of the
     roof, 17.5 m², less than 20 m²).
     (4) The high ring's height and its distance from the outline are computed from the
     range and the camera's field of view (`HouseTask._high_ring`): near eaves up to 3 m
     below the highest point must be in the field of view (with 2° to spare) and within the
     range minus 1 m. At 18.5 m unchanged (2.5 m, 10 m); at 10 m 1.1 m, 8 m.
     (5) The evidence for "lower" outside the eave now uses the voxel map: free all the way
     down from above (section 8, item 1).
     (6) When something is seen only up close and the drone is already inside its margin,
     first back out along the way it came (L1).
     (7) Straightening on the way home along the way it came: if a straight flight is
     confirmed free, not too steep, and free on the planner, fly straight (`_corners_cut`);
     at 10 m the survey creeps forward bit by bit, the way back is very long, and the skills
     for the way home once exceeded the limit of 200 per plan.
     Offline at 10 m: basic 275, clean 276, rotated 273, two_storey 447 m, all pass (at
     18.5 m 298, 291, 322, 461 m: the high ring is closer); townhouse rows not yet
     (section 8, item 1). At 18.5 m offline all six scenarios pass, distances unchanged
     (row_end 336→338 m). Gazebo (18.5 m, Claude judging, `log/eval_m2/20261128-155419`):
     clean, rotated, row_end, row_middle pass, flight distance within 7 m of before the
     change, no backing out; basic's simulation did not start (uXRCE-DDS failed to create
     topics); in two_storey, section 1 on the garage's north side is right next to the main
     building, and the viewpoint went into the main building's margin (the eave line 0.1 m
     off compared with the previous run; in replay unrelated to the change); both were
     rerun (`20261128-163629`) and passed (8/8, 26/26). In two intermediate regressions on
     the same day, row_end failed twice: the townhouse row's unit boundary judgement took
     the top edge of a blue window on the wall for a change in wall colour. This happens
     when the photo point is low and more wall shows, and it is unrelated to the changes
     here (in replay the eave height was the same as without the evidence); excluding
     windows in the prompt would also exclude the boundary of the siding under a grey
     horizontal band (one real boundary was missed 5 times out of 6), so it was not
     changed.
   - 2026-11-28 evening, townhouse rows at 10 m (section 8, item 1), the approach the user
     chose:
     (A) Pieces separated only by cells not seen, and no more than 4 m apart, count as one
     building (`unseen_gap` in `heightmap.buildings`, `SurveyConfig.unseen_gap`). Evidence:
     a cell not seen takes the height of the highest roof surface next to it; if its column
     is confirmed free all the way down from this height to more than 1 m below it, the
     roof surface ends before that cell, and the pieces are not merged
     (`VoxelMap.open_down_from`). `open_down_to` (down from the highest free voxel) cannot
     be used: under a roof not seen, rays through windows cross the room, and the highest
     free voxel is in the room. A gap where the ground is seen is not merged (unit test);
     when the ground is not seen and no ray passes low through the gap, two buildings 2 m
     apart are merged, and they are separated only after they have been seen from the side
     in flight.
     (B) When going to a station on the other side, if the route passes through cells within
     the building's bounding rectangle (grown by 1 m) that have neither been seen nor been
     crossed by any ray between the highest point and the margin above it, first take a
     look from above the roof surface already seen: the margin plus 1 m away from those
     cells (further back if the planner requires it), the margin plus 0.5 m above the
     highest point, facing that station (`HouseTask._roof_look`, scan label `roof look`).
     From there it can see the roof surface rising all the way to the ridge, and the space
     above the other side of the ridge; the planner then crosses the roof by the ridge it
     saw. In row_middle the first look saw the 8.5 m ridge, and the bounding rectangle grew
     from 3 m deep to 10.7 m.
     (C) `roof look` does not count as a survey scan (like a way check, it is used only to
     find buildings): it sees only the roof surface, and during alignment it was once
     turned by 9.3° (offline, where there is no heading error), adding a false eave 7.9 m
     high near the ridge.
     (D) When class A goes home along the way it came, it only goes as far as the first
     point in the open column above the takeoff point: after crossing the roof and coming
     back, the drone was already next to the takeoff point, but the route home crossed the
     roof once more along the history; one leg of it had been flown at the edge of the
     margin, the ridge was later measured 0.1 m higher, the plan was rejected, and the
     mission ended early.
     Tried changing the high ring's eave assumption from 3 m below the highest point to 4 m
     (at 10 m the high ring then drops to level with the highest point): row_middle passes,
     but two_storey (700 m, two eaves missed) and row_end got worse; not adopted.
     Offline (`mission_check.py`): at 18.5 m all six scenarios pass, distances unchanged;
     row_end triggers one `roof look`, 338→329 m. At 10 m basic 275, clean 276, rotated
     273, two_storey 447 m pass (the same as before the change); row_middle finds both the
     front and back eaves (before the change only the front), but the north one is
     measured 0.5 m too high and 1.3 m too far in, and the photos missed it; row_end finds
     the south and north eaves (before the change not the north one), the east end is
     still missed. Neither passes yet; for the reasons see section 8, item 1.
     Gazebo (18.5 m, Claude judging, `log/eval_m2/20261128-194401`): basic passes. row_end
     triggers one `roof look`: the previous station's scan did not get the pose at imaging
     time, so it recorded only hits and no free space, and the space behind the ridge
     counted as not seen from above; from above the ridge nothing within 18.5 m ahead was
     hit, the scan reported failure, and the free rays were recorded in the voxel map
     anyway. It judged 10/10 sections correctly, but the unit boundary judgement again took
     a window for a change in wall colour, and the west 4 m of unit 4's south side was not
     inspected (the known problem mentioned above). row_middle's north eave was 0.7 m too
     far in, and the photo caught the roof surface but not the gutter: replaying this run's
     scans (`sim/scan_replay.py`, without going through this change), it is still 0.59 m
     off after alignment, while in the previous round it was off by only 0.16 m; this comes
     from this round's heading error (-4.0..+3.3°) and the alignment. clean (the position
     estimate jumped 0.8 m before takeoff, so the plan's start was wrong), rotated and
     two_storey (PX4 stalled: 6 s and 1.1 s with no vehicle status) were environment
     problems. Rerun (`20261128-202943`): clean passes (10/10); rotated, two_storey and
     row_middle all landed again for lack of vehicle status; running rotated once more gave
     the same, so the runs were stopped. At that time the position messages were also
     0.5–0.7 s late (they should come at 100 Hz), and during the simulation the load on the
     6 cores was about 10; such warnings used to number 0–12 per round, these two rounds had
     24 and 34, the vast majority in flight, not while a decision was being computed
     (HouseTask runs only when deciding). So rotated and two_storey have not yet flown
     through in Gazebo with this change (offline both pass, distances unchanged); run them
     again when the machine is idle.
   - 2026-11-28 evening (2), end units: the cells not seen extend 15 m outward along the
     long axis of the townhouse row (`row_extension`); at the end where the target unit is
     the end of the whole row they no longer extend, and are only grown by 1 m, as for a
     detached house (`HouseTask._unknown_cells`; "is the end" uses `_unit_range`, the same
     evidence used when placing stations to judge where the whole row ends, which comes
     from the unit boundaries read during classification). The stations beyond this end
     were always placed, but they kept falling inside this range. If the classification is
     wrong and the row actually continues, the planner will plan there, but class A flies
     only through space confirmed free, and stops or skips when it sees the house. Offline:
     row_end at 10 m passes (376 m; before the change 592 m, with the east end missed),
     row_end at 18.5 m 284 m (329 m), row_middle unchanged. Gazebo (18.5 m, Claude judging,
     `log/eval_m2/20261128-220726`, load about 4): rotated 10/10, two_storey 26/26, row_end
     11/11, row_middle 6/6 all pass, and this round had not a single "no new vehicle
     status" warning. Flight distance by the true trajectory compared with the 11-28
     afternoon round: rotated 378→376, two_storey 537→541, row_end 352→339, row_middle
     396→398 m. With basic and clean, which passed earlier, all six scenarios have now flown
     through in Gazebo with the change in the previous entry.
   - 2026-11-29, the far low ring at 10 m (section 8, item 1). The stations of row_middle's
     far low ring descend at 20° along the back of the row and stop after 2–3 m: what
     blocks the way is a layer of voxels just below and slightly behind the drone,
     1.1–1.2 m lower, which is never confirmed free. The body is taken as a vertical
     cylinder, so the space swept on a slope is about 1.3 m lower than the route (0.75 m
     half height plus 1.5 m radius × tan 20°); this layer can be seen only from about 8.8 m
     or more back on the same slope, where the slant distance is already at the edge of
     10 m; along the way there is one frame per metre, and the frame that happens to be at
     that point is beyond the range.
     Simulated in open space (ground only, one frame per metre in flight, one scan at the
     hover point, 10 m): flying level 0/2 m first and then descending, it cannot descend at
     all; after 3 m of level flight, at 20° it stops after descending 3.1 m, at 19° after
     3.9 m, at 18° and 18.1° it descends 6.5 m in one go; at 18.5 m, 20° also needs 3 m of
     level flight first. Two other changes were measured and not adopted: changing "the
     half of the margin behind the drone is not checked" from the 3D direction to the
     horizontal direction gave exactly the same results in the six 10 m scenarios; lowering
     the slope to 15° everywhere (changed only in the measurement script) was worse, since
     row_middle's far stations had no room for a gentler slope. The changes (the rule is
     not relaxed, only made stricter):
     (A) The slope limit is computed from the effective range (`explore.seen_slope_deg`,
     `ExploreConfig.max_slope_deg`): from no further back on the same slope than the
     effective range minus 1 m, with the camera looking 28° down (29° minus the about 1°
     lost by sampling every other pixel), the bottom of the swept space must be visible;
     20° at 18.5 m, 18.1° at 10 m. All the `too_steep` checks and the statistics in
     `mission_check.py` now use it.
     (B) A climb or descent not yet confirmed free (slope over 5°, not in the open column)
     that does not have a straight flight of 3.5 m in the same direction just before it
     first flies level in a straight line in its direction for 3.5 m
     (`ExploreConfig.lead_in`; `lead_in`/`seen`/`before` of `explore.sloped`; `before` is
     the point where the drone was before it flew straight to the start,
     `HouseTask._came_from`). When there is no room for the level leg, it goes without one,
     as before (`HouseTask._sloped`).
     (C) Ways for a stretch that is too steep to gain horizontal distance
     (`explore._slope_options`): before, a climb could only back up first and a descent
     could only overshoot and come back, and climbing or descending in another direction
     was offered only for a vertical stretch; now both climbs and descents can back up
     first or overshoot, and a stretch without enough horizontal distance (not only a
     vertical one) can also climb or descend in another direction and then fly level back;
     the shortest is taken. row_middle crosses the ridge at 13.7 m and has to descend 9.2 m
     to above the back station: overshooting forward goes beyond the distance limit from
     the takeoff point (45 m), and backing up would enter the house, so now it descends
     along the row. The first version offered these ways only when a level start was
     needed, and in Gazebo (10 m, records deleted) the photo point of row_middle's north
     section 4 was skipped because of this: that descent was already confirmed free and
     needed no level start, so only the original two ways were left.
     Offline (`mission_check.py`), flight distance before → after the change: at 10 m
     row_middle fail 591 → pass 441 m (south and north eaves both 12.5 m, 5.4 m high, true
     5.4 m), row_end 376 → 342, two_storey 447 → 406, basic 275 → 276, clean 276 → 276,
     rotated 273 → 274; at 18.5 m row_middle 350 → 357, two_storey 461 → 405 (climbs and
     descents between the high and low roof surfaces now have a shorter way), the rest the
     same; none has a leg over the slope limit.
     Gazebo (Claude judging): 10 m (`log/eval_m2/20261129-104536`, KEEP) row_middle 8/8,
     row_end 12/12, the first time townhouse rows pass with a 10 m range; both row_middle
     eaves 12.5 m, 5.5 m high. 18.5 m (`log/eval_m2/20261129-110404`, KEEP) all six
     scenarios pass: basic 8/8, clean 10/10, rotated 10/10, two_storey 26/26, row_end
     11/11, row_middle 6/6. Flight distance by the true trajectory compared with the
     previous round: basic 369→353, clean 357→350, rotated 371→374, two_storey 534→477,
     row_end 334→349, row_middle 394→392 m; at 10 m row_middle 474, row_end 362 m. Outside
     the open column no leg is steeper than 21°; in the 10 m round, counted against 18.2°,
     3 legs were at 18–19°, which is the error from rounding waypoints to 0.1 m in the log
     (the steepest leg is 1.7 m horizontal with a 0.6 m descent; at 18.1° it should be
     0.56 m).
   - 2026-11-29 (2), detached houses in Gazebo at 10 m (Claude judging,
     `log/eval_m2/20261129-133955`, KEEP): basic 8/8, clean 10/10, rotated 10/10 pass;
     two_storey 27/31 fails. There is an extra false eave, 11.9 m, 5.7 m high (upper north
     gutter (2), overlapping the main south eave); the 4 sections assigned to it were
     skipped because there was no safe viewpoint, and because of this sections 2–4 of the
     main south eave were not inspected; the debris in the garage's south eave was not
     photographed either. The cause is in scan alignment (`register.align_scans`): the last
     station (low ring station 27, about 10 m southwest of the house, seeing only the porch
     and the ground, with very few wall points) should have been turned by -1.5°, but was
     turned by +8.2°. The coarse heading search chose correctly (near 0° the most points
     fall on the walls); the point-to-plane refinement afterwards pulled it off. Replaying
     this run's scans (`scan_replay.py`) and changing only the seed of the random sampling,
     in 2 of 6 replays some station was turned about 7° the wrong way; the two_storey of the
     18.5 m round (`20261129-110404`) was stable in all 6. At 10 m, 6 of the 13 high ring
     stations measured not a single point and 2 stations only about 50 points (more than
     10 m from the house), and only 19 scans took part in the alignment (29 at 18.5 m).
     Tried and not adopted (the code is in `git stash`): after refinement, if fewer points
     fall on the walls of the other scans than before, the move is not adopted. On the 12
     runs of the three 11-29 rounds (4 seeds each), turns more than 3° wrong dropped from 10
     to 4, extra eaves from 2 to 0, and the RMS heading error from 0.67° to 0.56°; but on
     the 33 runs from 11-27 to 11-28 (mostly 18.5 m, 2 seeds each) it was worse: the RMS
     rose from 0.34° to 0.41°, and extra eaves from 3 to 13 (8 of them in one row_end run,
     across its two seeds). On ideal synthetic scans this rule also turned the first
     station's 6° error back by only 5.2°: the neighbouring scans had already been aligned
     to its position at the time, so a more accurate refinement left slightly fewer points
     on the walls. The relaxed variants (let it pass within 1° of the heading adopted the
     first time, allow 20% fewer, compare with the uncorrected scans) were none of them
     better than no check on those 12 runs; a final round of refinement limited to 0.5° did
     not recover it on the synthetic scans either. Also, the survey scans in
     `scan_replay.py` now exclude `roof look` too, consistent with
     `HouseTask._survey_scans`.
   - 2026-11-29 (3), the four items of the code review (782d011 to 7a364a8), all changed:
     (1) A start inside the body of a no-fly zone (`check_plan`): before, when the start was
     inside the body, that leg was not checked at all, and the next leg was judged the same
     way, so a plan could fly further in first and then back out; the body in the height
     grid (`inflated(0)`) is at most one cell larger than what was seen, and 0.1 m from the
     wall counts as inside. Now every kind of no-fly zone has `depth()` (the distance to the
     nearest point outside the zone, sideways or upward): for a plan starting inside the
     body, no point on any leg is deeper than the plan's start (tolerance 2 cm, measured
     against the plan's start, so it does not accumulate leg by leg); for a start deeper
     than the margin no plan is accepted. The plan the review reproduced (0.1 m inside the
     wall, 2 m further in first, then back out) used to pass and is now rejected.
     (2) The voxel evidence outside the eave (`clear_below` in `edge_cells`): before, it
     counted down from the highest free voxel in the column (`open_down_to`); when the roof
     was not seen and below there were only rays through windows, the highest free voxel
     was in the room, and the roof surface seen would be judged to end there (unit test:
     with half the roof not seen, there used to be an extra false eave facing that half).
     Now it counts down from the height of the roof surface next to it (`open_down_from`,
     the same as for merging a townhouse row), and `open_down_to` is deleted. In case at
     10 m the outside of the eave is not seen at roof surface height: the voxel maps from
     the moment the eaves were recognized in Gazebo at 10 m (clean, two_storey, row_end,
     row_middle) were exported temporarily and compared; beyond 0.5 m outside the eave,
     everything from above the roof surface to below the eave is confirmed free, and the
     old and new algorithms recognized exactly the same eaves (two_storey's south porch
     eave relies on this evidence and is missed without it).
     (3) Level flight before a slope (`lead` in `explore.sloped`): before, when legs in the
     same direction were accumulated backwards, the slope was not considered, so a
     preceding climb also counted as level flight. Now, going backwards, it first skips the
     legs in the same direction with the same grade (climb per metre differing by no more
     than 0.02, `SAME_GRADE`): that is the same slope, and where the slope starts it
     likewise has to fly level first; then it accumulates the level legs before that.
     Climbs and descents with a different slope do not count as level flight.
     (4) When the effective range is too short for any slope to be seen (`seen_slope_deg`
     is 0, under 3.4 m), `_slope_options` divided by zero. Now it offers no ways, only level
     flight and climbing or descending in the open column; distances under 1 m also return
     0 (before, a negative distance gave 20°); `WUKONG_DEPTH_RANGE` must be positive
     (`geometry.depth_range_from`), otherwise there is an error at startup.
     Offline (`mission_check.py`): at 18.5 m the results and flight distances of the six
     scenarios are exactly the same as before the change; at 10 m all six scenarios pass,
     only row_middle 441 → 452 m (more level legs), and none has a leg over the slope
     limit.
     Gazebo (Claude judging): at 10 m basic 8/8, clean 10/10, rotated 10/10, row_end
     11/11, row_middle 8/8 pass, two_storey 24/28 fails (still the false eave from the scan
     alignment turning a scan the wrong way, see the previous entry); at 18.5 m all six
     scenarios pass: basic 8/8, clean 10/10, rotated 10/10, two_storey 26/26, row_end
     11/11, row_middle 6/6 (`log/eval_m2/20261129-194712`, KEEP). The 10 m records:
     `20261129-190137` (townhouse rows, including the voxel map from the moment the eaves
     were recognized, `mission/eave_debug.pkl.gz`) and `20261129-193022` (basic, rotated),
     both KEEP; the round with clean and two_storey and the round of (a) and (b) below were
     not given KEEP and have been deleted by the automatic cleanup. In all the runs not one
     plan was rejected by the check.
     Two other problems were found (fixed in the next entry): (a) at 10 m, clean once
     estimated the ground at 1.48 m: neither the look-around nor the high ring could see
     the ground; in the first look-around after takeoff it saw a cluster of horizontal
     points 8.5–9 m to the north and 1.4–1.5 m high, just over the "peak" threshold (92
     points, threshold 89; normally the ground peak has thousands of points), so the low
     ring flew at 6 m instead of 4.5 m, and not a single eave was recognized. (b) At 10 m,
     basic's overview photo was taken 3 m north of the takeoff point at 6 m high, with the
     camera level; the image shows only the south roof surface and no walls, and this time
     the model judged it not a house (earlier on 11-29 and afterwards it judged it a
     detached house, once each).
   - 2026-11-29 (4), the two 10 m problems found in the previous entry (the user asked for
     them to be fixed):
     (a) The ground peak must have at least 300 points (`min_points` of
     `heightmap.ground_height`; the scan takes one point every 4 pixels); before, it only
     had to be 4 times higher than the average. Using the scans of 93 Gazebo runs,
     recomputed at every moment in flight: the peaks taken as ground were all near the
     true ground (-0.15 to 0.35 m), with at least 426 points; at 10 m, before the low ring,
     there were often small peaks of 40–140 points, some just under the threshold (80 vs
     86); the time it went wrong it was 92 vs 89. With the new threshold, the ground
     estimates of these 93 runs are all unchanged.
     (b) The overview photo (`HouseTask._overview`): when the house is lower than the drone
     and the drone is not in the open column, first go back along the way it came into the
     column, then descend there and take the photo; if there is no such way, stay where it
     is and keep the altitude. At 10 m the discovery phase has to move forward 3–6 m to find
     the house, and the photo used to be taken at 6 m high; for a detached house only the
     roof surface can be seen from there. Houses higher than the drone (townhouse rows,
     two_storey) never needed a descent and are not affected; at 18.5 m the house is
     always found above the takeoff point, so they are not affected either.
     Offline: at 18.5 m the results and flight distances of the six scenarios are exactly
     the same as before the change; at 10 m all six scenarios pass, basic 276 → 285, clean
     276 → 286, rotated 274 → 327 m, the rest unchanged. The extra in rotated is in the
     survey: starting from the column, the ring's starting bearing changed by 3°, and the
     high and low rings each got one more station at the end (the high ring's last station
     at 362°); the eaves and photos are the same as before.
     Gazebo at 10 m (Claude judging): basic 8/8, clean 10/10, rotated 10/10 pass
     (`log/eval_m2/20261129-212155`, `-214334`, KEEP). basic and rotated found the house
     3 m north, went back to above the takeoff point and descended to 3.2 / 2.8 m for the
     overview; clean found it above the takeoff point and descended to 2.4 m. All three
     were judged detached houses with "medium" confidence (before, taken at 6 m high, it
     was "low" or judged wrong). basic, after first flying to the high ring, reported
     `lost vehicle state` (the flake recorded in DEV_SETUP.md) and was interrupted; flown
     again, it passed.
   - 2026-11-30, two_storey at 10 m, two changes (episodes
     `knowledge/episodes/2026-11-30-scan-alignment-robust-kernel.md` and
     `2026-11-30-eave-with-nothing-behind.md`):
     (1) Scan alignment (`register.align_one`): each point is weighted by its distance
     from its plane (Geman-McClure, `KERNEL` 0.15 m). Before, every point within the gate
     (0.5 m) counted fully. For a scan with few walls, the least-squares heading went
     where the points 0.3-0.5 m off their planes put it, not where the most points lie on
     walls: for the scan turned +8.2° on 11-29, the count of points on walls peaked at
     +2° and the refinement stopped at +5°. Replaying the scans of 13 runs at 10 m (6
     sampling seeds) and 77 at 18.5 m (2 seeds), against each scan fitted to the true
     world: at 10 m the worst heading error of scans that see walls fell from 7.2° to
     1.0° (rms 0.44° to 0.25°, turns more than 3° wrong from 2 to 0); at 18.5 m unchanged
     (worst 1.9° to 2.0°, rms 0.25° to 0.23°). Tried and not adopted: searching the
     heading again in every pass and refining within 1° of it; a prior on the heading
     (towards 0 or the neighbouring scans); freezing the heading of scans with few walls;
     kernels of 0.1 m (lost the far walls at 18.5 m) and 0.25 m, and one widening with
     distance. Gazebo at 10 m (Claude judging, `log/eval_m2/20261130-175102`, KEEP):
     basic 8/8, clean 10/10, rotated 10/10, row_end 11/11, row_middle 8/8 pass;
     two_storey 26/29 fails, for another reason:
     (2) An eave seen with nothing behind it (`heightmap.eave_lines`): the high ring saw
     nothing of the main roof, and the low ring saw the south eave from below as a strip
     0.3 m deep, with only the wall under it and the window recesses behind. The back of
     the strip dropped to them and came out as a second, 7.8 m eave facing into the house,
     0.1-0.2 m behind the real one; it stayed with the scans at their true poses. Now, of
     two eaves back to back (parallel, facing apart, within 0.5 m in height, less than 1 m
     apart, overlapping by half), the one facing into the building (towards the mean of
     its edge cells) is dropped when the other faces away. On the 90 earlier runs the
     rule never fires. Offline (`mission_check.py`): six pass at 18.5 m and at 10 m, the
     same distances as before. Gazebo at 10 m: two_storey 26/26 and 28/28
     (`log/eval_m2/20261130-184737`, `-185856`, KEEP); in the first, replaying shows the
     rule removed a 3.2 m inward-facing eave. Gazebo at 18.5 m with both changes
     (`log/eval_m2/20261130-191016`, KEEP): basic 8/8, clean 10/10, rotated 10/10,
     two_storey 26/26, row_end 11/11, row_middle 6/6 pass. Offline with both changes:
     the same six pass at both ranges, the same distances.
   - 2026-11-30 (2), 10 m made the default (the owner's decision; `WUKONG_DEPTH_RANGE=18.5`
     for the old range). Offline with no flag: the same six results and distances as
     with `--depth-range 10`. Gazebo, first round at the default (Claude judging,
     `log/eval_m2/20261130-202300`, KEEP): basic 8/8, clean 10/10, rotated 10/10,
     two_storey 26/26 pass; both rows fail, neither from the two changes above (they act
     only after the survey):
     (a) row_end: during the low ring, a survey step was rejected by the plan check, and
     the mission went on with the old plan, home. The new way home followed the trail
     back up the slope flown earlier from the high ring, (N 0.4, E -10.1, alt 9.5) down to
     (N 8.9, E 2.5, alt 4.5). That leg passed 3.1 m from the true house, but the corner of
     the end unit seen since then put the "surroundings (seen)" within the 2 m margin. A
     leg flown safely is not cleared again on the latest map; the way home has to be
     checked and routed again when the map changes.
     (b) row_middle: low ring stations 9-11 on the far side were skipped ("steeper than
     the camera sees ahead, with no room for a slope"), as on 11-28 before the slope
     changes; the north eave was measured from the high ring only, 6.1 m high, and its
     photos missed it (4/7).
     In the Gazebo runs at 10 m since the slope changes of 2026-11-29, row_end and
     row_middle each passed 3 of 4.
   - 2026-11-30 (3), the review of 65faaed:
     (1) In (a) the old plan, kept when the decision was rejected, flew the very leg the
     check had just rejected: it had been checked on an older map. Now `Mission`, when a
     decision with new limits is rejected, checks what is left of the old plan on those
     limits too. If it passes, the mission goes on with it, on the new limits. If not,
     neither plan is a way out: the drone hovers where it is (`Phase.HOLD`) for the safety
     pilot, as L5 asks when the way back is blocked, and after `handover_wait` (60 s) with
     nobody taking over it lands there, the last resort. `mission_check.py` applies the
     same rule. Unit tests: a leg both plans share and the latest map blocks is never
     flown; an old plan that still passes goes on.
     (2) `mission_check.py --depth-range=18.5` ran at the default range: the range was
     taken from `sys.argv` before the perception modules load, and only the spaced form
     counted. It is now parsed there with argparse, as `main()` parses it, and each
     scenario's line gives the range used. A test checks both forms and the default.
     (3) A test that the default range is 10 m and `WUKONG_DEPTH_RANGE=18.5` overrides it:
     a reading at 12 m is dropped by default and kept at 18.5 m.
     Offline, both ranges and both spellings: the same six results and distances.
     Gazebo at the default afterwards: row_end 13/13 (`log/eval_m2/20261130-220926`, KEEP);
     row_middle broke off there on the known `lost vehicle state` flake (DEV_SETUP.md),
     and passed 8/8 when flown again (`-222140`, KEEP), its far low ring flown this time.
     Not counting the flake, row_end and row_middle have each passed 4 of their last 5
     runs at 10 m.
   - 2026-11-30 (4), the way home on the latest map (`HouseTask._corners_cut`; episode
     `knowledge/episodes/2026-11-30-way-home-on-the-latest-map.md`): class A goes home
     back along its trail when the planned way is not all seen free. Legs cut short were
     checked on the latest map, but a leg of the trail itself was flown again unchecked,
     as flown once; on row_end (a) above it had come within the margin of a corner seen
     since. Now (1) from each point of the way back, it first tries to fly level to above
     the takeoff point, where the open column is the way down: seen free, clear on the
     planner's map, and level, so never too steep. On row_end that leg, from the low ring
     at (N 8.9, E 2.5, alt 4.5), passes 3.7 m from the true corner (whether it was seen
     free in that run cannot be told from what was saved).
     (2) A trail leg is kept only if it passes the plan check on its own, on the limits
     Mission checks against (`_flight_limits`, without the unseen cells of the building:
     a trail may pass over them); a leg starting within a margin may go out, as in the
     check. If it fails, the planned way home from there is taken if class A may fly it;
     if not, the leg stays and the check decides (the mission then holds for the pilot,
     entry (3)). A unit test: a trail back up a slope now too near a corner seen since
     goes level to the column instead. Offline: all twelve runs (six scenarios, two
     ranges) pass; distances are the same except row_middle at 10 m, 452 -> 435 m (the
     way home levels to the column sooner). Gazebo (Claude judging), no plan rejected and
     no hold in any run: at the default 10 m (`log/eval_m2/20261130-230746`, KEEP) basic
     8/8, clean 10/10, rotated 10/10, two_storey 26/26, row_middle 8/8 pass; row_end fails
     for another reason: the photo was judged a middle unit ("a dark-walled home to the
     right"), so the row was taken to go on past its east end, the stations there fell in
     the unseen extension, and the east gutter came out 3.3 m of 11 m (the unit reading,
     the next entry). At 18.5 m (`log/eval_m2/20261201-000439`, KEEP) all six pass. At 10 m
     row_end has now passed 4 and row_middle 5 of their last 6 runs.
   - 2026-12-01, the end unit from depth (`HouseTask._row_ends_seen`,
     `_end_unit_from_depth`; episode
     `knowledge/episodes/2026-12-01-end-unit-seen-from-depth.md`): in (4)'s round the
     end unit's side wall, in shadow, was taken for another home, and the unit's east end
     was read 1.4 m short. Of the 52 row judgements kept from Gazebo it is the only wrong
     one (1 of 26 on row_end, 0 of 26 on row_middle). But the drone, finding the house
     from east of its end, had looked past that end before the photo: offline, rays had
     crossed the strip 0.5-2 m past it 1.5-3 m above the ground. Now depth checks a
     "middle unit": the row ends at one end of the outline seen if over 60% of that strip,
     across the row, rays crossed lower than 2.5 m above the ground or the ground was seen
     (a ray under something seen standing, as through a gateway, does not count); a unit
     read to end within 3 m of such an end is the end unit (`SurveyConfig.end_strip`,
     `end_clear`, `end_seen_share`, `end_unit_gap`). Checked at the photo and at every
     survey step, only from middle to end; the report's notes say so. The ends are taken
     along the ruler (the line through the unit's ends), not along the outline's longer
     side: in Gazebo the part seen at the photo was 6.6 m deep and 5.8 m wide, so the
     longer side ran across the row (offline it came out the other way round). Unit tests
     for both shapes, for a unit 6.5 m from the end and for nothing seen past it (both
     stay middle units), for an end seen later, and for the gateway. `run_task
     --house-answer` (`HOUSE_ANSWER=... ./scripts/eval_m2.sh`) gives a recorded answer
     instead of asking, to fly again with a judgement met before; the one above is
     `sim/answers/row_end_judged_middle.json`. Offline with that answer (a middle unit,
     its east end 1.5 m short): before, the east gutter was not surveyed; now it is an end
     unit from the photo on, at 10 m and 18.5 m, and passes. In row_middle at most 20% of
     the strips past the ends were seen low, its unit's ends 4-14 m from them. All twelve
     runs: the same results and distances. Gazebo at 10 m with the recorded answer: the
     first version, along the longer side (`log/eval_m2/20261201-092324`, KEEP), turned it
     into an end unit only at a later survey step ("depth shows the row ending 1.4 m past
     it, at its east end"); the east gutter came out 11.4 m, 11/11 right, no problems.
     Along the ruler (`-095316`, KEEP): an end unit at the photo, before any station
     ("ending 1.3 m past it"); east gutter 11.5 m, 11/11, no problems. With Claude judging (`log/eval_m2/20261201-093232`, KEEP): row_end
     10/10 (judged an end unit), row_middle 8/8 (stays a middle unit). Each row has now
     passed 4 of its last 6 runs at 10 m; both row_end failures are fixed, row_middle's
     far low ring is still open, and one row_middle run was the flake.
   - 2026-12-01 (2), recording decisions to replay them (`wukong_mission.replay`,
     `wukong_perception.depth_record`, `sim/decision_replay.py`): row_middle's far low
     ring, skipped in `log/eval_m2/20261130-202300` ("steeper than the camera sees ahead,
     with no room for a slope" at N 9.8 and N 19.2, alt 13.5), was flown in the other 6
     Gazebo runs at 10 m, and offline in every run: at the defaults, and with heading
     drift 3 deg and position drift 0.1 m over six seeds. What stopped every slope there
     could not be told: the run kept the scans' hit points, not the rays that came back
     with nothing, so the voxel map of the moment cannot be rebuilt. Now every run records
     each decision's inputs: its label and pose, how many scans had come in, the
     house-type answer, and the depth pixels behind every frame (every 4th of a scan,
     every 8th in flight, as converted), with which frames the voxel map took at each
     decision. A new HouseTask given them in the same order makes the same decisions:
     offline, basic 36 of 36, row_middle 38 of 38, row_end 36 of 36 (`mission_check.py
     --record`; `sim/test_decision_replay.py` replays basic in every check); and from
     Gazebo, row_middle at 10 m (`log/eval_m2/20261201-114002`, KEEP): 32 of 32, the
     record 3.8 MB (659 frames). That flight flew its far low ring, and failed 7/8 for
     another reason: north gutter segment 1's close-up, taken 1.5 m past the party wall
     (`party_wall_margin`), showed unit 4's debris; the judge found the boundary at 84%
     of the crop, said only this home's side was judged, and still reported the debris
     on the other side. Still open.
     Offline, RayCastDepth now gives float32 ray ends as DepthCamera does, so that a
     record converts the same; of the twelve runs only row_middle at 10 m changed,
     435 -> 440 m (two more way checks). With no room for a slope, the log now says,
     for the climb or descent, each way tried (back off, overshoot, along a leg, or
     another heading) and what stopped it (`Planner.why_blocked`: which zone and where,
     the altitude limits or the distance from home). Next: fly row_middle until the far
     low ring is skipped again, and replay that decision.
   - 2026-12-01 (3), a close-up cut to the home's side (`GutterTask._inspect_one`,
     `gutter_task.CONTEXT`; episode `knowledge/episodes/2026-12-01-darkened-is-not-hidden.md`):
     in (2)'s Gazebo run, north gutter segment 1 ran 1.5 m past the party wall, the
     boundary was seen 84% across, and the crop judged was the whole segment with the
     neighbour's 84% darkened, their debris in it; the north side was in shade, so the
     darkened part was not much darker. Now the picture judged is cut to the judged
     columns with the usual context either side (8% of the segment's width, darkened),
     whether they were cut by a boundary seen or by the claim read from the overview; a
     segment judged whole is cropped as before. Unit tests: a boundary at 85% leaves a
     crop of the judged 15% and two strips (it was the whole segment before), and a
     whole segment's crop is unchanged. That close-up judged again with the boundary as
     found in flight: the new crop (246 px) 4 of 4 "no"; the old one also 4 of 4 "no",
     naming the block as outside the bright part, so the flight's "yes" was a rare slip
     that the new crop leaves no room for. Gazebo at 10 m with Claude judging
     (`log/eval_m2/20261201-121700`, KEEP): row_middle 8/8, row_end 11/11; six close-ups
     were cut at a boundary seen (judged 166-566 px, crops 122-148 px wider), all judged
     right. The far low ring was flown; both flights were recorded for replay (4.0 and
     3.5 MB). Each row has now passed 4 of its last 6 runs at 10 m.
   - 2026-12-01 (4), the far low ring left for when it recurs (owner's decision): seen once
     in 8 row_middle runs, and flying until it recurs (about 12 min and a set of Claude
     calls a run) costs more than it is worth now. When a scenario skips a survey station,
     `eval_m2.sh` now prints the skips and the `no slope from` lines, notes it in the
     summary, and writes the run's `KEEP` with the replay command, so the record survives
     `clean_logs.sh`. Tried on the logs: `log/eval_m2/20261130-202300/row_middle` (3 skips)
     is noted and kept, a clean run and a missing log are left alone. Of 160 scenario runs
     kept, 2 skipped a station.
   - Finding: the swept space is taken as a vertical cylinder (1.5 m horizontally, 0.75 m
     up and 0.75 m down). Taken as a 1.5 m sphere, the top of the sphere on a 20° climb
     only enters the view about 9.6 m ahead, and with a 10 m range it can hardly be
     confirmed. With a cylinder too, the top of a climb can only be seen from further back
     on the same line: scanning only at stations, from a hover only about 2 m can be
     confirmed. So **mapping while flying** is needed: depth frames along the way are added
     to the voxel map with the full pose at imaging time. The operator-confirmed open
     column above the takeoff point has a radius of at least about 3.5 m: the camera sees
     both sides of the 1.5 m body only about 2 m ahead.
Revised on 2026-12-04 ([PLAN.md](PLAN.md) M4): rules that tell what a thing is are frozen
(decision 18), and the steps below replace the old 4 to 7 (braking, evacuation, the
gimbal, class B):

4. Gutter debris below the lip in the scene generator, and the current code's baseline
   against it. Done 2026-12-04 ([PLAN_LOG.md](PLAN_LOG.md) M4): every one of the 9 sections with
   debris below the lip was judged clean from level photos 7–15° down, where the debris
   shows from 20–40° (`log/eval_m2/20261204-202804`, `20261204-210533`).
5. The gimbal photo camera and the down-looking depth camera in Gazebo (class A+D, as
   planned for the real drone). Done 2026-12-04 ([PLAN_LOG.md](PLAN_LOG.md) M4): both checked
   against the scene's truth from the true pose; the gimbal photographs the gutters from
   step 6a on.
6. The viewpoint ladder from above (L1, level 0), and surveying from above the roof, on a
   generic scene with close neighbours on both long sides and woods behind. Split on
   2026-12-05: 6a, photos from above, done ([PLAN_LOG.md](PLAN_LOG.md) M4); 6b, surveying from above
   the roof on that scene (`close_neighbours`), done the same day: the owner's lot bounds
   every leg, class A+D comes straight down where its down camera sees the column free,
   and the roof ring surveys from above the roof's edge where the high ring cannot stand
   ([PLAN_LOG.md](PLAN_LOG.md) M4). Since 2026-12-09 it goes above the roof again after the low
   ring where nothing past the roof's edge was seen (`HouseTask._edge_stations`,
   `heightmap.unseen_edges`).
7. The site prior's interface; in simulation, priors made from the scene with errors
   (offset, trees grown, a structure missing, snow). Done 2026-12-06 (L0, "The site
   prior"; [PLAN.md](PLAN.md) M4, step 5).
8. Reading the open lidar point clouds; a private scene of the owner's house, never
   committed. Reading done 2026-12-08 (`wukong_mission/lidar_prior.py`; [PLAN.md](PLAN.md)
   M4, step 6). The private scene made the same day, flown offline from the driveway: a
   narrower open column given by the site, and margins that stop at its edge (L0, "How
   to observe"); its long sides, on a lot 2 m wider than the house, next.
9. Depth noise measured on real data; the way home under it (the trail home within 4.5 m
   of a bare crown seen since, `log/eval_m2/20261203-172647`).
10. Real-time braking (L3), evacuation and the failure table (L5) with fault injection,
    landing at the nearest safe spot, the battery and wind; finally the acceptance test of
    PX4 automatic return (L4).

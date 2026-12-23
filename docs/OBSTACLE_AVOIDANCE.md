# Obstacle avoidance design

This document is the design for the obstacle avoidance part of M4. It was settled in
discussion on 2026-11-23 and revised after the design review on 2026-11-24: evidence of
free space (L2), evacuating with the capabilities left after a failure (L5), measurable
braking conditions (L3), what PX4 return actually does (L4), acceptance criteria
(section 5). Decisions are collected in section 7, technical details to check during
implementation in section 8, and the implementation order in section 9. If the
implementation changes anything, update this document to match. The entry-by-entry record
of the first steps is archived in [OBSTACLE_AVOIDANCE_LOG.md](OBSTACLE_AVOIDANCE_LOG.md);
changes since are described in their pull requests.

Revised on 2026-12-04 for the direction set after an external review ([PLAN.md](PLAN.md),
section 1 and M4): no person in the loop from takeoff to landing; a forward and a
down-looking stereo camera (sensor class A+D, section 3); photos from above with a gimbal camera as level
0 of the viewpoint ladder; a site prior from open data that only adds caution; an abort
lands at the nearest spot known to be safe.

Revised on 2026-12-18 for the direction set after the research on how other systems fix
their target ([references](references/README.md); [PLAN.md](PLAN.md), principle 2 and
M4): decisions by AI, safety by geometry; the target's outline is fixed from above, by
the model, before any close flying (L0, "The target's outline first").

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

1. **Decisions by AI, safety by geometry** (PLAN.md principle 2). Obstacle avoidance
   depends only on positions and distances: coordinates of known obstacles, points
   measured by depth. What an operator would decide, the model decides: which building
   is the target and where its outline runs, what a thing seen is, where to look again,
   which viewpoint to take. Its answers reach the flight in three ways only: as an
   obstacle added or a margin widened, written as a geometric shape; as a choice among
   options that geometry has already found safe; and as the target to work on, every
   approach to which geometry still checks. Nothing a model or a site prior says can
   make a leg flyable, and a margin is narrowed only where measured geometry agrees
   (PLAN.md principle 6). Until 2026-12-04 a model's obstacle took effect only after a
   person confirmed it; from takeoff to landing nobody is asked now.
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
of the slope rule was measured (2026-11-28, offline at 18.5 m;
[OBSTACLE_AVOIDANCE_LOG.md](OBSTACLE_AVOIDANCE_LOG.md), step 3): almost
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

**The target's outline first** (2026-12-18; steps 1 to 3 are flown. Of step 4 the corners
get their heights, after the survey, and roof inside the outline that no scan saw is
looked at again; a place for another look chosen by the model is not built. Of step 5 the
survey goes round the outline, the report names what of it was not measured, and the
eaves are carried on along it for the photos, with several candidate viewpoints a
stretch; the model does not choose among those, geometry takes the lowest that shows
it). Before, the drone learned the house's outline from depth scans taken beside it, 10 m
at a time, and planned each survey ring by the house as known so far.
With a neighbour 3.5 m away that order fails: a ring laid out by half a house puts
stations over the neighbour's roof and over the house's own, a wall seen from the side
is taken for a tree, and no later scan can say whether a piece belongs to the target.
Other systems do not solve that question in flight; they fix the target's boundary
before flying close, on a picture from above, by an operator's hand
([references](references/README.md)). Here the model is the operator:

1. *Before takeoff.* The request, the owner's answers (the kind of house) and the site
   prior, where there is one, give a rough place and size for the target and the heights
   of what stands round it. This sets how high the overview is flown: the lowest height
   at which the target, by its rough size and a margin, fits the photo camera's lens,
   and above everything the prior or the first look round has.
2. *The climb.* From where the first look round saw the column overhead free, the drone
   climbs to that height and flies to above the target, over space the down-looking
   camera sees free as it goes. This is a flight through space seen, as every other.
3. *The mark.* The gimbal camera photographs straight down. The model gets the photo,
   the point below the drone marked on it, and what the owner said, and answers with the
   outline of the target's roofs, the other buildings, the trees, and the stretches of
   the outline it could not see (under a crown, cut by the picture's edge) or is unsure
   about (a roof that touches the target's and may be its garage or a neighbour).
4. *The check, by geometry.* The down-looking depth camera gives each corner of the
   outline its height and place. Along the outline the height must step down from roof
   to ground or to a lower roof; inside it must be roof. Where depth and the outline
   disagree, where the model is unsure, and where a crown hides the edge, the drone
   looks again, from a place the model chooses among those geometry allows (lower over
   that stretch, or from the side), and asks again. A stretch that stays unseen is kept
   as "judged, not seen": it gets a wider margin, and its gutter is reported as such.
5. *After that.* The outline is closed and has heights. Whether a thing seen later
   belongs to the target is decided by where it lies, inside the outline or outside,
   not by what it looks like. The survey and the photos are planned against the whole
   outline: several candidate viewpoints for each stretch of gutter, a candidate that
   stands in a margin dropped and the next taken, a stretch with none left reported as
   not inspected. The model chooses among candidates where the choice is one of what
   will show; geometry alone decides which candidates exist.

What this does not change: every leg is still flown only through space seen free, the
margins are the same, and the outline, like a site prior, never makes space free. A
wrong outline costs gutters missed or a neighbour's gutter reported; it cannot cost a
collision.

Measured on 2026-12-18 (`sim/outline_check.py`, 15 scenes, two answers a picture,
`claude-opus-5-5`):

| Photo from above | Detached house (13 scenes) | One home of a row (2 scenes) |
|---|---|---|
| 30 m, target in the middle | 26 of 26 outlines within 0.5 m of the truth (95th percentile of the edge error 0.06 to 0.21 m); none on a neighbour's roof | 1 of 4 outlined the one home; the others the row |
| 45 m | 26 of 26 (0.10 to 0.21 m); none on a neighbour's roof | 0 of 4 |
| 30 m, no grid drawn on the picture | 26 of 26 (0.05 to 0.23 m) | 0 of 4 |
| 30 m, camera 3.6 m off the middle | 20 of 26; 2 left an attached garage out and said it might belong; 4 pictures cut the roof | 1 of 4 |
| 18 m, today's altitude limit | the target fits the picture in 3 scenes of 13; 12 outlines of 26 left the garage out | the picture cuts the roof |

So: the overview is flown at about 30 m, which the altitude limit below must allow; a
detached house is marked from one photo; a row's home is not, because its roof shows no
line between homes, and its ends keep coming from the front as today (L1); where the
model left a garage out it named the garage in its note, in both cases from 30 m as
something that might belong, and that is what step 4 looks at again.
The model's guess of the roof's height from the picture was 0.8 m off in the middle case
and up to 4.4 m: enough to choose the climb, never used for a margin. An answer took
10 s in the middle case, 19 s at the longest, within the 30 s the drone hovers for a
decision. The scenes' roofs are plain red on plain ground under one sun, with one tree
over one corner; real roofs among lawns, shade and overhanging crowns will measure
worse, and the check is run again on real photos (M6).

In the flight (2026-12-18, `tree_corner` in Gazebo, `HouseTask._top_view`): once the
target is found the drone climbs the open column to 30 m, flies level to above what it
has seen of the target, facing ahead and looking before each stretch not yet seen free,
and photographs straight down with the picture's wider side along the building's longer
one. The first photo is taken over what the look round saw, the porch and the front,
6 m from the roof's middle, and cuts the roof; the drone then moves above the middle of
the model's outline and photographs again, twice at most. In the four flights flown
with the question as it now stands, the last outline lay within 0.5 m of the truth
(95th percentile of the edge error 0.17, 0.19, 0.25 and 0.43 m by the vehicle's true
pose) and none of it on the neighbour's roof, 2.5 m away. Drawn by the pose the drone
believed, which was within 0.08 m and 2.3 degrees of the true one in every photo, the
same marks measure 0.27, 0.34, 0.32 and 0.60 m. That is the mark in the picture. The
outline as first saved on the map is worse: every corner is put on one level, the
building's top as seen so far (6.2 m), and the wing's and the porch's eaves, at 2.5 m,
then lie too near the point below the camera: 1.2 m at the 95th percentile and 1.7 m at
most. The overview adds about two minutes to a flight and two or three questions of 10
to 21 s each.

*The corners' heights* (2026-12-19, `outline.measure`, `HouseTask._measure_outline`).
After the survey each corner gets the height of the measured roof at its edge, and with
it its place along the ray the mark gives. Every 0.4 m along each side, the roof's edge
is looked for in the scans' height map within 0.8 m of the mark; a roof that ends with
nothing measured past it counts too, since the ground beside a wall is often out of
range. A corner where a low roof meets a higher one becomes two, one on each level, and
a corner never measured takes the nearest height and is marked not seen. In three
flights in a row on `tree_corner` the saved outline's 95th percentile went from 1.15 to
1.20 m to 0.40, 0.45 and 0.50 m against the true roofs, by the pose the drone believed;
41 corners of 42 were measured, none more than 0.18 m off in height. With depth made from
the scenes' geometry, the model's 52 outlines of the 13 detached scenes lie within 0.10
to 0.40 m. What is left is mostly the heading the photo was taken at, 1.3 to 2.3 degrees
off.

*The survey laid out by it* (2026-12-19, `outline.around`, `HouseTask._update_building`).
The look round shows the front of the house only. On `tree_corner` that was 5 m of its
12 m depth, so the first ring lay over the neighbour's roof or inside its margin, and two
to four of its stations a flight were chosen and given up before the main roof came into
view. Now:

- From the first station on, the rings go round the rectangle of the outline and of what
  was measured of the house together. Measured cells nearer another building or a tree
  the model marked than the house's own outline are left out of it. An outline that the
  picture cuts, that is one of a row, or that holds less than half of what was measured of
  the house is not used, and the rings go round what is measured, as before.
- No ring station is chosen over another building the model marked, nor within the
  buildings' margin and 1.7 m more of one, as far as an outline placed on one level may
  lie off. The station moves to the nearest free place, or the roof ring covers that edge
  from above.
- After the rings, what of the roof inside the outline no scan saw is looked at from above
  it (the top ring, `HouseTask._top_stations`), from its side first, since roof not seen
  may stand as tall as any house. Rings round the whole home need this: a ring 8 m
  outside a garage passes the main roof behind it out of range, and nothing measured says
  that anything is missing.
- After the survey, each stretch of the outline a metre or longer with no eave along it,
  no gable seen there and no piece of edge reported already goes in the report as not
  inspected, with its place, height and side (`outline.unmeasured`).

The outline only adds to what the drone keeps away from. The part of the house not seen
yet is kept clear over the measured rectangle and the outline's both; a piece counts as
off the house, where a building's narrower margin may hold, only if it is outside both;
which of a site prior's buildings is the target is still told by what was measured; and
the other buildings marked are used to choose stations, not to clear a way.

In three flights in a row on `tree_corner` no survey station was given up (4, 2 and 3 in
the three flights before), no more than 0.3 m of a gutter was missing without the report
saying so (3.7 and 4.7 m in two of the three before), and the nearest the vehicle came to
a building was 2.2 to 2.5 m by its true pose (1.7 m before). One flight passed; the other
two missed 0.7 and 4.7 m of the west gutter beside the spruce, for which no safe
viewpoint was found (step 5). Offline the 15 scenes plan without a problem with the
target marked from above (`mission_check.py --ceiling 30`). With 2 degrees and 0.1 m of
pose error on `tree_corner`, five runs gave up no station, and two of them reported a
short eave that is not there.

*The photos planned against it* (2026-12-19, `outline.run_on`,
`HouseTask._along_the_outline`). An eave whose measured end the outline carries on past,
on the same line, at the same height and facing the same way, is photographed as far as
the outline has it, as long as the air on its line was not seen free: what a crown
hides from the depth cameras is photographed, or set aside segment by segment with the
reason, as the rest of that eave. For each part of an eave there are then many
candidate viewpoints, straight out from it and from beside it (L1, the viewpoint ladder);
one in a margin is dropped and the next taken. A stretch of the outline that carries on
no eave is reported, not photographed, as before.

Three things were learned on the way to the mark:

- Straight down, the roll the gimbal reports means nothing (at that pitch roll and
  heading are one turn; it read -80 and +59 degrees in one flight). The picture's top
  faces the vehicle's heading.
- Told only that the owner calls the home detached, the model left the one-storey wing
  out, "given the owner calls the home detached", and said it might belong. The
  question now says what detached means for the mark: no wall or roof shared with a
  neighbour, so every roof touching the home's roof is the home's. With that the wing
  was in every outline of a picture showing the whole roof (and, asked again about the
  earlier flights' pictures, in 3 of 3). The owner's word is input to the decision; it
  is not a rule about what a thing is.
- A picture that cuts the roof is not to be relied on: of four first photos asked with
  the new wording, one outline took in the neighbour's roof as "touching". Only an
  outline of a picture that shows the target whole is kept as the outline.

Not known yet: how far the drone's position drifts between the overview and the close
flight minutes later, which sets how far the outline can be trusted beside a neighbour
(at the moment of the photo the pose was 0.08 m and 2.3 degrees off); how well the
model draws an eave under a crown; what the down-looking depth camera returns of a roof
from 20 m above it, twice its range, so that step 4's check is made lower, over each
stretch, and not from the overview's height.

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
      Seen only from the side, a neighbour's wall and eave give no such support, and
      what lay on a prior's building only at some shift stayed a bare crown: on the
      owner's house its 4.5 m cost a survey station in many flights and held two
      (2026-12-11 to 13). So the drone asks (2026-12-13, `HouseTask._look`). What the
      prior would take for its building if it had that support, within 10 m and in
      sight, is photographed with the gimbal camera from where the drone is, outlined on
      the photo, and the model is asked what the outline holds (`classify.WhatIsIt`).
      Pieces within 2 m of each other are one look, if they hold half a square metre
      together: seen along it, the wall came in pieces of 0.2 to 0.8 m², 1.4 to 1.6 m
      apart. The model is shown, and answers for, only the cells in the picture and in
      sight from where it was taken, if they hold half a square metre, and a piece is
      photographed only if the photo as planned would show that much; the rest is
      looked at, not confirmed. Where the model says a building, with medium or high
      confidence, the cells shown count as that support at any height, while each
      cell's measured top stays within 0.3 m of the top photographed: what is measured
      over it later, branches over the wall perhaps, was not shown, and is looked at
      again, and a piece most
      of whose cells it called a building holds support whatever its size. The agreement above decides as before:
      the answer narrows nothing by itself, and a tree by a wall, or one the model takes
      for a building, must still lie on the prior's building as a whole. Six looks at
      most a flight, each 10 to 18 s of hovering; each answer is recorded, replayed, and
      scored against the scene's truth (`sim/evaluate.py`, LOOK WRONG), and the question
      is one of the engine checks; offline, the truth calls a point a building's only
      near its footprint, no higher than its top, and clear of every tree's branches
      (`classify.on_buildings`). Replayed with each look answered at once by the
      scene's truth, 6 of the 10 flights that skipped a high ring station and replay as
      flown no longer skip it, the held one among them; in two, no crown on a building
      was in the way. Not looked at yet: what only the frames on the way saw.
      A look needs less of a piece nearer (2026-12-15, `HouseTask._look_need`): as much
      as is as large in the picture as half a square metre at 10 m, and no less than
      0.2 m². On tree_corner a strip of a neighbour's eave, 0.36 m² when the drone was
      1.6 m from it, was taken for a crown; it measured more only once the drone was
      20 m off, and its 3 m then closed the way home: the drone came home without a
      photo.
      With no site prior (2026-12-15), the neighbours the scans tell by their roofs
      stand in for its buildings (`house_task.measured_pieces`). A piece is a
      neighbour's when the model has called most of its cells a building and 90% of
      it lies within half a metre of that neighbour's convex outline, no higher than
      half a metre over the highest point measured of it; the model's word is the only
      support, since a piece holding roof would have been told a building by the roofs.
      What it says still narrows nothing by itself. The house to inspect is left out:
      a neighbour is a building all of whose cells lie more than 1 m outside the
      house's outline as measured, so the house's own crowns, by which the photos are
      flown, are told by the frozen rules alone.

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
    every leg, flown or not (row_end, 2026-11-30): the thing itself; its margin, from
    2026-12-16, not against a leg flown (L1, the way back).
- The observation result is stored in a local site map (`config/local/`, not committed).
  The next time the same site is flown, it is read as a prior, like the open data fetched
  before takeoff, and rechecked after takeoff (trees grow, new things may have been put
  there, snow lies on the roof); where the observation disagrees with the map, take the
  more conservative value. Until 2026-12-04 a person confirmed the map once from a top
  view; from takeoff to landing nobody is asked now ([PLAN.md](PLAN.md) section 1).
- **The altitude limit** is 30 m (`Limits.max_altitude` and the public scenes' maps,
  since 2026-12-18; it was 20 m and 18 m): what the overview of the target needs (see
  "The target's outline first"). PX4's own geofence is not set yet; it is set to the
  same height before a real flight. This covers big trees of about 25 m plus a margin. The M7 site needs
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
  From 2026-12-16 a leg along the path flown is held to what was seen since itself,
  not to its margin (`check_plan`, `flown`). A margin stands for what may be there
  unseen: twigs past the branches seen, a wall past its corner, the error of a
  position. Where the drone has been, nothing was. On tree_corner a neighbour's wall
  and the house's own, seen in pieces from the side, were taken for bare crowns late
  in the survey (the frozen rules, section 3); their 4.5 m covered the trail, flown
  1.9 m and 3.4 m from them; no other way home was seen free, the step was refused,
  and after the hold the drone flew that same trail home, without a photo (twice in
  three flights, 2026-12-15). Refusing the leg did not keep the drone off it; it only
  ended the survey. The task still looks for another way first, the planned way home
  or a way round that rejoins the trail (`HouseTask._corners_cut`, asking with
  `margins_on_flown`), and keeps to the trail only when there is none; no leg, flown
  or not, may enter what was seen.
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
     a narrow lot"). Where a tree's margin closes part of a gutter to every viewpoint
     above, the segments are laid out round that stretch, not in equal parts
     (2026-12-14, `inspection._around_blocked`): the one next to it is 3 m long, its
     middle the first spot with a viewpoint, so its photo reaches as far into the stretch
     as a photo can, and only what no photo reaches is skipped. On tree_corner's west
     gutter, by the spruce, 0.75 m more is photographed than with equal parts.

     *From beside it* (2026-12-19, `pathplan.beside_viewpoints`). What then still has no
     viewpoint straight out from it is photographed from further along the eave and
     higher. The camera faces the house squarely, as from straight out, so the gutter runs
     level across the picture, only not in its middle; looking along a channel hides
     none of its bottom, so the 60° down are asked across it only. The places every
     0.5 m along the eave are the candidates, at each height the first one out from the
     gutter that is free; a photo is planned from the lowest that shows a whole segment, the
     segment within 0.9 of the picture's half width and nothing seen in the way, and
     further photos until no place shows another half metre. How high was measured, on
     photos rendered at 3.2 to 13.5 m above the lip and judged as in flight: up to
     10.5 m (7.5 mm a pixel) all 125 were judged right, from beside as from straight
     out, debris 0.3 m long on the channel's bottom among them. At 13.5 m no debris was
     missed in 56 answers, but a shadow on the ground along the lip was taken for silt
     in 3 of 84 about clean gutters. So the candidates go up to 10.2 m, and to 13.7 m as
     the last resort before the side views: a crown 16 m tall, its margin filled along
     the whole gutter, is passed over at that height. The margins are the same, and
     every leg there is flown through space seen free.

     That was measured on a scene without trees. A tree's shadow lying in the channel is
     taken for silt from any height, and the more often the higher: on `tree_corner`'s
     west gutter, clean, with the spruce's shadow on it, in 3 of 24 answers from 4.7 m
     above the lip, 5 from 7.7 m, 10 from 10.2 m and 14 from 13.7 m. Flying lower does not
     solve it; telling a shadow from debris is open.

     A viewpoint that comes to lie within a margin on the way, as more of a crown is
     seen, is replaced (2026-12-20, `HouseTask._next_viewpoint`): its segment is planned
     again by itself with what is known by then, once, and only with none left is it
     reported as not inspected.

     *Where the gutter is in such a photo* (2026-12-20, `geometry.gimbal_view`). Near
     straight down the gimbal's roll and yaw are nearly the same turn: half a degree of
     tilt reads as 10 degrees of roll, with a yaw of as much against it, which the
     mission does not use. Taken as a turn of the picture, the roll left what lies in the
     middle in place and put what lies 5 m aside up to 1.9 m off: the part cut out to
     judge showed the spruce or the ground. What follows the vehicle's heading is the
     picture's right side. Placed by that, the gutter was within 0.06 m of where it was
     expected on each of 218 photos from above of nine flights.
  1. **Front, camera level**: the standard viewpoint until 2026-12-04, 4.5 m from the
     eave. It shows the gutter's outer face and what stands above the lip; a section seen
     only this way is reported as partly inspected, never as clean.
  2. **Side**: move along the eave to outside the crown margin and shoot at an angle, or
     move further back and higher (the shooting distance still within what the camera
     allows). Implemented 2026-12-03 (`pathplan.side_viewpoint`): when no front
     viewpoint works, viewpoints 2 to 6 m along the eave at the front's distances and
     heights; the one seeing most of the section, if it sees at least two fifths of it
     and 0.5 m of it in one piece, by the prediction below on the survey's points
     (`PointSight`). Only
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
     m from the nearest part of it seen). Since 2026-12-20 the prediction looks at the
     last stretch before the gutter too, 0.3 m above the line of sight, and holds for
     views from the front as well: what stands against the gutter and higher than it
     hides it. The conifer against `tree_corner`'s south gutter was passed over before,
     and 0.5 to 0.9 m of gutter inside it was photographed from the side in three flights
     of three, for pictures of the tree; now it is reported as not inspected. What the
     frames in flight saw of trees counts as well, from 0.5 m out from the eave on: the
     scans miss branches that stand apart (two of the spruce's hid half of 0.92 m that the
     scans said would show whole). Nearer in it does not count, since those frames are not
     lined up and the gutter's own points would stand in its way: checked on the 602 level
     photos of the kept flights with nothing in front of the gutter, 5 looked blocked,
     where 56 did with all points counted.
     Until 2026-12-03 a point counted as seen only if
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
  was left out: taken in whole, it stopped tree_corner
  ([OBSTACLE_AVOIDANCE_LOG.md](OBSTACLE_AVOIDANCE_LOG.md), step 2).
- **And what they see of a neighbour** (2026-12-03): what is nearest a building along
  what was seen and lies more than 1 m outside the house's outline as measured so far
  keeps the buildings' 2 m (early in the survey that is some of the house's own roof as
  well: a building all the same). In Gazebo the way to a tree_corner ring station stopped for a look over the
  neighbour's front roof, seen only in flight, 1.6 m from it. Within 1 m of the outline
  it is the house's own, left out: the frames in flight are not lined up as the scans
  are, and a roof seen in them can stand a little off. A dense crown's is left out too:
  the scans see it whole. Replayed, no recorded house flight makes another decision for
  it.
- **And the top of a dense crown** (2026-12-20): the scans see its sides whole, but look
  from too low to see its tip. What was seen in flight over a dense crown's cells, within
  0.5 m sideways of them and higher, is that crown and keeps its 3 m. With photos taken
  from up to 13.7 m above the gutter this matters: in Gazebo the scans had
  `tree_corner`'s spruce 14.0 m tall, the frames on the way its 16 m, and a photo was
  taken 2.6 m from the tip. What was seen beside the crown stays left out.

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
  A leg flown again is checked against what was seen since, not against its margin
  (L1) nor the site prior's zones, which a placement may move (L0, the site prior).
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

How the budget is kept (`Mission._battery_short`, 2026-12-20). On every step of the
flight the charge PX4 reports is set against the seconds still needed: to the point the
drone is going to, from there back along the way it came (the same way `_back_out`
flies, at the setpoint's speed plus 2 s a leg), the landing at 0.4 m/s down to disarmed,
and one 60 s wait for the safety pilot. The seconds become charge at the rate this
flight has drained at: the higher of the rate since takeoff and the rate over the last
60 s, so a battery draining faster than before is believed at once and one draining
slower only slowly. Before 20 s of flight have measured it, a full charge in 15 minutes
is assumed. When the charge left, less that need, falls under 18% (the 15% to land with
and 3% for what the estimate leaves out), the drone goes home. The check does not wait
for the leg's end: it also turns back a drone that hovers too long.

Which way home (`Mission._ways_home`, `_low_battery`): the shortest of those open from
where the drone is, each counted whole from there.
- Back the way it came, at once: through the last point reached and along the trail.
  This one unless another is shorter by more than a second.
- On to the end of the leg being flown, and back from there: shorter where the leg
  closes a loop of the trail. If that leg then cannot be flown, back the way it came.
- By the plan's own legs home, where nothing but such legs is left in the plan: work
  before them (the last photo, a hover) is left. A drone on such a leg already flies on.

The need the charge is set against is what going on costs: the shorter of the last two.
The plan's own `ReturnHome` or `Land` is not turned. Holding for the pilot, the need is
the rest of the wait and the way back, and the hold is cut short for it.

A reading that stops. The battery is three things that share one clock and nothing
else: the sample (the last charge the link received, and when), the rate (measured
between the samples received in flight, 20 s or more apart), and what is done with no
reading. The clock is the link's, and no time is ever taken off it: the charge is spent
through a wait for PX4 too, which the mission's own clock leaves out. A sample is taken
once, by the time the link received it, not each time it is read (the link repeats it
for 5 s), and is the reading for 5 s (PX4 itself calls a battery unhealthy 5 s after
its last status).

| The reading | What the drone does |
|---|---|
| none before takeoff | does not take off |
| there | budgeted as above |
| none for 5 s, and no rate measured in this flight yet | home at once: a guessed rate is no budget |
| none for 5 s, with a rate measured | budgeted on the charge reckoned from the last sample |
| none for 30 s | home, whatever the reckoning says: a reckoning is no reading |
| back, once the drone has turned for home | home |

The charge reckoned is the last sample less the time since it at the highest rate
measured in this flight, which no later sample lowers; so the drone turns where the
reading would have turned it, or sooner. The price is a flight sent home early after
a spell of high drain: with samples off by up to 1% of a charge, 456 of 2000 random
flights flew their plan out against 464 without (the random tests of
`test_mission.py`). The report gives the reason and lists what was not photographed as
not inspected; a flight that ended before any photo was planned says the whole home
was not inspected.

Not in the budget yet: the cold, the wind (a headwind home takes longer), and a choice
by the model of what to give up when the charge will not cover the whole job (it goes
home when the line is reached, and what is left is what was planned last). A sudden
drop, which leaves no time for the way home, is the next case below.

**Where to land** (2026-12-04): an abort lands at the nearest spot known to be safe, not
straight down wherever the drone is, which may be above a roof or beside a crown. Safe
spots are the takeoff point and open ground seen free from above, with nothing
overhanging. Placing the drone does not show that the column above it is clear: the person
who places it confirms that before takeoff (L0), and a site prior that shows a crown over
the spot asks for another spot. Planned routes stay over the owner's lot; the owner agrees
with the neighbours before the real flights that in an emergency the drone may cross their
lots and land on open ground in their yards, so those count as safe spots only in the
"Seconds" row below, or when home cannot be reached in time. (Owner, 2026-12-22: a
sudden drop is such an emergency; wherever it is safe, the drone may come down on a
neighbour's ground.) The site map keeps the safe
spots, with the time to reach each. How soon to land decides how far to go:

| Situation | Time | What to do |
|---|---|---|
| The battery runs down as planned | Foreseen | The budget above keeps enough at every moment to reach a safe spot with a margin; at that line, go home. It never becomes an emergency |
| The weather turns (wind rising, a storm coming) | Minutes | Before takeoff the forecast is checked and the mission refused in a storm or strong wind; in flight, PX4's wind estimate over a limit sends the drone home early |
| A sudden battery fault or a strong gust | Seconds | First move level away from walls and crowns into open space (a few seconds), then land at the nearest safe spot; no climb, no gap |
| A motor or power failure | None | PX4 comes straight down; a hardware failure, counted apart |

#### A sudden drop: the design (2026-12-22; not built, and no code before it is agreed)

A first attempt (pull request 81, closed) gave the flight layer a list of places and let it
work out, from flags of its own, which line led to one. Three review rounds and an
independent read each found a line that nobody had checked, or a place chosen again and
again; and it flew to the first place on the way home, where the standard above asks for
the nearest safe spot. A place being safe says nothing of the way to it from where the
drone is. What was read of others' work is in
[the reference report](references/2026-12-22-emergency-landing-after-a-sudden-battery-drop.md).
The design below changes the unit of choice and who makes what. It has three parts, as the
owner asked: who does what, what is decided when, and the states a way down goes through.

Owner, 2026-12-22: a sudden drop is an emergency, and wherever it is safe the drone may
come down on a neighbour's ground.

**The unit is a way down**: the stretch from where the drone is to a place, every part
checked, and the column it descends in. It is made by the layer that holds the map and
carried out by the layer that flies. It carries what it was made for, so that the flight
layer can refuse it by arithmetic alone:

| Field | Meaning |
|---|---|
| `along` | The stretch the drone was on when the way was made: two points, the one it came from and the one it was flying to (a leg of the plan, a leg flown before, or the part of a failed leg it has flown). Hovering, both are the same point |
| `join` | Which end of that stretch the way starts from. The drone reaches it along the stretch it is on. No other line leads onto a way down |
| `legs` | From the join to over the place, all at the join's height: round an obstacle or not at all, never over it. Each leg is checked as a leg of any plan is (limits, every zone with its margin, the swept space seen free), except that a way made for a sudden drop may leave the owner's lot |
| `place` | Where it comes straight down, and from what height (`HouseTask.may_land`, kept from the first attempt: the column outside every zone and margin, and all of it within 1 m seen free by the depth cameras, unbroken, to 0.5 m above the ground) |
| `top` | The highest point of the way from the join on. A sudden drop takes no way whose `top` is more than the arrival tolerance above where the drone is: level or down, no climb |
| `off_lot` | Whether any point of it lies off the owner's lot. Such a way is for a sudden drop only |
| `seconds` | From the join to the ground, as the budget counts (a leg at `max_speed` and 2 s, down at 0.4 m/s). The flight layer adds the time to the join from where it is |
| `checked` | When the keeper last checked the whole of it: the frames up to that time were in the map |

The way home is one more way down, made by the mission itself from the legs it has flown
(and the plan's own way home where the drone is on it). It needs no map and no check.
It is worked out in one place and is the same for the budget's ordinary return, for a
sudden drop's choice (where it competes by its `seconds` like any other) and for the
fallback. How the ordinary return is flown does not change in this work.

##### 1. Who does what

```mermaid
flowchart TB
    subgraph P["The map: wukong_perception"]
        V["VoxelMap: what was seen free, what is occupied.<br/>Depth frames kept in flight wait here to be taken in"]
    end
    subgraph T["The keeper: wukong_mission, HouseTask, a thread of its own"]
        K["Each round: takes in the frames, checks the way in use,<br/>then makes the ways down for the stretch the drone is on"]
        C["Its checks: a search at one height, segment_free,<br/>swept space seen free, may_land, stretches closed"]
    end
    subgraph F["The mission: wukong_flight, the 20 Hz tick"]
        S["Holds the newest list and its own way home.<br/>Never waits, never plans, never reads the map"]
        E["Tells a sudden drop from drain, chooses by the table,<br/>checks by arithmetic, flies, counts time and failures"]
    end
    X["PX4: below its critical level, or when a pilot takes over,<br/>the vehicle is no longer the mission's"]
    V --> K
    K --> C --> K
    K -- "the list, replaced whole" --> S
    S --> E
    E -- "the stretch it is on, a leg that failed and where it stopped" --> K
    E -- "setpoints and the land command" --> X
```

| Layer | Answers for | Does not |
|---|---|---|
| The map (`VoxelMap`, the zones and limits) | What space was seen free and what is occupied | Know of batteries, of ways, or of the drone's plans |
| The keeper (`HouseTask`, its own thread) | Turning the map into ways down for the stretch the drone is on, nearest place first; checking the way in use again each round, whole; remembering the stretches that could not be flown and dropping every way through them | Send a command, or decide when a way is used or which |
| The mission (`Mission`, in the tick) | Telling a sudden drop; choosing; refusing a way that does not fit where the drone is or whose check is old; flying it; stopping; the time limits; the fallback | Read the map, search a path, or wait for anybody |
| PX4 | What happens below its critical level and when a pilot takes over | Get contested by the mission |

- **A round of the keeper**: take in the depth frames kept since the last round; check the
  way in use, if there is one, whole; then make ways from both ends of the stretch the
  drone is on, to the points flown through, the points planned and a 2 m grid of columns
  within 12 m, nearest first, until six are found or its time is used. A round a second in
  normal flight, every 0.5 s from the moment a way is chosen, and at once when the mission
  reports a new stretch or asks; 0.4 s of work at most.
- **Threads.** The tick reads the newest list, which the keeper replaces whole, and takes
  no lock a keeper or a decision can hold: PX4 leaves Offboard when the controller's proof
  of life stops, and the answer to a slow keeper is an old list, never a late setpoint.
  Frames are taken into the map by one thread at a time, under one lock: by a decision
  while one runs, by the keeper between decisions; the keeper reads the map under that
  lock. A frame is kept in flight every 1 m or 15° a camera; holding still, none is, and
  the map does not change.
- **Measured, offline** (`basic`, `tree_corner`, ray-cast depth, the development machine
  without Gazebo): a path to the nearest place 2 ms at most and to six places 13 ms;
  `may_land` for 169 columns 20 to 63 ms; a frame taken in 6 to 7 ms (40 ms at most), so a
  second's flight at 3 m/s with two cameras about 40 ms. Under Gazebo's load none of it is
  measured yet. It is measured first, before anything else is built, and the round's
  period is set from that.

**Validity: one rule, for every state.** A way is *checked* when the keeper, in one
round and with every frame up to then in the map, has found good everything of it not yet
flown: the stretch joined along, every leg to fly, and the whole column. Whole or not at
all. The mission starts a way, and moves on along one (joining, flying, descending), only
while its last check is no older than 2 s. It does not stop when the map changes: the map
changes with every frame, mostly far from the way, and a drone that stopped each time
would hold until the pack was empty (review, round 3). It stops when a round finds a part
of the way closed, and when no check has come for 2 s.

Outside the rule, both named: legs flown before, which the fallback goes back along
whatever the map says of them (the risk accepted for every way back, below), and the
column over the takeoff point, for which the person who placed the drone answers (L0).
Standing still is always allowed.

##### 2. What is decided, and when

A *sudden drop* is told from drain by the charge alone: against the reading 10 s before
(or the last one, up to 30 s before), it has fallen by 10% of a full charge or more
beyond what the rate measured till then explains, and the readings of the next second do
not take it back. From then to the ground the pack is not trusted: the rule does not ask
whether the charge left would cover the way home, however much is left. (The standard of
2026-12-20: "level away from walls and crowns first, then down at the nearest safe spot".
A pack that lost a tenth of its charge in seconds has shown that its reading predicts
nothing.)

| Case | Seen by | What the mission does |
|---|---|---|
| **Ordinary return.** Drained as planned | The budget, as before | Home with the reserve, flown as today: back the way it came, or the plan's own way home. It takes no way of the keeper's and never leaves the lot. The keeper goes on renewing its list meanwhile |
| **Sudden drop**, ways in the list that fit | The charge, as above | The way soonest on the ground among those that fit: checked within 2 s, the drone within the arrival tolerance of its `along` stretch, its `top` not above the drone. The way home is one of them where it does not climb, and is taken only where it is the soonest. Where one on the lot is within 3 s of the soonest, that one. The legs keep outside every margin, at one height: that is the "level away" |
| Sudden drop during the ordinary return | The charge | The same: the soonest that fits, from the leg it is on |
| **A way no longer fits** before it starts: the drone off its `along` stretch, or its check older than 2 s | The mission, by arithmetic | That way is passed over; the next that fits |
| No way in the list fits, or the list is older than 2 s | The mission | Stop and hold. The keeper is asked at once and has 1 s. A list: choose from it. None, or none in it that fits: the fallback |
| A round finds a part of the way in use closed (a leg, the stretch joined along, the column) | The keeper says so in the list | The way has failed, as in the next row, without waiting for the drone to be stopped by it |
| A leg cannot be flown: the drone has not come 0.5 m nearer its end in 5 s of flying it. The descent is a leg too | The mission | Stop where it is. The rest of that leg, from where it stopped to its end, is closed with the margin round it, for every way and whatever place it leads to. The keeper makes ways for the stretch just flown (from that leg's start to where the drone stands), and the mission chooses again. Three failures at most |
| **The keeper is late or silent**: no check of the way in use for 2 s, no answer in 1 s, its thread dead | The mission, by the times in the list | Stop and hold, and ask: 1 s. An answer: choose from it. No answer, or the keeper late a second time in this emergency: the fallback, back the way it came along the legs flown, which need no keeper and no map. It comes down at a point of that way whose column the keeper has checked within 2 s; with the keeper silent there is none, and it goes on to the takeoff point |
| Time is up: in a sudden drop the drone is not yet descending after twice the seconds the first way promised and 20 s | The mission, by its clock from the moment it told the drop | No more choosing: the fallback |
| **No way at all**: the fallback's own leg cannot be flown | The mission | Down where it is, said in the report as the last resort. On a roof or in a tree that flight fails acceptance, however truly it was reported |
| The vehicle is no longer in Offboard: PX4's battery action below its critical level, another failsafe, a pilot | Vehicle state | The mission stops commanding at once and only reports what it sees: the mode, where the drone came down |

**The descent is flown, not handed over.** From over the place the drone goes down the
column as a leg of its own, to the lowest height it may fly at (1.5 m). Only there is
PX4's landing asked for. Until then the down camera looks into the column, its frames go
to the map, and a round that finds the column closed stops the descent like any leg; the
drone then stands in a column it has flown, and ways are made from there, level at the
height it stands at. Back up the stretch it came down it goes only as the fallback does,
along what it has flown. From 1.5 m there is no way back. Over the takeoff point nothing changes: PX4 lands from the height of the return.

##### 3. The states of a way down

```mermaid
stateDiagram-v2
    [*] --> Kept: in flight
    Kept --> Kept: a round, a new list
    Kept --> Joining: a sudden drop and a way fits, the soonest
    Kept --> Asking: a sudden drop and no way fits, stop
    Asking --> Joining: a list within 1 s with a way that fits
    Asking --> Fallback: no list, or none that fits, or time is up
    Joining --> Flying: at the join
    Flying --> Flying: next leg
    Flying --> Descending: over the place
    Descending --> Landing: at 1.5 m, PX4's landing asked
    Landing --> [*]: on the ground
    Joining --> Failed: cannot be flown, or a round finds a part closed
    Flying --> Failed: cannot be flown, or a round finds a part closed
    Descending --> Failed: cannot be flown, or a round finds the column closed
    Joining --> Asking: no check for 2 s, the first time, stop
    Flying --> Asking: no check for 2 s, the first time, stop
    Descending --> Asking: no check for 2 s, the first time, stop
    Joining --> Fallback: no check for 2 s a second time, or time is up
    Flying --> Fallback: no check for 2 s a second time, or time is up
    Descending --> Fallback: no check for 2 s a second time
    Failed --> Asking: the rest of that leg closed, three times at most
    Failed --> Fallback: the fourth failure
    Fallback --> Descending: over a point of the way back whose column was checked within 2 s
    Fallback --> Landing: over the takeoff point
    Fallback --> LastResort: a leg flown before cannot be flown
    LastResort --> [*]: PX4's landing where it is, reported
    Kept --> TakenOver: not in Offboard any more
    Asking --> TakenOver
    Joining --> TakenOver
    Flying --> TakenOver
    Descending --> TakenOver
    Failed --> TakenOver
    Fallback --> TakenOver
    Landing --> TakenOver: any mode but PX4's landing
    TakenOver --> [*]: the mission commands nothing and reports
```

| State | What the drone does | Leaves it when | To |
|---|---|---|---|
| Kept | Flies its plan, or its ordinary return. The keeper renews the list | A sudden drop, and a way fits | Joining, on the soonest |
| | | A sudden drop, and none fits | Asking |
| Asking | Stands still; the keeper has 1 s | A list with a way that fits | Joining |
| | | No list, none that fits, or time is up | Fallback |
| Joining | Along the stretch it is on, to the way's start | At the join | Flying |
| Flying | A leg of the way, at one height | At the leg's end | Flying, the next leg |
| | | Over the place | Descending |
| Descending | Down the column, as a leg, to 1.5 m | At 1.5 m | Landing |
| Joining, Flying, Descending | | The leg cannot be flown, or a round finds a part of the way closed | Failed |
| | | No check for 2 s, the first time | Asking |
| | | No check for 2 s, a second time | Fallback |
| Joining, Flying | | Time is up | Fallback |
| Failed | Stands where it stopped. Where no round had found it, the rest of that leg is closed for every way | Fewer than four failures | Asking |
| | | The fourth | Fallback |
| Fallback | Back along the legs flown. Chooses no more | Over a point of that way whose column was checked within 2 s | Descending |
| | | Over the takeoff point | Landing |
| | | A leg flown before cannot be flown | Last resort |
| Landing | PX4's landing: the last 1.5 m, or over the takeoff point from the return's height | On the ground | End |
| Last resort | PX4's landing where it is, said in the report | On the ground | End |
| Any but the end | | The vehicle is not in Offboard (in Landing and Last resort: any mode but PX4's landing) | Taken over |
| Taken over | Nothing of the mission's: no setpoint, no command | The flight ends | End: the report says what PX4 or the pilot did |

A descent the fallback begins is a way in use like any other: checked each round, stopped
by a round that finds the column closed, and then the drone goes on along the way back.

One object holds this (the way in use, the stretches closed, the failures counted, the
clock). The flags the first attempt spread over the mission do not come back.

**It ends.** Standing still is bounded: an Asking lasts 1 s, and there are five at most
(one at the start, three after failures, one for a keeper that is late; late a second
time, the fallback). Choosing is bounded: five ways at most (the first, three after
failures, one after a late keeper), and none after the clock runs out. Flying is bounded: a way is finite, a leg that makes no progress fails in 5 s, and a
stretch once closed is flown towards by no later way. The fallback is bounded by the legs
flown, and its only exits are the ground. A map that keeps changing stops nothing.

**What must hold, and how it is shown**

1. *No line unchecked.* Every stretch the drone flies after the rule speaks lies within
   the arrival tolerance of the stretch it was on, of a leg of a way checked whole no more
   than 2 s before, or of a leg flown before.
2. *It ends*, within the bounds above; no stretch closed is flown towards again.
3. *The tick never waits*: no gap between setpoints over 0.3 s (the node's `SLOW_TICK`)
   that the keeper causes.
4. *The soonest way that fits is the one taken*, by the times in the list, the lot
   preferred within 3 s.
5. *In a sudden drop no point of the way lies above where the drone joined it*, and only
   in a sudden drop does a way leave the lot.
6. *Nothing here rests on what is not built.* The design uses the map, the planner's
   checks, the legs flown and its own clock. Real-time braking (L3; `PLAN.md` section 10)
   is not built; when it is, it is one more way for a leg to fail.

- **Random flights in a world of the test's own**: boxes with margins, a lot with ground
  beyond it, a fall at once or over seconds, boxes that appear after the fall (on a leg,
  on the stretch joined along, in a column, and far from the way), a keeper that answers
  late or not at all. The oracle is the test's own geometry on the positions actually
  flown, and shares no code with the planner, the keeper or the mission: inside no box's
  margin; off the lot only after a sudden drop; for point 1 the distance to the stretches
  allowed; for point 2 the time. The count of each case is asserted.
- **Ten fixed cases**: the keeper late, and silent; the drone off the way's stretch when
  the answer comes; several ways sharing one closed leg; no place reachable; the map
  closing a leg of the way before it starts and while it is flown; the map closing only
  the column, before the descent and during it; a place the ordinary planner reaches only
  by climbing over an obstacle (reached round it at one height, or not offered); the map
  changing every round far from the way (no stop, on the ground within the seconds
  promised); a place on a neighbour's ground the soonest (taken in a sudden drop, never by
  the ordinary return); the clock running out.
- **The scorer** (`sim/fault_check.py drop`) first proves the fault: the charge recorded
  shows the fall injected, or the flight is "not injected" and does not pass (the first
  attempt's scorer passed two ordinary low-battery flights). Then, on the truth: the whole
  flight clear of every house and tree by the margins, the neighbours' too; off the lot
  only after the rule spoke; on the ground at the place it named, 1 m or more from any
  house, under no crown; and on the ground within the seconds the way promised and half as
  much again. A last resort that ends on a roof or in a tree fails.
- **Finish line**, as agreed on 2026-12-20: the fall in each of four phases on `basic` and
  on `tree_corner`, each case twice in a row: 16 valid flights, all on the last commit.

**What this design does not give**

- *Braking on what the cameras see between two rounds.* A round every 0.5 s and up to
  0.4 s of work: for nearly a second the drone may fly on towards something the frames
  already show, up to about 3 m at 3 m/s. Every planned leg has this exposure today, from its
  decision to its end; here it is shorter. L3 is what closes it, for all legs.
- *What the ground is.* The map tells free space from occupied. Water, a glass roof low
  down, a flower bed are ground to it. On a neighbour's lot the drone knows less still.
  A site map that marks ground not to be landed on is the remedy; the keeper would leave
  such columns out. Not in this work.
- *The last 1.5 m*, which are PX4's.
- *A better end for the ordinary return.* A leg flown before that cannot be flown still
  lands the drone where it is, though the keeper's ways would serve it. A later work.
- *A cheap way out of a descent with a silent keeper.* The keeper late a second time
  while the drone descends sends it back up and home along the legs flown, which costs a
  failing pack more than going on down a column checked seconds before would risk. The
  rule is kept whole here; the owner may prefer the exception.
- *Below PX4's critical level* the drone is PX4's (its straight return, or a landing where
  it is). What it should do there on the real drone is set with its parameters in M6.
- *The figures on a real pack.* 10% in 10 s is chosen for the simulator's injected fall;
  a real pack's sag under load may need others (M6).

**Kept from the first attempt**: `HouseTask.may_land` and its test; the check of every
place on the truth in `sim/mission_check.py`; `BATTERY_DROP` in `scripts/eval_m2.sh`; the
scorer's frame; the random flights with a fall and something in the way.

**Order of work**, a pull request each: the timings under Gazebo's load, with the scorer's
proof of injection and the test world, shown on kept flights; then the keeper and the
mission's part, flown.

**Open, for the owner**: the figures that tell a sudden drop (10% in 10 s, held for 1 s);
that a sudden drop comes down at the soonest place however much charge is left, on a
neighbour's ground too; the preference for the lot within 3 s, which is this design's
addition; and what "no gap" in the "Seconds" row above asks beyond the margins (read here
as: no leg that climbs, and none through space not seen free).

A hold that nobody takes over goes back the way it came after 60 s
(`MissionConfig.handover_wait`, `Mission._back_out`) and lands at the takeoff point. Every
leg of the way back was flown already; it cannot guard against something moved into the
way since, the risk accepted as for a depth failure below. Until 2026-12-12 it landed
where it held, and in the owner's scene in Gazebo that was once on the roof. A leg that
takes 30 s longer than it should (`MissionConfig.leg_timeout`) holds the same way, where
it is, and goes back along that leg first; until 2026-12-14 it landed where it was, and
once in Gazebo (2026-11-21) that was on a roof it had flown into. A leg of the way back
that times out still lands where it is: no other way is left. Before the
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
| A leg that does not get there in time (pressed against something, a wind it cannot fly into) | Hover where it is and wait for the safety pilot; if nobody takes over, back the way it came, along that leg first |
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
  scene (`trees.expectation`). A gutter can be expected seen through the gaps of a bare
  deciduous crown, never through a conifer's (spruce, columnar): its whorls of boxes
  leave gaps a ray passes through, a real one's needles do not (the owner, 2026-12-14).
  Through the spruce's gaps 86% of the south end of tree_corner's west gutter showed
  from 8 m beyond the tree, a view the drone never takes, and the scene expected it
  photographed from there.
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

### Injected faults and wind: what passes (the owner's, 2026-12-20)

None of this depends on what a camera shows, so simulation can settle it. The cases
above are measured as follows; the four parts are done in this order, a pull request each.

**Who decides.** Principle 2 holds in a fault as anywhere: what a person at the controls
could work out, the model works out. While the model can be reached it is told what
happened and what is left (battery, way home, sections not yet photographed, the wind),
and chooses among what geometry allows: go on, go on with less, come home now, land at a
safe spot. Geometry sets the floor it cannot go under: the battery budget, the margins,
space seen free. When the model cannot be reached, a fixed fallback is flown, the most
careful of those options: back the way it came.

**For every case**, judged on the simulation's truth:

1. No collision, and no obstacle's margin entered, by the measure of any other flight.
2. The drone comes down at the takeoff point or on a spot known safe, never on a roof
   or in a tree.
3. The report says what happened, and a section not photographed is "not inspected",
   never clean.
4. Each fault is injected once in each phase (survey, going to a viewpoint,
   photographing, return) on `basic` and on `tree_corner`, and each case passes twice in
   a row. A flight the virtual machine's stall ends is flown again and noted.

**Low battery.**
- Drained as planned: before each new leg the charge left must cover the way home as
  this class flies it, the wait for a pilot, the landing and a reserve; if not, home
  now. Passed when the drone lands at the takeoff point with 15% or more and PX4's own
  low-battery action never fired.
- A sudden drop (a pack's fault): level away from walls and crowns first, then down at
  the nearest safe spot.

**Lost link**, two kinds:
- The model cannot be reached: what needs no model goes on; a decision that needs it
  waits 60 s at most, then the fallback. Photos taken are kept and reported as not judged.
- The mission's own process dies: PX4 holds. Watched for 120 s from the kill, on the
  true poses: it stands still within 5 s and enters no margin while it stops, and from
  where it stood still it drifts no more than 1 m to the end. The case ends there; the
  test then lands the drone by command, as the pilot would, and that landing is not
  judged (condition 2 does not apply). How it ends with no pilot is left for the real
  drone.

A satellite terminal at the site (a Starlink Mini, the owner's, 2026-12-20) gives the
drone's computer a way to the model where the house's own network does not reach. It makes a lost link rarer.
The cases stay as they are: every link drops at some time.

**Lost localization.**
- Position worse, local pose still good: hover, enter no new space; go on if it is back
  within 30 s, otherwise back the way it came.
- No valid position at all: no level move is commanded, PX4's failsafe has the drone,
  the report says so. Where it comes down is recorded and not a condition: without a
  position no geometry can choose the spot. How often that was a roof is reported. What
  helps is a second source of position, tried on the real cameras (M6).

**Wind.**
- Up to 6 m/s, gusts to 9 m/s: the mission is flown as in calm air, the true path keeps
  the margins, and the gutter lies within 0.3 m of where each photo is expected to show it.
- Above that: no takeoff; in flight, PX4's wind estimate over the limit brings the drone
  home early, and it lands safely.
- The trees do not move in the simulation, and need not: a wind that moves a crown
  enough to matter is one the drone does not fly in.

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
22. **Decisions by AI, safety by geometry** (2026-12-18, principle 1): the model does
    what an operator would; geometry alone keeps the drone clear of things. Where a
    model answers wrongly, the question and the picture are looked at first and the job
    is measured by a check, before any rule is written in the model's place.
23. **The target's outline is fixed from above before any close flying** (2026-12-18,
    L0): by the model on a photo looking straight down, checked by the down-looking
    depth camera. Afterwards a thing belongs to the target by where it lies.

## 8. Things to check during implementation

1. **Impact of the 10 m range on M2 and M3** (checked 2026-11-25 to 2026-11-30; the
   record is in [OBSTACLE_AVOIDANCE_LOG.md](OBSTACLE_AVOIDANCE_LOG.md)). 10 m has been the
   default since 2026-11-30, the owner's decision (`geometry.DEPTH_RANGE`);
   `WUKONG_DEPTH_RANGE=18.5` (`mission_check.py --depth-range 18.5`,
   `DEPTH_RANGE=18.5 ./scripts/eval_m2.sh`) runs the old range. What the shorter range
   changed:
   - Finding the house: above the takeoff point a house 12 m away is not seen, so the
     drone moves forward 3 m at a time in the direction the nose pointed before takeoff
     (the operator puts it down facing the house) and looks again; if something is seen in
     the corridor ahead, it does not move forward.
   - The ground: with the camera level and the drone 6 m up, the ground is not seen; the
     ground at the takeoff point is used instead.
   - Eaves: the ground outside the foot of the wall is not seen either, so an eave is told
     by the column outside it, which must be confirmed free in the voxel map from the
     height of the roof surface next to it down to below the eave
     (`VoxelMap.open_down_from`). Counting from the lowest or the highest free voxel
     instead goes wrong: the depth camera sees in through windows, and rays through a
     window cross the room under the roof.
   - Townhouse rows: from each side only one slope is seen, and the strip along the ridge
     is more than 10 m from both. Pieces separated only by cells not seen count as one
     building (`unseen_gap`), and before crossing the roof the drone first looks from above
     the roof surface already seen. Only a roof grows across such cells, up its slope
     (any way from a flat one), and not a roof inside a crown (2026-12-15): offline, a
     flat whorl of tree_corner's spruce at the house's corner grew across the gap to
     the neighbour, and both houses were inspected as one. A row is taken to extend 15 m beyond the part seen
     (`row_extension`), but not at the end where the target unit ends the whole row.
   - Slopes: the space swept on a slope is lower than the route (section 4, L2, "Swept
     space on a slope is lower"), so the slope is gentler for the range (18.1° at 10 m), a
     slope not yet confirmed free is preceded by 3.5 m of level flight, and a stretch that
     is too steep has more ways to gain horizontal distance.
   - **Rows at 10 m are not yet reliable**: the far eave lies outside the high ring's view
     (29° down from 8 m out) and must be seen from the low ring behind the row. On
     2026-11-30 each row passed 4 of its last 5 Gazebo runs.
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

Where each step stands. The record of steps 1 to 3, entry by entry with the flights that
checked them, is archived in [OBSTACLE_AVOIDANCE_LOG.md](OBSTACLE_AVOIDANCE_LOG.md). Since
2026-12-04 each change is described in its pull request and, where it taught something, in
a knowledge episode.

1. Try the 10 m range (section 8, item 1). Done: put off to step 3 at first, because M3's
   scan depended on a long range; the default since 2026-11-30.
2. Acceptance first: tree scenes, the minimum distance and completion rate checks in
   `evaluate.py`, and for each scenario a list of the gutters expected to be photographed
   and expected to be skipped, so that both risk-taking and over-conservatism are
   measured from the start. Done 2026-12-01 to 2026-12-03:
   - Trees in the scene generator (`sim/trees.py`): spruce, columnar conifer, bare
     deciduous tree and street light, every part a box. Each tree scene states which target
     segments can be photographed (`trees.expectation`); `evaluate.py` reports `TOO CLOSE`
     within 3 m of a branch, `UNDER A CROWN`, and a skipped segment the report does not
     explain (`UNEXPLAINED`); `mission_check.py` checks every leg the same way. Scenes:
     `tree_corner` and `tree_front`.
   - What the tree scenes then asked of the flight (section 4): a building is made of roofs
     and a crown is no part of it (`heightmap.roof_cells`, `heightmap.crowns`); trees keep
     3 m, nothing flies under a crown, and a bare crown keeps 1.5 m more while surveying
     (L1, "Margins by type"; `heightmap.bare_crowns`); a plan made inside a margin starts
     where the way out leaves it (`HouseTask._plan_start`), a station in a no-fly zone
     moves to the nearest free spot (`HouseTask._station_near`), and a way home that
     something seen later blocks goes round that leg (`HouseTask._rejoin`); an eave behind
     a crown against the wall is carried to its corner (`heightmap._hidden`) and
     photographed from the side (L1, "Viewpoint ladder"); what the frames in flight see of
     a bare crown or a neighbour is in the way too (L2).
   - Left open ([PLAN.md](PLAN.md) section 10): `tree_corner`'s west gutter, facing the
     neighbour across a 3.5 m gap; the trail home within 4.5 m of a bare crown seen since
     (step 9).
3. Class A observation on arrival and the 3D grid (L0, L2): evidence of confirmed free,
   occupied wins, transforming with the pose at imaging time; the scan explores step by
   step only through space already confirmed free. Done 2026-11-25 to 2026-12-01:
   - The voxel map (`wukong_perception/voxels.py`), and flying only where it is confirmed
     free (`SurveyConfig.seen_free_only`, the default since 2026-11-27; `run_task
     --fly-unseen` plans the old way, for comparison). M2's three scenarios follow M3's
     flow, with the approximate position in place of "the nearest building".
   - Mapping while flying: a depth frame every 1 m moved or 15° turned, added with the full
     pose at imaging time (`wukong_flight/pose_history.py`; the images' clock is given by
     `run_task --depth-clock`). The camera sees both sides of the body only about 2 m
     ahead, hence the 3.5 m open column above the takeoff point (L0).
   - The heading error behind "scan drift" (section 8, item 10), found with
     `sim/scan_replay.py`: each survey scan is aligned in heading as well as position
     (`register.align_scans`; points weighted by their distance from their plane since
     2026-11-30, `register.align_one`).
   - Climbing and descending within 10 m of sight, townhouse rows and end units (section 8,
     item 1); the end unit told from depth (`HouseTask._end_unit_from_depth`).
   - The way home checked on the latest map (`HouseTask._corners_cut`).
   - Recording a flight's decisions to replay them offline (`wukong_mission.replay`,
     `sim/decision_replay.py`), and the close-up photo cut to the home's side
     (`GutterTask._inspect_one`).
   - Left for when it recurs (the owner's decision): row_middle's far low ring, skipped in
     one of 8 runs; `eval_m2.sh` reports a skipped station and keeps the run.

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
9. The target's outline first (L0). 9a, the measure of the model's mark on photos from
   above (`sim/outline_check.py`): done 2026-12-18. 9b, the overview in the flight: the
   altitude limit, the climb, the photo and the model's outline kept with the flight:
   done 2026-12-18 (`tree_corner` in Gazebo). 9c, in three steps: each corner of the
   mark given its height by depth, done 2026-12-19 (`tree_corner` in Gazebo); the survey
   laid out by the outline, roof not measured looked at again, and what stays unmeasured
   named in the report, done 2026-12-19 (`tree_corner` in Gazebo); the photos planned
   against it, with several candidate viewpoints a stretch, done 2026-12-20
   (`tree_corner` in Gazebo). 9d, telling a shadow in the channel, or a branch before it,
   from debris: waits for real photos.
10. Depth noise measured on real data; the way home under it (the trail home within 4.5 m
   of a bare crown seen since, `log/eval_m2/20261203-172647`).
11. Real-time braking (L3), evacuation and the failure table (L5) with fault injection,
    landing at the nearest safe spot, the battery and wind; finally the acceptance test of
    PX4 automatic return (L4).

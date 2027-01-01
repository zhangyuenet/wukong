# Wukong Project Plan

This plan says what Wukong is for, how it got where it is, where it stands, what comes
next, and what is still hard. It changes when one of those does, not with every change:
each change is described in its pull request (its goal, and whether it was met), and
what it taught in a knowledge episode (`knowledge/episodes/`). The entry-by-entry log
this document kept until 2026-12-12 is archived, unchanged, in [PLAN_LOG.md](PLAN_LOG.md).

## 1. Goals

**Long-term goal**: an autonomous drone work platform that takes tasks in natural
language. The same software can adapt to different scenarios in daily life and work.

**First scenario**: inspect the eave gutters of a house. The user says one sentence. The
drone takes off, finds the house, inspects the eaves section by section, decides where
cleaning is needed, gives the photos to the user, then returns home and lands.

**House inspection goal**: the gutter is only the first use case. Anything the user asks
to check that the eye can make out from outside the house should be checkable: the
chimney on the roof, the windows on the walls, the front door, the deck that connects the
front and back doors, the steps, and so on. See M5, which comes after M7.

**Personal goal**: use this scenario as the driver to build up the basic capabilities of
robot software systematically, including perception, localization, planning, safety, and
the division of work between the onboard real-time system and large models.

**Reusable knowledge** (from 2026-11-30): the project's product is not only code for one
drone and one task, but also the experience gained, written so that other robot projects
can reuse it. Robots need accumulated skills on the chain from vision to recognition to
action, much as people do; telling at a glance which part of a wall belongs to which
townhouse is such a skill. Each development problem worth learning from becomes an
**episode**. What stays true once its special conditions are removed is distilled into a
**skill**: a document AI agents can read, with evaluation cases and a stated level of
evidence. For example, a lawn robot that must find townhouse boundaries should be able to
start from ours. This runs alongside the milestones and does not hold them up; how many
skills come out of it is secondary. The knowledge base is in `knowledge/`; the rules are
in [KNOWLEDGE.md](KNOWLEDGE.md).

**Zero intervention** (2026-12-04; the owner's goal, not open to trade-offs): the project
asks how far frontier models can be trusted in a physical closed loop, so the task must
run with no human intervention, although industry practice still has an operator mark
the house and its extent. Before takeoff a person may give the instruction (an address
included), answer the system's questions, put the drone down at a chosen spot, and confirm
that the column above it is clear (the planned cameras look forward and down, not up). From
takeoff to landing, unless a change in the surroundings or something people do causes an
accident, the drone carries out the whole task with no intervention: no question to a
person, no stick input, no trajectory or map collected by hand. Each run ends in one of
four outcomes:

| Outcome | Example | Counts as |
|---|---|---|
| Completed | Every section inspected, or reported with the reason; landed at home | Success |
| Safe abort, outside cause | Wind, a storm, a battery fault, a person under the drone: it returned early or landed at the nearest safe spot | Not held against autonomy; recorded |
| Safe abort, inside cause | The planner found no way on and the drone landed early | An autonomy failure, to fix; the behaviour itself was right |
| Unsafe | Inside a margin, landed on a roof or in a tree, a takeover to avoid danger | The worst |

Scoring never limits safety: the drone may always abort, and the safety pilot, whom the
law requires, may take over at any time without hesitating. Whether an outside cause
excuses a run is decided afterwards, from the log; in simulation the scene does not change
and nothing is excused. Each run records the questions asked before takeoff, the
interventions in flight, the safety takeovers, the outcome, and the model and prompt
versions, so that the share of runs completed with no intervention can be followed across
model versions.

## 2. Scope

What the first scenario does:

- Turn a natural-language instruction into task steps
- Visual recognition of the house, the eaves and the gutters
- Autonomous flight and photography along the eaves
- Image-based judgement of gutter condition, and reporting the result
- Automatic return home and landing, and safe handling of abnormal situations

What the first scenario does not do:

- Reliable full autonomy on any unfamiliar house (the real drone first flies the owner's
  house, with priors from open data and from its own earlier flights; no trajectory is
  collected by hand)
- Close-range flight near obstacles: the drone stays above and just outside the eaves and
  photographs the gutter from above with a gimbal camera (from 2026-12-04; before, a
  fixed level camera 4.5–8 m out)
- Any action that touches or manipulates objects
- Flight beyond visual line of sight

## 3. Design principles

1. **Simulation first**: every feature runs in simulation first, before the real drone is
   considered.
2. **Decisions by AI, safety by geometry** (the wording of 2026-12-18; until then
   "safety from geometry, not from recognition"). The two halves hold together.
   - *Decisions by AI.* What the operator of an inspection drone decides, the model
     decides, before takeoff and in flight: which building is the target and where its
     outline runs, what a thing seen is, where to look again, which viewpoint to take,
     when a section is given up as not inspected. The project is built on the belief
     that models keep getting better at this. Where a model is not good enough today,
     the answer is a better question, a better picture, or a measured check that the next
     model is put through, not a hand-written rule in the model's place.
   - *Safety by geometry.* What keeps the drone from hitting anything is measurement
     alone: depth, margins, space seen free, the plan check. A model's answer may add an
     obstacle, widen a margin, or choose among options that geometry has found safe. It
     never makes space free and never narrows a margin, and obstacle avoidance works
     when the network is down.
3. **Large models never block**: language understanding and image judgement do not enter
   any real-time loop. When the cloud slows down or is unreachable, the drone hovers or
   returns home. A satellite terminal at the site (a Starlink Mini, 2026-12-20) makes
   that rarer, at the owner's house and away from it; it does not make it impossible.
4. **Close the loop first, then make it stronger**: first connect the whole chain with the
   simplest implementation, then replace each link with a better implementation, one at a
   time.
5. **Privacy by default**: real coordinates, flight logs, images and keys do not go into
   the repository.
6. **A prior only adds caution** (2026-12-04): map data fetched before takeoff, the
   drone's earlier flights and a model's labels may add an obstacle, widen a margin or
   choose a strategy. None of them can make space free, and a margin is narrowed only
   where measured geometry agrees. On site, what the drone measures wins.
7. **Check simulated assumptions on real data** (2026-12-04): what decides success in
   the real world (valid depth on leaves, twigs, sky and snow, the error at range, the
   position near houses) is measured with real sensors before more is built on the
   simulation's ideal sensors (M6).

## 4. System architecture

```
One sentence from the user (an address may be included)
     │
     ▼
Site prior (open data, before takeoff)   footprints, heights of roofs, trees and neighbours, weather: hints, strategy, go or no-go
     │
     ▼
Task planning (large model, cloud)       breaks the instruction into a sequence of skill calls
     │
     ▼
Task management (ROS 2, onboard)         state machine, progress, battery, handling of abnormal events
     │
     ├── Perception (ROS 2, onboard)     house and eave recognition, depth ranging, visual localization
     ├── Planning (ROS 2, onboard)       route along the eaves, obstacle avoidance
     └── Image judgement (large model)   does each gutter section need cleaning (asynchronous, does not block flight)
     │
     ▼
Flight control (PX4)                     position and attitude control, failsafe, return home
```

Time scales of the layers:

| Layer | Rate | Where |
|---|---|---|
| Attitude and motor control | several hundred Hz and above | PX4 flight controller |
| Obstacle avoidance, localization, eave tracking | 10–50 Hz | Onboard computer |
| Semantic decisions | about 1 Hz or lower | Onboard or cloud |
| Instruction parsing, photo judgement | One-off or asynchronous | Cloud |

## 5. Technology choices

| Item | Choice | Notes |
|---|---|---|
| Flight controller | PX4 | Tightest integration with ROS 2, BSD license |
| Middleware | ROS 2 | Version chosen in M0, following the recommendation in the PX4 documentation |
| Simulation | Gazebo | Uses the X500 quadrotor model that comes with PX4 |
| Development environment | Ubuntu (ARM64 virtual machine) | Runs in VMware Fusion on an Apple Silicon Mac; the same ARM64 architecture as the later onboard computer |
| License | Apache-2.0 | Compatible with ROS 2 (Apache-2.0) and PX4 (BSD-3), includes a patent grant clause |
| Large model | Cloud API | Use an existing vision-language model first; evaluate small onboard models later |
| Real drone (from M6) | Holybro X500 v2 + onboard computer + two stereo depth cameras (forward and down) + a photo camera on a tilt gimbal | Sensor class A+D ([OBSTACLE_AVOIDANCE.md](OBSTACLE_AVOIDANCE.md) section 3), no lidar for now (2026-12-04); exact models decided in M6 |
| Site data | Open data only: Ontario's airborne lidar, Statistics Canada's building footprints, OpenStreetMap | Google Maps Platform content is not used (section 14) |

## 6. How the project got here

- **2026-11-17 to 11-24, M0 to M3.** In eight days the simulated drone went from taking
  off on command to inspecting a whole house from one sentence: first a simple house
  (M2), then two storeys, garages, porches and townhouse rows, where only the target
  unit is inspected and its boundaries are read from a photo (M3). Each run is scored
  against the scene's ground truth and the vehicle's true pose (`sim/evaluate.py`).
- **From 2026-11-25, M4 with one level camera (sensor class A).** Finding the house
  beyond the depth range; a voxel map from the frames taken in flight; flying only
  through space seen free; scans lined up by heading; a 10 m depth range; scenes with
  trees and the margins round them (3 m, 4.5 m for a bare crown); every flight's
  decisions recorded and replayable offline (`sim/decision_replay.py`).
- **2026-12-04, an external review of the direction.** The owner's decisions are under
  M4 below: rules that tell what a thing is are frozen; debris lies below the gutter's
  lip and is photographed from above with a gimbal camera; a forward and a down-looking
  depth camera (class A+D); a site prior from open data; the owner's own house as the
  target; zero intervention defined (section 1).
- **2026-12-04 to 12-08, M4 steps 2 to 5** on public scenes: debris below the lip,
  the gimbal and the down camera, photos and surveys from above the roof, the site
  prior.
- **From 2026-12-08, step 6: the owner's house.** The town's open lidar is read into a
  site prior, and the house is a private scene. Most work since has been on what that
  house makes hard: taking off from a driveway between two crowns, close neighbours,
  short gutters in corners, a canopy under a gable end, and holds.
- **2026-12-10**, a switchable AI engine; **2026-12-12**, one goal per pull request,
  stated first, with whether it was met at the end.

What each change found and fixed is in its pull request and its knowledge episode; up to
2026-12-12 also in [PLAN_LOG.md](PLAN_LOG.md).

## 7. Milestones

Each stage has completion criteria; the next starts when they are met.

| Milestone | State |
|---|---|
| M0 Development environment | Done |
| M1 One sentence to a report, with no intervention (simulation) | Done 2026-11-20 |
| M2 The gutters of a simple house (simulation) | Done 2026-11-20 |
| M3 Complex houses (simulation) | Done 2026-11-24 |
| M4 Perception and safety (simulation) | In progress since 2026-11-25; due 2027-03-31 |
| M6 Real drone preparation | Not started; due 2027-06-30; its real depth data starts before M4 ends |
| M7 Real drone scenario (known house) | Not started; due 2027-08-31 |
| M5 General inspection (simulation) | Not started; after M7 (2026-12-14) |
| M8 Extensions | Not started; starts by 2027-11-30 |

The dates are the owner's (section 13). Since 2026-12-14 M5 comes after M7: a real flight
raises many problems of its own, so the gutter task is taken from simulation to real
flights on the owner's house first, and other targets follow with what that teaches. The
milestones keep their numbers.

### M0 to M3 (done)

- **M0**: PX4 SITL, Gazebo and ROS 2 connected; a ROS 2 node flies the simulated drone
  ([DEV_SETUP.md](DEV_SETUP.md), [CONVENTIONS.md](CONVENTIONS.md)). Criteria: one command
  starts the simulation, one node takes off and lands.
- **M1**: a sentence becomes a sequence of skill calls checked before flight (take off,
  fly to a point, hover, photograph, return, land); photos are judged by a
  vision-language model and a report is written. Criteria: from one sentence to landing
  with no intervention, with a judgement.
- **M2**: scenes generated from a scenario file (house, gutter states, ground truth,
  rough map; `sim/scenario.py`); the house and its eaves found in depth scans; each
  section photographed and judged on its own. Criteria: for different houses and gutter
  states, the report matches the setup (`scripts/eval_m2.sh`).
- **M3**: two-storey houses with garages and porches, and townhouse rows
  (`sim/buildings.py`); the house nearest the takeoff point; roofs and eaves at several
  heights from a height map; surveying station by station, unseen parts of the building
  kept out of; for a row, Claude reads the house type and the unit's boundaries from a
  photo with a ruler drawn on it, and close-ups check the boundary again. Criteria: on
  the single-storey, two-storey, middle-unit and end-unit scenes, only the target is
  inspected, none of its sections is missed, the report matches. Met on 2026-11-24 in
  one evaluation of six scenes (`log/eval_m2/20261124-115831`).

### M4 Perception and safety (simulation)

The obstacle-avoidance design is in [OBSTACLE_AVOIDANCE.md](OBSTACLE_AVOIDANCE.md).

- Obstacle avoidance with depth cameras: observe the site on arrival and derive the
  site map and the way out from it; choose the avoidance and return strategy by the
  sensor class (first class A, the fixed forward camera, then class A+D, which also
  looks down); trees, and the viewpoint ladder; a 10 m depth range
- Abnormal events: low battery, lost cloud connection, lost localization, an obstacle
  that cannot be flown round
- Wind and sensor noise in the simulation
- Lighting in the simulation (2026-12-14): what a camera sees, and so what the model can
  judge, depends on the light more than on anything else. The sun high and low, from
  each side, behind the gutter (backlight), the house's and the trees' shade falling on
  it, overcast; the photos, and the model's judgement of them, under each
- Visual localization moved to M6 on 2026-12-14, to be tried on the real cameras' own
  odometry

**Completion criteria**: each abnormal event above is injected in simulation, and in
every case the drone hovers safely or returns home. In the tree scenes it does not
collide, enters no obstacle's margin, and photographs every gutter it is expected to be
able to photograph; refusing to go anywhere does not pass
([OBSTACLE_AVOIDANCE.md](OBSTACLE_AVOIDANCE.md) section 5, which since 2026-12-20 gives
what passes for each fault and for wind in figures). In a fault too the model decides,
while it can be reached, among what geometry allows; the fixed fallback is for when it
cannot. Under each simulated light
the report stays right: a section the light keeps the model from judging is reported as
not inspected, with the reason, never as clean.

**How right the judging must be in simulation** (the owner's, 2026-12-20): no section with
debris missed, and at most one in ten of the sections of a flight clean but said to need
cleaning. `sim/evaluate.py` passes a flight by this. How the flight was planned and flown
gets no such room. Better than this is not worked on in simulation; real photos decide
what is worth doing.

**The direction of 2026-12-04** (after an external review; the decisions are the
owner's):

- **Rules that tell what a thing is are frozen.** No more hand-written rules such as a
  bare crown told by its share of filled cells, a roof by its plane fit, or a crown
  standing for a building's hidden edge. They describe Gazebo's box trees and
  noise-free depth; a real stereo camera's error at 8 m (up to about 0.5 m by one
  maker's figures) is several times their thresholds. Telling a roof from a tree goes
  to models later, under principle 6. The safety geometry (margins, flying only through
  space seen free, the plan check, the ways out and home) stays and keeps being fixed.
- **The problem was defined to fit the camera.** The fixed level camera sees a gutter at
  most 16° from above: its outer face and what stands above the lip. Real gutters are
  cleaned for wet leaves, silt and water lying below it. Over the simulated lip (0.13 m
  above a bottom 0.16 m wide) the bottom shows from about 40° above for the strip along
  the house, about 58° for half of it, and nearly straight down for most of it. So
  debris may now lie below the lip, and the photo camera is on a tilt gimbal, shooting
  from above as level 0 of the viewpoint ladder
  ([OBSTACLE_AVOIDANCE.md](OBSTACLE_AVOIDANCE.md), L1).
- **Sensors, class A+D**: a forward and a down-looking stereo depth camera, no lidar for
  now, and the photo camera on its gimbal. It sees below but not above, so it returns
  the way it came, as class A; an up-looking camera would make it class B. Class A stays
  as the degraded mode.
- **The owner's house is the target**: close neighbours on both long sides, the steep
  roof sloping down towards them, so the two longest gutters face gaps no drone fits
  in; tall woods behind the back yards, where a survey ring would be; a small pavilion
  with its own gutters. The survey and the photos are made mostly from above the roof.
- **A site prior from open data** (principle 6): footprints, the heights of roofs, trees
  and neighbours, and the weather, fetched for the address before takeoff, to choose
  the strategy and seed the survey. Ontario's open airborne lidar covers the owner's
  town twice: April 2023, before the leaves, about 30 points per square metre with its
  buildings classified; and March 2018, leaves off, about 17. Google Maps Platform
  content is not used (section 14).
- **Seasons**: snow on roofs and ground, bare trees, a pool cover seen from above. A
  prior, even the drone's last flight, can be wrong for the season; on smooth snow
  stereo depth may find nothing; with the gutters under snow, the right decision before
  takeoff is not to inspect them.
- **Landing**: an abort lands at the nearest spot known to be safe (the takeoff point,
  or open ground seen free from above), not straight down wherever the drone is.
  Planned routes stay over the owner's lot; only in an emergency may the drone cross a
  neighbour's lot or land in a neighbour's yard, which the owner agrees with the
  neighbours before the real flights (section 11). Since 2026-12-12 a hold that nobody
  takes over goes back the way it came and lands at the takeoff point.

**The direction of 2026-12-18** (the owner's, after the research in
[references](references/README.md)):

- **The target's outline comes first.** Every system the research found fixes which
  building is the target, and where its edge runs, before it flies close, and has an
  operator do it on a picture from above. Wukong did it the other way round: it grew the
  house's outline from depth scans while already flying beside it, 10 m at a time, and
  most of `tree_corner`'s failures follow from an outline that was never known to be
  whole (section 10). From now on the first thing after takeoff is a climb to where the
  whole house fits the photo camera's lens, and a closed outline of the target before
  any close flying.
- **The model is the operator** (principle 2). It marks the target on that picture;
  the depth cameras check the mark and give it its heights; where the two disagree, or
  the model says it is unsure, the drone looks again from somewhere the model chooses
  among the places geometry allows. After that, whether a thing seen belongs to the
  target is a question of where it lies, inside the outline or outside, not of what it
  looks like.
- **Measured before it is relied on.** `sim/outline_check.py` puts a model through this
  on every public scene, and is run again for each new model. The first measure is in
  section 8.

**Steps** (in this order):

1. This direction. Done 2026-12-04.
2. Debris below the lip, and the baseline of the code then: level photos found none of
   the 9 sections with debris below the lip. Done 2026-12-04.
3. The gimbal photo camera and the down-looking depth camera in Gazebo
   (`sim/vehicle.py`, `x500_wukong`). Done 2026-12-04.
4. 4a, photos from above, with sections whose bottom is not in view reported as partly
   inspected; 4b, surveying from above the roof, on a scene with close neighbours on
   both long sides and woods behind (`close_neighbours`). Done 2026-12-05.
5. The site prior's interface, with priors made from the scene with errors (offset,
   trees grown, a structure missing, snow). Done 2026-12-06.
6. Reading the lidar point clouds (done 2026-12-08), and a private scene of the owner's
   house, never committed: flown since 2026-12-08, not yet complete (section 8).
7. The target's outline first (the direction of 2026-12-18). 7a, the measure of a model
   marking the target on a photo from above: done 2026-12-18. 7b, the overview as the
   flight's first step, the climb, the photo and the model's outline kept with the
   flight: done 2026-12-18. 7c, in three steps: the outline's corners given their
   heights by depth, done 2026-12-19; the survey laid out by the outline, done
   2026-12-19; the photos planned against it, done 2026-12-20
   ([OBSTACLE_AVOIDANCE.md](OBSTACLE_AVOIDANCE.md), L0). 7d, telling what is not debris
   from debris: a tree's shadow in the channel, and a branch before it (section 10). It
   waits for the owner's real photos (decided 2026-12-20): how the model judges simulated
   ones is good enough, and real ones may well not have the problem.

8. The injected faults of the battery: a low one, done 2026-12-21, and a sudden drop of its
   charge, done 2026-12-25 ([design](designs/sudden-battery-drop.md)).

Then, not started, in the order of section 13's dates: the other injected faults (lost
link, lost localization) and wind; lighting; depth noise measured on real data and
the way home under it. Safe landing spots, real-time braking (L3), and the places where
a model's judgement can be swapped in (with the records of section 1) are needed before
M7's flights; what of them does not fit before 2027-03-31 moves to M6. Class B (an
up-looking camera) is not planned before M7.

### M6 Real drone preparation

- Real depth data first (before buying the drone; a candidate camera by 2027-01-31, so
  that M4 measures its depth noise): one or two candidate stereo cameras, carried by
  hand around the owner's house. Measure the valid range and the missing pixels on
  leaves, twigs, sky, white walls and snow, the plane-fit error at 8–10 m, and whether a
  pixel with no return can count as free; replay the perception code on it. Poses come
  from the camera's own visual-inertial odometry, which is also the first test of the
  localization the real drone needs. The data stays in `private/`
- A flight backend interface (by 2027-02-28): taking off, going to a point, hovering,
  photographing and returning home behind one interface, PX4 its first implementation.
  `px4_link.py` already keeps PX4's topics in one place
- The pilot certificates, and the drone registered: the basic one for the first
  flights, the advanced one before M7, for flights close to the neighbours (section 12)
- Choose and buy the hardware (class A+D, section 5), and assemble it: the frame kit,
  RC, batteries and charger first (by 2027-01-31); the depth camera and the onboard
  computer chosen by 2027-03-15 (section 11); the second batch on the bench by
  2027-05-31
- Bench tests: communication between the flight controller and the onboard computer,
  camera, RC takeover
- Visual localization (moved from M4): the cameras' own visual-inertial odometry, to
  depend less on GPS near the house
- Manual test flights (from 2027-04), then the simplest autonomous takeoff and landing

**Completion criteria**: the real drone can reliably complete autonomous takeoff, hover and
return home in an open field, and RC takeover is reliable.

### M7 Real drone scenario (known house)

- The agent fetches the site prior from open data by itself; nobody collects a trajectory
  or a map by hand (section 1). Until 2026-12-04 this read "collect the eave trajectory
  of a known house in advance"
- Fly autonomously, photograph from above, judge and report
- A safety pilot is present, as the law requires, and may take over at any time; every
  takeover is recorded
- Record the differences between simulation and the real drone, and go back to improve the
  simulation

**Completion criteria**: in good weather, complete the full task on the owner's house
five times in a row with no intervention (section 1), with the results of all five and
an uncut video of one.

### M5 General inspection (simulation)

After M7 since 2026-12-14 (section 7).

M2 and M3 can only inspect gutters. The large model only reads the instruction and judges
the photos; the "where to photograph" in between relies entirely on a geometry program
that finds eaves in the height map. An eave is a geometric edge on the house outline, and
the depth camera can find it directly. Things like windows, doors, steps and cracks in a
chimney cannot be found geometrically, or it is not even known what to look for. M5 hands
"what to look for, and where" to the large model and the photos, and leaves "how to fly
there safely and photograph it" to the program:

```
instruction → understand the inspection target → scan the house (already in M3) → sample photos → large model points out targets in the photos
     → combine several photos into a 3D position range → plan close-up viewpoints and route (safety check) → close-up → judge → report
```

1. **Understand the inspection target**: Claude turns the instruction into an inspection
   brief: the thing to find, the question to answer (for example "is the window glass
   broken"), roughly which part of the house it is on (the roof, the wall of a given
   storey, attached structures near the ground), its size, how it needs to be viewed (from
   above, head-on, at an angle), and whether it can be seen from outside. Tasks inside the
   house, under the house, or that need contact are always refused.
2. **Sample photos**: on the M3 scan result, plan a set of coverage photos for the part of
   the house where the inspection target is: the roof from high up, the walls head-on
   storey by storey, structures near the ground from obliquely above. The aim is to see
   every possible location with as few photos as possible.
3. **Point out targets in the photos**: Claude marks a box or a point for the target on
   each photo, with a number and a short description. A grid or scale can be overlaid on
   the photo (the same way M3 judges unit boundaries) to make the readings more precise.
   Gemini's model for robots (`gemini-robotics-er-2-preview`) is made for pointing and
   boxing; it is a candidate here, measured with the same kind of cases as the engines
   (2026-12-10: fast, but not yet right enough on Wukong's other questions).
4. **Combine into a 3D position**: project the pixels inside the box along the line of
   sight onto the depth point cloud, or onto the wall or roof surface, to get a 3D
   position. The same target in several photos is merged into one, with a position range
   and a confidence. For surfaces whose depth is not measured well, such as glass, use the
   wall plane fitted in M3 instead.
5. **Close-up viewpoints and route**: from the orientation and size of the surface the
   target is on, compute the shooting direction and distance (so that the target is large
   enough in the photo), reusing the M3 viewpoint search, the A* route and `check_plan`.
   The large model only proposes targets; viewpoints and routes are computed by the
   program and pass the safety check, the same principle as in the earlier stages.
6. **Judge and report**: one close-up photo per target, answering the question in the
   inspection brief. The report gives each target's position (which wall, which storey),
   the conclusion and the photo. Targets that cannot be seen clearly or cannot be
   photographed safely are reported with the reason.

Gutter inspection stays as a "known geometry" special case: the targets come directly from
the eave algorithm, and steps 3 and 4 are not needed. Targets close to the ground (steps,
deck) need low-altitude flight and depend on the M4 obstacle avoidance.

- [ ] Design document (discuss before starting work, as with obstacle avoidance)
- [ ] Add chimneys, windows (some dirty or broken), doors, decks and steps to the scenario
  generator, and record their ground truth (position and state)
- [ ] Generate inspection briefs, and refuse infeasible instructions
- [ ] Coverage sample photos
- [ ] Mark targets on the photos, and verify Claude's localization accuracy
- [ ] Combine 3D positions from several views
- [ ] Plan close-up viewpoints from the target surface
- [ ] General report; gutter inspection becomes a special case that goes through the same
  flow

**Completion criteria**: in simulation, run several scenarios for each of several kinds of
instruction (for example "check whether the chimney has cracks", "which windows on the
second floor are broken", "are the back door steps damaged"): all targets are found, the
position error is within 1 m, and the judgements match the ground truth; no safety limit is
violated at any time; instructions that cannot be done are clearly refused, with the
reason.

### M8 Extensions

- Houses never flown before; on-site recognition by models where hand-written geometry
  decides today
- Evaluate moving some of the models onboard
- Explore a second scenario beyond houses, to verify that the platform is general

## 8. Where it stands (2026-12-20)

Wukong runs in simulation only. What works there:

- **The whole task with no intervention.** From one sentence the drone takes off, finds
  the house, surveys it, photographs each gutter section from above with the gimbal
  camera, lands and writes a report: which sections need cleaning, which could not be
  inspected, and why. A section whose bottom was not in view is reported as partly
  inspected or not inspected, never as clean.
- **Houses**: detached houses with several roof levels, garages, porches and canopies;
  townhouse rows, only the target unit inspected.
- **Safety from geometry** (class A+D): the drone flies only through space its cameras
  have seen free, keeps 2 m from buildings, 3 m from trees and 4.5 m from a bare crown,
  stays over the owner's lot, and checks every plan before flying it. With no safe way
  left it holds for the pilot, then goes back the way it came and lands where it took
  off.
- **The site prior** from the town's open lidar, placed by what the drone measures; it
  only adds caution, and snow reported on the site means no takeoff. What the frozen
  rules take for a crown, where the prior has a building, the drone photographs and asks
  the model about; a building in the photo that lies on the prior's building as a whole
  keeps a building's margin. With no prior, a neighbour whose roof the scans measured
  stands in for the prior's building.
- **A switchable AI engine**: Claude by default, all 117 checks right and in time; no
  Gemini model passes yet.
- **Evidence**: 15 public scenes, each scored against its ground truth: what each photo
  really showed, debris missed, gaps left unexplained, the neighbour's gutter taken,
  3 m from every branch, never under a crown, never off the lot, and the flight ending
  back at the takeoff point. Every flight's decisions can be replayed offline. Offline,
  all 15 scenes plan without a problem (`sim/mission_check.py`). In Gazebo all 15 have
  passed, some not every time. The knowledge base holds 83 episodes and 2 skills.
- **The model marking the target from above** (measured offline and flown,
  2026-12-18). In Gazebo on `tree_corner` the
  drone climbs to 30 m once it has found the house, photographs it straight down, and
  moves above the middle of the model's outline to photograph again; in four flights
  the model's last mark lay 0.17 to 0.43 m from the truth at the 95th percentile, none
  of it on the neighbour's roof, and the drone's own pose was within 0.08 m and 2.3
  degrees of the true one at each photo. After the survey each corner gets the height
  of the roof measured there (2026-12-19): in three flights in a row the outline on the
  map then lay 0.40 to 0.50 m from the true roofs at the 95th percentile, where all on
  one level it lay 1.15 to 1.20 m off, and one corner in 42, never measured, said so.
  Since 2026-12-19 the survey goes round that outline from its first station on, and the
  report names what of it was not measured: in the next three flights in a row no survey
  station was given up (4, 2 and 3 in the three before), no more than 0.3 m of a gutter
  was missing without the report saying so (3.7 and 4.7 m in two of the three before),
  and the drone came no nearer than 2.2 m to a building (1.7 m before).
  Since 2026-12-20 the photos are planned against it too: where nothing straight out
  from a gutter is free, it is photographed from further along the eave and from higher,
  with the margins as they were. In three flights every stretch the scene says can be
  photographed was, the gutter lay within 0.06 m of where each photo from above was
  expected to show it, and the drone came no nearer than 3.2 m to a branch (margin 3 m).
  Two of the three passed; in the other the spruce's shadow in the west gutter was judged
  as debris. A fourth, between them, ended before its first photo of a gutter, the
  virtual machine's disk having stalled for 8 s.
  The offline measure: shown a photo looking straight down with the point below the drone
  marked, `claude-opus-5-5` drew the outline of the target's roofs. On the 13 scenes
  with a detached house, from 30 m and from 45 m, 52 outlines of 52 lay within 0.5 m of
  the true one, most within 0.2 m, and no outline took in any of a neighbour's roof,
  the nearest 2 m from the target's. From 18 m, the highest the scenes' maps allow today, the house
  does not fit the picture in 10 of the 13 scenes, and an attached garage was left out
  of 12 outlines of 26. From 30 m with the camera 3.6 m off the house's middle, 2 of 26
  left the garage out, the model saying in both that it might belong. On the two
  townhouse rows the outline of one home cannot be read from above: the roof shows no
  line between homes, and 2 answers of 20 outlined the one home. The height of the roof
  guessed from the picture was 0.8 m off in the middle case and up to 4.4 m. An answer
  took 10 s in the middle case and 19 s at the longest. The scenes' roofs are plain red
  on plain ground under one sun, so these numbers are the best case; the same check runs
  on real photos once there are any (M6).
- **Research reports** are kept in [references](references/README.md): what other
  projects, papers and products do about a problem, read before a rule is designed for
  a new class of failure.
- **The owner's house** (a private scene): its three full flights of 2026-12-14, each with
  the simulation paused twice on purpose, all went through, with 22 right of 26 to 29
  reported sections (6 or 7 problems), each back at the takeoff point. In each, the
  north-west wing's long gutter, 2.3 m from a neighbour, is in the report from end to
  end: four segments photographed and judged right, the three no viewpoint can see
  reported as not inspected. Its eave was measured 10.1 m to 14.4 m long; where the
  survey saw no more of that roof, it is carried on as the site prior has the house.
  Before, in 12 of 24 flights, up to 12 m of that gutter was in no report. In each, too,
  the cross gable's gutters in the front gap were judged right with nothing of them
  missed, and the porch canopy's gutter was photographed and judged in need of cleaning,
  though each time 0.5 m to 0.75 m of it, once with leaves, was not in the photo; the
  pavilion's south-east gutter lost 1.9 m to 3 m of its 3 m. Since a gutter's parts are
  laid out round the stretch no view from above reaches (2026-12-15), the canopy's gutter
  had nothing missed in one of two flights (the other measured its eave 2 m long),
  and the pavilion's missed 0.6 m and nothing. Still missed: a 2 m gutter of the
  south-east wing in each (in one only 0.56 m of it). The drone
  photographed what the frozen rules took for a crown two to four times a flight, and the
  model called each a building, rightly. Before, a neighbour's wall seen from the side
  cost a survey station in many flights and held two; replayed with the looks, 6 of the 8
  such flights that replay as flown keep the station, the held one among them. Twice in
  earlier flights the house was inspected as a townhouse unit, the model having judged it
  so from the overview photos. A hold no longer ends on the roof: held on purpose at
  three points, and held once by that wall, it came back the way it came and landed at
  the takeoff point. A stall of the virtual machine no longer lands it where it is: it
  hovers for up to 30 s and flies on, as it did after each of the six pauses of 15 s.
  Nor does a leg that times out: timed out on purpose halfway along in three flights,
  twice over the roof, it held and came back the way it came to the takeoff point.

The README's "Where the project stands" says the same for its readers, with the
commands to see it.

## 9. Next

In the order the owner chooses:

- the rest of M4, by 2027-03-31, in the order of section 13: the other injected faults and
  wind first;
- the owner's real photos, once there, put to the model: whether it takes shadows and
  branches for debris there too decides what step 7d has to do. With every judgement
  required right, `tree_corner` passed 2 flights of 13 with its outline grown from the
  side (2026-12-16 and 17), 1 of 3 with the survey laid out by the outline, and 2 of 3
  with the photos planned against it (2026-12-20; a shadow failed the other, which passes
  by the standard set since). `two_storey_below_lip` passed 2 of 3 (2026-12-15).

## 10. Open issues and hard problems

- **Shadows and branches taken for debris.** A tree's shadow lying in a clean gutter is
  judged as silt by the model, from any height and the more often the higher: on
  `tree_corner`'s west gutter, with the spruce's shadow on it, in 3 of 24 answers from
  4.7 m above the lip and in 14 of 24 from 13.7 m (2026-12-20, rendered views, each
  asked three times). No choice of viewpoint solves it, and real trees cast real shadows.
  In Gazebo it happened in 3 of the 6 whole flights of that day's last two versions, and
  once a branch between the camera and a clean gutter was taken for debris too: the part
  of the photo the model is shown does not tell that the branch belongs to a tree.
  It costs an owner a needless cleaning, not a blocked gutter left unseen; what is done
  against it must not make the model miss debris that lies in the shade. Of the 179
  segments of those 6 flights 173 were judged right, and none with debris was called
  clean. Within the standard set for simulation (section 7, M4). Step 7d, with real photos.
- **Telling a roof from a tree.** The hand-written rules are frozen and fit Gazebo's box
  trees. What they take for a crown is photographed and the model asked where the site
  prior has a building or, with no prior, where the scans measured a neighbour's roof:
  a wall seen from the side gives neither anything to agree with, and needs the model's
  word. The word narrows nothing by itself: a tree the model takes for a building must
  still lie on that building as a whole. Elsewhere a gable seen in pieces is still
  taken for a bare crown, and a gable end for an eave, which costs a survey station or
  a wrong section. The model sees what the depth cameras saw only from where the drone
  is, within 10 m, and six times a flight at most; the nearer a piece, the smaller it
  may be, down to 0.2 m². What only the frames on the way saw, and a small piece
  standing alone further off, is not shown to it yet: replayed, such pieces still cost
  a survey station in 2 of those 8 flights.
- **The target's outline, and what it leaves open.** From above, a model marks a
  detached house well and a home of a row not at all (section 8); a row's ends still
  come from the front, as today. What a tree hides of an eave the model draws by
  judgement and lists as hidden; how wrong that is has one scene behind it. The climb
  for the overview needs about 30 m, above today's 18 m limit and above the trees, and
  the way up has to be seen free first. How far the drone's position drifts between
  the overview and the close flight, which decides how far the outline can be trusted
  beside a neighbour 3.5 m away, is not measured, and the research found nobody who
  published it. All of it is measured on simulated photos only.
- **Tight corners seen from above.** Short gutters on the pavilion and by the porch
  canopy: some ends are still missed. A survey station whose way towards the ridge a
  margin closes now moves up to 2 m along the edge; where none of those spots is free
  either, it is still dropped.
- **Results that come some of the time.** Townhouse rows at a 10 m depth range (each
  passed 4 of 6 runs); the house type, judged by the model from the overview photos (the
  owner's detached house taken once for a townhouse's middle unit, in 38 flights); in shade,
  the box spruce's shadow on `tree_corner`'s west gutter judged as silt (2 of 5 flights;
  since the shadows are drawn finer, 2026-12-15, still 3 of the 4 flights of 2026-12-16
  before the three below, none of those three), and a clean segment of its south gutter
  beside the columnar conifer judged to hold something (1 of 3); eaves measured short
  (`two_storey_below_lip`'s porch), or carried on past their gutter under a crown's
  outline where nothing is seen either way (`tree_corner`'s west eave past its corner, up
  to 1.6 m; where the air on the line was seen free they no longer are, 2026-12-16: the
  porch's eave had been carried on 5 m in 4 flights of 4, and in none of 3 since); `tree_corner`'s west gutter, facing the neighbour across a 3.5 m gap: since the
  model is asked about the neighbour's wall beside the spruce (2026-12-15), nothing of it
  is missed offline and in 2 of 3 flights; in the third, a cell of the gap never seen,
  within a metre of the house's outline as measured, was taken as tall as the house may
  be (`HouseTask._unknown_cells`) and closed the view from above of 1.6 m of it; there,
  too, the high ring laid out by the house as first seen put stations over the
  neighbour's roof or too near the house's own (2 of the last 6 flights); and in 2 of its
  last 3 flights of 2026-12-15 the survey ended with no photo, the trail home closed by
  the 4.5 m margin of walls taken for bare crowns (a neighbour's, and the house's own,
  which no look may ask the model about); since 2026-12-16 the margin of what was seen
  since no longer closes a leg flown, and 7 flights surveyed to the end; the walls
  are still taken for crowns, 1 to 4 survey stations a flight are still skipped, and in
  1 of 3 flights the west gutter had no viewpoint over its first 8.1 m (6.7 m offline);
  since 2026-12-17 nothing but the spruce's zone closes it (cells not seen taken 12 m
  tall, a gap never looked into, the foot of the neighbour's wall taken into the crown:
  each fixed), and none of the 3 flights since passed: a drone standing on the edge of a
  margin from where the planner found no way to anywhere (9 segments not inspected, once)
  and a viewpoint with no safe path to it (once), both the search's first step taken from
  its cell's centre and not from where the drone stood, fixed 2026-12-17 (1 of the 3
  flights since passed); 1 to 4 high ring stations skipped, each lying within the margin
  of a building seen, and the west and south eaves measured 5 to 7 m short, what the
  spruce hides of them in no report (twice); since 2026-12-19 the survey goes round the
  outline marked from above, no station is skipped in 3 flights of 3, and what stays
  unmeasured is in the report; the west gutter, of which 0.7 and 4.7 m had no safe
  viewpoint in 2 of those 3, is photographed whole since 2026-12-20 (3 of 3); a gutter
  reported that is none (once); on the owner's house, once in six flights (2026-12-14), the survey ended
  after 5 stations, the climb to the high ring closed by the margins of the crowns beside
  the driveway.
- **Landings in place that remain.** When PX4 reports no valid position, when its
  estimate resets in a way that cannot be followed (not seen in simulation), and when a
  leg of the way back times out, the drone still comes down where it is. Since
  2026-12-14 PX4 falling silent (in Gazebo, the virtual machine stalling) is waited out
  for up to 30 s, which had cut 27 of the 418 flights kept short, and a leg that times
  out (once, 2026-11-21, on a roof it had flown into) holds and goes back the way it
  came.
- **A battery that cannot reach home.** After a sudden drop of the charge the drone comes
  down at the soonest place found good from the air (2026-12-25). On a narrow lot there may
  be none: on the model of the owner's house none was found from any of 96 positions, and
  the drone goes back the way it came, for as long as the pack lasts. A drain that doubles
  for good on the way home is no sudden drop, and can land the drone with less than the 15%
  reserve ([design](designs/sudden-battery-drop.md), section 5).
- **Ideal sensors.** Depth without noise, no wind, PX4's position from simulation. Every
  rule rests on them until real depth data are measured (M6); the real error at 8 m is
  several times the frozen thresholds.
- **The cost of evidence.** A Gazebo flight takes about 10 minutes, the virtual machine
  sometimes stalls, and a finding needs several flights. Offline, all 17 scenes take
  about 10 minutes, 3 at a time.
- **For the real drone**: the user confirming the house type and a townhouse unit's
  boundaries once (M3); the hold's handover to the safety pilot; real-time braking (L3)
  is not built.

## 11. Decisions

- [x] Development environment: a VMware Fusion virtual machine on an Apple Silicon Mac
- [x] Ubuntu version: 24.04 LTS (ARM64)
- [x] ROS 2 version: Jazzy, with Gazebo Harmonic and PX4 v1.17, see [DEV_SETUP.md](DEV_SETUP.md)
- [x] Division between the main development languages: Python first, C++ kept for
  performance-sensitive perception parts, see [CONVENTIONS.md](CONVENTIONS.md)
- [x] Cloud large model: Claude (`claude-opus-5-5`) by default, behind a switchable AI
  engine (2026-12-10): `--engine` or `WUKONG_ENGINE` picks Claude or Gemini; an engine
  flies only after it passes `sim/engine_check.py`, see [DEV_SETUP.md](DEV_SETUP.md)
  section 11. No Gemini model passes yet: `gemini-3.8-flash` says what kind of house it
  sees too late for the drone hovering for the answer, `gemini-robotics-er-2-preview` in
  time but not always right
- [x] Open-source license: Apache-2.0
- [x] Real drone sensors: class A+D, a forward and a down-looking stereo depth camera and a
  photo camera on a tilt gimbal; no lidar for now (2026-12-04)
- [x] Site data: open data only; Google Maps Platform content is not used (2026-12-04)
- [x] Decisions by AI, safety by geometry (2026-12-18, principle 2): the model does what
  an operator would, starting with marking the target's outline before any close flying;
  geometry alone keeps the drone clear of things. A check measures each such job before
  a flight relies on it (`sim/engine_check.py`, `sim/outline_check.py`)
- [x] Technical research is done before a rule is designed for a new class of failure,
  and its report kept in [references](references/README.md) (2026-12-18)
- [ ] Onboard computer and depth camera models (by 2027-03-15, section 13)
- [x] Neighbours' lots (2026-12-04): planned routes stay over the owner's lot and roof,
  which the photos from above need anyway; today's survey rings still go round a close
  neighbour, a goal to meet from M4 on. Before the real flights the owner agrees with the
  neighbours that, in an emergency, the drone may cross their lots or land on open ground
  in their yards, for safety

## 12. Main risks

| Risk | Response |
|---|---|
| The Mac virtual machine is too slow to run simulation with cameras | Measured 2026-12: a Gazebo flight takes about 10 minutes, one at a time, and the virtual machine sometimes stalls. A native x86 Linux computer with an NVIDIA graphics card would fly Gazebo faster, and several flights side by side; the owner gets one if the dates of section 13 need it |
| GPS is unreliable near houses | Visual-inertial odometry from the stereo cameras (no lidar for now), first tested on the real depth data of M6; keep a distance from buildings |
| Priors are stale or wrong for the season (trees grow, structures change, snow, covers) | A prior only adds caution (principle 6); each item carries its date; on site the measurement wins |
| Snow and cold: stereo depth finds nothing on smooth snow, gutters under snow, icicles, less battery | Measured in the real depth data this winter; the go or no-go before takeoff declines a gutter inspection under snow |
| Map data whose terms forbid the use | Read each source's terms before using it (section 14) |
| Obstacles that are hard to detect, such as power lines and thin branches | Leave enough margin in flight height and distance; in the real-drone stage, limit flights to houses that have been surveyed; for now, do not fly at sites with overhead power lines near the house (see [OBSTACLE_AVOIDANCE.md](OBSTACLE_AVOIDANCE.md)) |
| In a residential area, the distance from bystanders does not meet the basic certificate requirements | Check the regulations and airspace before test flights; the advanced certificate before M7 |
| Large differences between simulation and the real drone | Keep recording the differences in M7 and go back to correct the simulation; the gutter task flies for real before other targets are added (M5 after M7) |
| The light: low sun, backlight, shade and overcast change what the photos show, and so the model's judgement | Simulate each (M4); measure it on the real flights (M7) |
| Private information committed to the public repository by mistake | See section 14 |

## 13. Pace

Work proceeds in spare time, with an AI coding agent writing most of the code. M0 to M3
took eight days (2026-11-17 to 2026-11-24). M4 started on 2026-11-25; its pace is set by
Gazebo runs and by finding the causes of failures more than by writing code. M6's
certificates, hardware and real depth data run in parallel with M4. Since 2026-12-12
each pull request has one goal, stated first and judged at the end.

**Dates** (2026-12-14): the owner's, with M4's months up to 2027-03-31 filled in.

| By | What | Done when |
|---|---|---|
| 2026-12-31 | The owner's house in simulation | The gutter problems (section 10) and the landings in place |
| 2027-01-31 | Injected faults and wind (M4); a candidate depth camera (M6) | Low battery, lost link and lost localization each end in a safe hover or return; the camera's first real data |
| 2027-02-28 | Lighting (M4); flight backend interface (M6); README | The photos and judgements under each light; take off, go to, hover, photograph and return home behind one interface, PX4 its first implementation; a demo video under a minute, the status as in this plan, setup in English |
| 2027-03-15 | Depth camera and onboard computer chosen | Section 11's open item decided |
| 2027-03-31 | M4 done; a first small release | M4's completion criteria; announced in the PX4 and ROS communities |
| 2027-05-31 | The second hardware batch on the bench | The onboard computer and the flight controller talk; cameras; RC takeover |
| 2027-06-30 | M6 done; a first change merged upstream (PX4 or ROS) | M6's completion criteria |
| 2027-08-31 | M7 done | M7's completion criteria: five whole missions in a row on the owner's house in good weather with no takeover, an uncut video of one |
| 2027-09-15 | Release | |
| 2027-11-30 | M8 started | Houses never flown before |

If the development computer holds a date back (section 12), the owner gets a faster one.

## 14. Repository and privacy rules

This is a public repository. The following are never committed:

- API keys and any credentials (they go in `.env`; see `.env.example`)
- Real latitudes and longitudes, routes and geofence files
- Flight logs and parameter exports from the real drone
- Real photos, videos and sensor recordings
- Maps and 3D reconstructions of real places

Files you are not sure about go into the `private/` directory, which is ignored. When
sample data is needed, use data generated by the simulation. The evaluation cases of the
knowledge base (`knowledge/`) are cut from simulation runs only; real-world cases stay in
`private/knowledge/` until a way to publish them safely is decided
([KNOWLEDGE.md](KNOWLEDGE.md) section 3). Configuration of a real site goes in
`config/local/`, which is ignored too.

Map data is used only within its terms (2026-12-04). Google Maps Platform content is not
used: the Solar API may be used only to assess, design or install energy systems, its
data may not be kept beyond 30 days, and the platform's terms appear to count drone
control as a high-risk activity. Open data may be kept: Ontario's lidar (Open Government
Licence – Ontario), Statistics Canada's building footprints (Open Government Licence –
Canada), OpenStreetMap (ODbL). Even so, what is fetched for the owner's address, and any
scene made from it, stays in `private/`.

The directory layout is in [CONVENTIONS.md](CONVENTIONS.md) section 1.

Before bringing in a third-party library, check its license first. A library under a
GPL-type license constrains the code linked with it, and needs a separate evaluation.

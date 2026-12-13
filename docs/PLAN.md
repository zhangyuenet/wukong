# Wukong Project Plan

This document plans the overall roadmap of the Wukong project. It is a working document
that is revised continuously: come back and update it after each stage is finished.

## 1. Goals

**Long-term goal**: an autonomous drone work platform that takes tasks in natural
language. The same software can adapt to different scenarios in daily life and work.

**First scenario**: inspect the eave gutters of a house. The user says one sentence. The
drone takes off, finds the house, inspects the eaves section by section, decides where
cleaning is needed, gives the photos to the user, then returns home and lands.

**House inspection goal**: the gutter is only the first use case. Anything the user asks
to check that the eye can make out from outside the house should be checkable: the
chimney on the roof, the windows on the walls, the front door, the deck that connects the
front and back doors, the steps, and so on. See M5.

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
2. **Safety from geometry, not from recognition**: obstacle avoidance relies on depth
   measurement, not on "recognising" what an obstacle is, and it must also work when the
   network is down.
3. **Large models never block**: language understanding and image judgement do not enter
   any real-time loop. When the cloud slows down or is unreachable, the drone hovers or
   returns home.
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
| Development environment | Ubuntu (ARM64 virtual machine) | Runs in VMware Fusion on a MacBook Air M2 (24GB); the same ARM64 architecture as the later onboard computer |
| License | Apache-2.0 | Compatible with ROS 2 (Apache-2.0) and PX4 (BSD-3), includes a patent grant clause |
| Large model | Cloud API | Use an existing vision-language model first; evaluate small onboard models later |
| Real drone (from M6) | Holybro X500 v2 + onboard computer + two stereo depth cameras (forward and down) + a photo camera on a tilt gimbal | Sensor class A+D ([OBSTACLE_AVOIDANCE.md](OBSTACLE_AVOIDANCE.md) section 3), no lidar for now (2026-12-04); exact models decided in M6 |
| Site data | Open data only: Ontario's airborne lidar, Statistics Canada's building footprints, OpenStreetMap | Google Maps Platform content is not used (section 10) |

## 6. Milestones

Each stage has clear completion criteria. Only when they are met does the next stage
start.

### M0 Development environment

- [x] Set up the Ubuntu development environment (steps in [DEV_SETUP.md](DEV_SETUP.md))
- [x] Connect PX4 simulation, Gazebo and ROS 2
- [x] Use a ROS 2 node to make the simulated drone take off, fly to a given point and land
  (the `fly_mission` node of the `wukong_flight` package)
- [x] Settle the repository's directory layout and coding conventions (see
  [CONVENTIONS.md](CONVENTIONS.md))

**Completion criteria**: one command starts the simulation, and one ROS 2 node can make
the drone take off and land.

### M1 Minimal closed loop (simulation)

- [x] Input one natural-language sentence, and the large model turns it into a sequence of
  skill calls (`run_task` in `wukong_mission`)
- [x] First version of the skill library: take off, fly to a point (a heading can be
  given), hover, take a photo, return home, land, and the pre-flight geometry check
  (`wukong_flight`)
- [x] The drone flies next to the house and takes photos (simulated house world, camera
  bridge), and the photos go to a vision-language model for judgement
- [x] Return a text conclusion (`report.md`)

**Completion criteria**: in simulation, from one sentence to return home and landing with
no human intervention, and a judgement result is obtained.
**Done (2026-11-20)**: the two instructions "inspect the gutters" and "inspect the roof"
ran in simulation from start to end with no human intervention, and the report correctly
pointed out leaves in the south gutter.

### M2 Full scenario (simulation)

- [x] Build houses with eave gutters in Gazebo: a scenario file describes the house and the
  state of each gutter section (clean, leaves, blocked), and from it the simulation world,
  the ground truth and a rough map are generated (`sim/scenario.py`)
- [x] Recognise the house and extract the eave lines: scan depth images while circling,
  and fit the house outline and the eaves (`wukong_perception`)
- [x] Fly along the eaves and photograph them section by section: after the scan,
  viewpoints are planned in flight, and they must still pass the pre-flight check
- [x] Compile a report: which sections need cleaning, with the matching photos (each
  section is cropped and judged on its own)

**Completion criteria**: for different houses and gutter states in simulation, the report
matches the actual setup.

**Done (2026-11-20)**: `scripts/eval_m2.sh` passes on all 3 scenarios (aligned north-south,
a long house rotated 30 degrees, all clean). `sim/evaluate.py` scores each section by the
true position of the debris. The drone splits the eaves into sections itself, and its
boundaries do not fully align with the scenario's sections, so when debris is within
0.3 m of a boundary, both answers count as correct.

Open issue: PX4 SITL occasionally has all its scheduled tasks stop, which shows up as a
battery failure reported at arming. The cause is not known. See the common problems in
[DEV_SETUP.md](DEV_SETUP.md).

From 2026-11-25, the three M2 scenarios use the M3 flow instead (see the M3 entry of the
same day). The M2 flow, which lays out the whole-circle scan route before takeoff, is no
longer used.

### M3 Complex houses (simulation)

Common North American houses are much more complex than the single-storey rectangular
house of M2. A detached house usually has two storeys above ground, each storey may have
several gutter sections, and there are lower roofs such as garages and porches. A
townhouse row joins two to six or even more units in a line, with shared gable walls;
only the extent of one unit may be inspected, and an end unit may have gutters on three
sides.

- [x] Add two-storey detached houses (with lower garage and porch roofs) and multi-unit
  townhouse rows to the scenario generator (`sim/buildings.py`, roofs are mesh files)
- [x] Find the house nearest the takeoff point: first do a look-around scan above the
  takeoff point, and take the nearest building
- [x] Recognise roof surfaces and eaves at several heights from the point cloud (height
  map, `wukong_perception/heightmap.py`)
- [x] Layered scanning: plan station by station, high ring first, then low ring; the parts
  of the building not yet seen are a no-fly zone up to the highest allowed building height
- [x] In a townhouse row, inspect only the target unit: Claude looks at a front photo with
  a scale ruler drawn on it and judges the house type, the number of units and the
  boundaries of the target unit (`classify.py`). If the judgement fails or the unit
  boundaries cannot be read, it does not inspect (with low confidence it still inspects
  and notes this in the report, 2026-11-27). When it photographs the gutter, it checks
  the boundary between the two units again in the close-up photo, and judges only the
  target unit's side. In the real-drone stage the user confirms once, and the answer is
  written into the local site configuration (the confirmation flow is not implemented
  yet)
- [x] The report lists each gutter section by storey and direction

**Completion criteria**: in simulation scenarios of a single-storey house, a two-storey
house, a townhouse middle unit and a townhouse end unit, the drone inspects only the target
house, misses none of its gutter sections (including the end unit's side and the lower
roofs), and the report matches the actual setup.

**Status (2026-11-24)**: completion criteria met. Six scenarios (single-storey `basic`,
`clean`, `rotated`, `two_storey`, `row_middle`, `row_end`) all passed in the same
evaluation under the 2026-11-23 acceptance criteria, all checked against the true pose
(`log/eval_m2/20261124-115831`). The results are not fully stable yet: on the same day,
another `two_storey` run failed because of scan drift (see the first open issue).

**First acceptance (2026-11-21)**: in Gazebo, with Claude judging the house type and the
photos: `two_storey` 24/24, `row_end` 11/11, `row_middle` 8/8, none with gaps. (This was
the result of the scorer at that time. Under the 2026-11-23 criteria, the middle unit
reached 2.3–2.9 m into the neighbour's unit, and the two-storey detached house had two
gaps of about 0.8 m; neither passes.)

**Re-check (2026-11-22)**: after removing a leftover "this is a townhouse row" hint from the
townhouse scenario maps and testing again, several problems were found and fixed:
- When planning the route for the photo stage, unseen space was treated as free space, so
  going around the two ends of the row flew right along the walls. Now unseen space is
  also an obstacle, and the route goes over the roof. The offline check
  (`sim/mission_check.py`) gained a check of the distance between the route and the true
  house mesh (no less than 1 m).
- In-flight planning used the drone's actual position while the check used the target
  point, so a route close to the margin was rejected. Now both use the target point.
- When PX4 messages briefly stopped arriving, the state machine took the default values as
  "landed" and ended early. Now it holds through an interruption of up to 1 second; after
  more than 1 second it lands in place and keeps resending the land command until landing
  is confirmed.
- The evaluation (`sim/evaluate.py`) now also requires that at least 80% of each target
  gutter is photographed and that the flight ends completely. Sections not photographed
  are marked "not inspected" in the report.

Retest under the new criteria: both townhouse scenarios flew to the end, covered
everything and did not fly along the walls; `row_middle` 5/6, `row_end` 12/13. The two
wrong sections are explained by the first two open issues below.

**Re-check (2026-11-23, code review)**: the review pointed out three problems, all fixed:
- The landing stage would take control back: after PX4 entered land mode and was then
  switched away by RC or by a failsafe, the node still resent the land command every
  second, with no end. Now, before PX4 enters land mode, the node requests landing only
  while the drone is still in offboard (and keeps sending the setpoint); after that it only
  observes. Whenever the mode is switched away, it stops sending commands at once; if land
  mode is not entered within 10 seconds it also gives up and leaves it to the PX4
  failsafe. Verified by unit tests and by switching to Hold during landing in SITL.
- Townhouse rows were inspected even when the unit boundaries were uncertain. Now, when the
  house type judgement fails, the confidence is low, the unit boundaries cannot be read, or
  the unit read is not the one the centre line falls in, it does not inspect: it returns
  home directly and writes down the reason. It photographs an extra 1.5 m past a party
  wall, first asks Claude where the boundary between the two units is in the photo, and
  judges only the target unit's side. When the boundary cannot be seen, it judges only the
  part within the range that was read. A boundary seen in one photo also constrains the
  other photos of the same gutter. Unit boundaries are now projected to the back along each
  eave's own direction (when projected along the long axis of the bounding rectangle, the
  back was off by 1.8 m).
- The scorer let overreach and gaps pass. `sim/evaluate.py` now has three acceptance
  items: every section is judged correctly; no stretch of a target gutter longer than
  0.5 m is left unphotographed; at most 0.5 m of a neighbour's gutter is brought in.
  `eval_m2.sh` also records the true pose (`sim/truth_pose.py`), and scoring is based on
  the gutter actually visible in the judged area of each photo, no longer on the range the
  report claims. The report also now states the section that was actually judged; when the
  section is not in the frame it reports "not inspected", instead of using the whole photo.

Retest in Gazebo under the new criteria (all checked against the true pose): `row_middle`
6/6, `row_end` 12/12, both with no overreach and no gaps. `two_storey` judged 25/25
correctly, but 1.8 m of the garage's south gutter was not in the judged area of any
photo, so it failed.

**Re-check (2026-11-24)**:

The gap on the garage's south side had two causes added together:
- The photo was taken too early. It used to require only being within 0.5 m of the
  viewpoint and a speed below 0.3 m/s. That photo was taken right after descending from
  6.7 m to 3.8 m; the drone was still 0.35 m too high, and the gutter touched the bottom
  edge of the frame. At that moment the airframe is often still braking, tilted 3–4°. Now
  it requires being within 0.2 m of the viewpoint and a speed below 0.15 m/s for 0.5
  seconds in a row. Tilt is not limited (hovering in wind is tilted anyway, and the
  recorded pose includes the tilt angle). In the retest the tilt at photo time was no more
  than 1.5°, and the gutter was at row 1008 at the lowest (the frame has 1080 rows). The
  cost is 2–3 seconds more waiting per photo on average, and each flight is 70–95 seconds
  longer.
- The eave was measured too short. When the scans were not aligned, the tall wall of the
  main building covered the garage roof surface in the height map, and the west end of the
  garage eave came out 1.0–1.2 m shorter than the real one in all five Gazebo runs (under
  0.1 m offline without drift). Now, when one end of an eave is right next to a taller part
  of the building, it photographs 1.2 m extra there (other ends are still 0.3 m); the
  overshoot only shows wall. Townhouse rows do not use this rule; their two ends are
  handled by the party wall rule.
At first the measured eave being 0.2–0.3 m too high was also thought to be a cause.
Checked against the ground truth, it is actually only 0.1–0.17 m above the outer edge of
the gutter, which has little effect.

Retesting the single-storey scenarios under the new criteria found two more problems:
- The single-storey maps went through the M2 flow, but the house type description added in
  M3 assumed the house had already been judged by Claude, so writing the report crashed.
  Since M3 the single-storey scenarios had never produced a report; earlier evaluations
  only ran the M3 scenarios, so this was not noticed.
- The top edge of the crop box was only 0.4 m above the gutter, while the height estimate
  can differ from the truth by up to about 0.45 m. In one `rotated` photo the height
  estimate was 0.37 m above the truth (the drone actually sank 0.9 m within a few seconds
  without noticing), the outer edge of the gutter was 1 pixel above the crop box, and 3 m
  were missed. The top edge is now 0.6 m. In M2 it was 0.7 m, which once also boxed in a
  farther gutter behind a corner for judgement, so it was not made any larger. In the
  retest the gutter was still at least 76 pixels (about 0.25 m) from the top and bottom
  edges of the crop box.

Results (`log/eval_m2/20261124-115831`): `two_storey` 25/25, `row_middle` 7/7, `row_end`
13/13, `basic` 8/8, `clean` 10/10, `rotated` 10/10, all with no gaps and no overreach.

**M2 scenarios move to the M3 flow (2026-11-25)**: the M2 flow lays out the whole-circle
scan route before takeoff, which cannot inspect section by section once M4 flies only
through space confirmed empty. So the three single-storey scenarios also move to the M3
flow, and only one flow is maintained. The approximate location given by the map replaces
"the nearest building": take the building that reaches into that circle and is nearest the
circle's centre. When nothing is seen, advance toward the circle, but do not enter the
circle or its safety distance. Parts not seen are a no-fly zone up to the maximum height
given by the map. The known house of M7 also takes this path. Gazebo exposed two problems,
both fixed:
- The photo for judging the house type was taken from 6 m high. For a single-storey house
  the walls were almost entirely below the frame, Claude's judgement had low confidence,
  and so it did not inspect. Now, when the house is lower than the drone, the drone first
  descends in the open column above the takeoff point until the bottom edge of the frame
  falls on the ground 1 m in front of the house (about 2.4–3.4 m high in the single-storey
  scenarios). Houses taller than the drone (all three M3 scenarios are above 8 m) are
  unchanged. When the bottom edge only reached a point on the wall 0.5 m above the ground,
  `basic` was once again judged with low confidence.
- When two scans at a gable end were offset by one cell (0.2 m), the extension of the eave
  along its line stopped there, and the west eave of `clean` was 1 m short. Now the
  extension looks one more cell inward for roof surface. Recomputed with the Gazebo scans:
  this eave now reaches the corner, and the ends of the garage and porch eaves of
  `two_storey` each gain 0.2–0.4 m; everything else is unchanged.

Results (same code, two rounds, `log/eval_m2/20261125-215437`, `20261125-221608`): `basic`
and `rotated` passed in both rounds; `clean` passed in one round and failed in the other
because of scan drift, see the first open issue. `two_storey` 26/26 (`20261125-212910`),
`row_middle` 6/6 and `row_end` 13/13 also passed with the changed eave extension. In one
more round, all three single-storey scenarios hovered unsteadily midway through the scan, a
skill timed out, and the drone landed in place. During that time PX4 status messages were
more than 2 seconds apart, and the look-around stage (which does not yet use the code
changed here) had already slowed down. It was the simulation itself slowing down; a rerun
was normal.

Open issues:
- Successive scans are offset from each other by 0.2–0.9 m. Occasionally this adds or
  misses a short eave, or pushes a corner out by 1–1.5 m (for example, an extra slanted
  eave at the corner of a hip roof). This was first put down to GPS drift. On 2026-11-27
  it was found to be heading: fitting the scans saved from Gazebo to the true geometry,
  the position error is only about 0.1 m, but the heading error differs from scan to
  scan: -6 degrees just after takeoff, and about plus or minus 2.5 degrees after that.
  The old registration (`register.py`) only translated, so it made things worse and was
  off. Now each scan is aligned by rotating it about the drone's position at that time
  (`register.align_scans`; [OBSTACLE_AVOIDANCE.md](OBSTACLE_AVOIDANCE.md) section 9, step
  3, the 2026-11-27 entry). At a 10 m depth range this alignment still turned a scan
  with few wall points the wrong way now and then; fixed on 2026-11-30 (see the M4
  status). Since scoring is checked against the true pose, an offset of the coordinates
  in the report no longer counts as an error by itself, but extra eaves still do. On
  2026-11-24 one `two_storey` run failed because of this: the porch eave was not
  recognised, the top of the garage's east gable wall was taken for a 2 m eave, and the
  main building's east eave was 1.4 m short at the south-east corner
  (`log/eval_m2/20261124-103511`). The 2026-11-25 `clean` run also failed because of this:
  8 m of the east eave was 0.9 m outside its true position and was split into two eaves,
  one photo was off target, and 2.3 m were missed (`log/eval_m2/20261125-215437`). The
  original M2 flow fitted the house as a rectangle and was not sensitive to this kind of
  offset. After the move to the M3 flow, single-storey houses are affected by drift just
  like multi-storey ones.
- The unit boundary check relies on Claude recognising the boundary on the wall in the
  close-up photo, but the photo shows only a narrow strip of wall below the gutter. In
  Gazebo it once took the gap between two piles of debris of different colours, and the
  corner at the end of the whole row, for a boundary (both now excluded in the prompt and
  the rules). On a real drone, boundaries look more varied, so a flow for the user to
  confirm unit boundaries is still needed.
- The camera can only look 29° down, so the space below the drone and the nearby ground
  are blind spots. For now only unseen space within the building extent (for a townhouse
  row, extended a further 15 m along the long axis) is treated as an obstacle; the rest of
  the unknown space is left to M4 obstacle avoidance.
- For the real drone, a flow for the user to confirm the house type and the unit
  boundaries.

### M4 Perception and safety (simulation)

The obstacle avoidance design is in [OBSTACLE_AVOIDANCE.md](OBSTACLE_AVOIDANCE.md).

- Obstacle avoidance with the depth camera: observe the site on arrival, and derive the
  site map and the way out by itself (class B also derives a safe height); choose the
  obstacle avoidance and return home strategy by the class of sensor capability (first the
  fixed forward-looking class A, then class A+D, which also looks down); avoidance of
  trees, and the viewpoint ladder; the simulated depth range changes to 10 m
- Add visual localization to reduce the dependence on GPS
- Complete handling of abnormal events: low battery, lost cloud connection, lost
  localization, an obstacle that cannot be flown around
- Add wind and sensor noise to the simulation

**Completion criteria**: each of the abnormal events above is injected in simulation, and
in every case the drone can hover safely or return home. In the tree scenarios it does
not collide, does not enter the margin of any obstacle, and photographs every gutter that
it is expected to be able to photograph (passing by refusing to enter everywhere does not
count; see [OBSTACLE_AVOIDANCE.md](OBSTACLE_AVOIDANCE.md) section 5).

**Revised on 2026-12-04**, after an external review of the project's direction (the
decisions are the owner's):

- **Rules that tell what a thing is are frozen.** No more hand-written rules such as a
  bare crown told by its share of filled cells, a roof by its plane fit, or a crown
  standing for a building's hidden edge. They describe Gazebo's box trees and noise-free
  depth, and a real stereo camera's error at 8 m (up to about 0.5 m by one maker's
  figures) is several times the thresholds. Telling a roof from a tree goes to models
  later, under principle 6. The safety geometry (margins, flying only through space seen
  free, the plan check, the ways out and home) stays and keeps being fixed.
- **The problem was defined to fit the camera.** The fixed level camera sees a gutter at
  most 16° from above: its outer face and what stands above the lip. The simulated debris
  was made to stand above the lip for that reason (`sim/scenario.py`), while real gutters
  are cleaned for wet leaves, silt and water lying below it. Over the simulated lip (0.13 m
  above a bottom 0.16 m wide) the bottom shows from about 40° above for the strip along
  the house, about 58° for half of it, and nearly straight down for most of it. Now debris may lie below
  the lip, and the photo camera is on a tilt gimbal, shooting from above as level 0 of the
  viewpoint ladder ([OBSTACLE_AVOIDANCE.md](OBSTACLE_AVOIDANCE.md), L1). The gimbal had
  been decided for M4 on 2026-11-23 (decision 10 there) and left behind the tree work.
- **Sensors, class A+D**: a forward and a down-looking stereo depth camera, no lidar for
  now, and the photo camera on its gimbal. It sees below but not above, so it returns the
  way it came, as class A; an up-looking camera would make it class B, weighed with the
  camera models. Class A stays as the degraded mode.
- **The owner's house, compared with `tree_corner`**: close neighbours on both long sides,
  the steep roof faces sloping down towards them, so the two longest gutters face narrow
  gaps no drone fits in; tall woods behind the back yards, where an 8 m survey ring would
  be; a small pavilion with its own gutters at the back. A ring round the house does not
  work there; the survey and the photos have to be made mostly from above the roof.
- **A site prior from open data** (principle 6): footprints, the heights of roofs, trees
  and neighbours, and the weather, fetched for the address before takeoff, to choose the
  strategy (from above the roof rather than a ring, which side is open) and to seed the
  survey. Ontario's open airborne lidar covers the owner's town twice, as classified point
  clouds in 1 km tiles: flown in April 2023, before the leaves (by its points' own times;
  its tiles are named for a day in May), about 30 points per square metre, its buildings
  classified and its trees left unclassified; and in March 2018, leaves off, about 17,
  nothing classified but the ground and noise. Google Maps Platform content is not used (section 10).
- **Seasons**: snow on roofs and ground, bare trees, a pool cover seen from above. A prior,
  and even the drone's last flight, can be wrong for the season; on smooth snow stereo
  depth may find nothing; when the gutters are under snow, the right decision before
  takeoff is not to inspect them.
- **Landing**: an abort lands at the nearest spot known to be safe (the takeoff point, or
  open ground seen free from above), not straight down wherever the drone is. Planned
  routes stay over the owner's lot; only in an emergency may the drone cross a
  neighbour's lot or land in a neighbour's yard, which the owner agrees with the
  neighbours before the real flights (section 8). Today a hold
  that nobody takes over ends by landing in place after 60 s
  (`MissionConfig.handover_wait`): a gap to close before the real drone.
- **Order**: (1) this plan; (2) debris below the lip, and the current code's baseline
  against it; (3) the gimbal photo camera and the down-looking depth camera in Gazebo;
  (4) photos from above and surveying from above the roof, on a generic scene with close
  neighbours on both long sides and woods behind; (5) the site prior's interface, with
  priors made from the scene with errors (offset, trees grown, a structure missing, snow);
  (6) reading the lidar point clouds, and a private scene of the owner's house, never
  committed. Then depth noise measured on real data, the way home under noise (the trail
  home within 4.5 m of a bare crown seen since, `log/eval_m2/20261203-172647`, waits for
  it), safe landing spots, battery and wind, and the places where a model's judgement can
  be swapped, with the records of section 1.
- **Debris below the lip** (2026-12-04, step 2): a scenario may set `debris: below_lip`,
  which lays the same pieces of debris flat on the bottom, 0.02 to 0.09 m thick under the
  0.13 m lip, and leaves the rest of the scene as it was; `basic_below_lip` and
  `two_storey_below_lip` are such variants of their scenes (`base:`). For a wrong
  judgement of such debris the score notes how far the photo looked down across the
  gutter and how far the debris needs. Baseline of the current code, flown the same day
  (`log/eval_m2/20261204-202804`, `20261204-210533`, kept): with the debris above the lip
  basic 8/8 and two_storey 26/26; below it 6/8 and 19/26. Every one of the 9 sections
  with debris was judged clean, none unclear: the photos looked 7–15° down, the debris
  shows from 20–40°. The 25 clean sections were right only because they were clean. The
  judgement is left as it is until the photos from above (step 4); a level view will then
  report a section as partly inspected, never as clean.
- **The gimbal and the down-looking camera** (2026-12-04, step 3): `x500_wukong`
  (`sim/vehicle.py`, `SIM_MODEL=gz_x500_wukong`) carries `x500_depth`'s forward OAK-D, its
  stereo depth again pointing straight down behind the body, and a photo camera on PX4's
  three-axis gimbal, set like today's photo camera (1920 x 1080, 69°). They are taken from
  PX4's own models when the simulation starts, so nothing of PX4's is copied here. PX4 drives
  the gimbal through its gimbal manager; `TakePhoto(gimbal_pitch=...)` waits until PX4
  measures it there, and the photo's pose carries the measured pitch
  (`geometry.gimbal_view`). A check flown on a route computed from the scene's truth
  (`ros2 run wukong_mission sensor_check`, `log/sensor_check/20261204-214746` and
  `-215536`, kept), 1 m out from debris below the lip and 3 m above it:
  - at 72° down the photo shows the debris, and Claude judged the gutter to need cleaning,
    with high confidence;
  - from the true pose the down camera's points lie 0.5 cm from the true surfaces (median;
    1.0 cm at the 90th percentile), and the gutter's true line falls on the gutter in the
    photo.

  The mission does not use the new sensors yet; on the new vehicle basic and two_storey
  still score 8/8 and 26/26 (`log/eval_m2/20261204-221503`, `-215759`, kept). Gazebo renders
  the down camera at about 3 frames a second in the VM, not the 10 asked for.
- **Photos from above** (2026-12-05, step 4a; surveying from above the roof is 4b): with
  the gimbal camera, each section is photographed from above first, straight out from its
  middle, 0.7 to 2 m out and 2.7 to 4.7 m above the lip, the camera at least 60° down
  (`pathplan.above_viewpoint`), and judged with a question for that view
  (`gutter_task.ABOVE_QUESTION`); where no such viewpoint is free, from the side as before.
  - A section whose photo shows less than a third of the gutter's bottom
    (`geometry.channel_bottom_share`, the skill `knowledge/skills/channel-bottom-in-view`)
    and finds nothing is reported as partly inspected, never as clean; a level photo shows
    none of it.
  - A townhouse unit is still photographed from the side: its party walls are read on the
    wall below the gutter, which a view from above does not show.
  - `x500_wukong` is the default vehicle for the scenes (`SIM_MODEL=gz_x500_depth` for
    class A).
  - Four evaluations on the way each found a problem, now fixed (knowledge episodes of
    2026-12-05): viewpoints shifted along the eave gave views askew; a gimbal whose last
    report was late was taken as absent; photos timed out while two image streams were
    deserialised in Python, and late frames were saved as the photos; the simulated gutter
    had no back, and an upper window showed through.
  - Final evaluation (`log/eval_m2/20261205-025820`, kept): basic_below_lip, clean,
    rotated, row_end and row_middle pass; 148 of 151 judgements right; the debris below the
    lip found in 8 of 9 sections (the ninth only seen from the side), where level photos
    had found none; no photo timed out.
  - Open: in shade, the shadow of the lip and the roof on a clean gutter's bottom was taken
    for silt (basic's north gutter, 3 of 7 flights of that house); eaves measured short by
    the survey (two_storey's south, two_storey_below_lip's east, tree_front's south);
    tree_corner's gutter facing the neighbour, its south end within the spruce's margin.
- **Surveying from above the roof** (2026-12-05, step 4b), on `close_neighbours`: a
  two-storey house with a steep gable roof (40°), its ridge from the street to the back,
  so that both long gutters face gaps of 3 m wall to wall to the neighbours; tall woods
  behind the back yards, where a survey ring would go; a one-storey addition at the back
  with a gutter towards them. No drone fits in the gaps with its margins, and no ring
  goes round the house.
  - **The owner's lot**: the map may give it (`lot`, the owner draws it before takeoff;
    later a site prior). Every planned leg stays over it (`Limits.lot`: the planner keeps
    to it, `check_plan` rejects a leg that leaves it; a plan made in flight a little off it
    may only come back). The house to inspect is the building on it, however a neighbour
    joins on across the gap (`HouseTask._by_lot`). The score checks the true flight
    against it (`sim/evaluate.py`, 0.5 m allowed for the vehicle's position error).
  - **The down camera in the mission** (class A+D): a scan takes both depth cameras, and
    both cameras' frames in flight go to the voxel map; both are recorded for replay.
  - **Class A+D's climbs and descents** (OBSTACLE_AVOIDANCE.md section 3):
    straight down anywhere, flown once what it sweeps is seen free, the down camera looking
    down from its top first where it is not; straight up only in the open column or back
    up a column it came down.
  - **Discovery looks over a gable end**: from 6 m up a house with its gable end to the
    street shows a wall, too little of it to be a building, and discovery does not move
    towards what it cannot tell. It now goes back into the open column and climbs over
    what stands ahead, then moves on over the house.
  - **The roof ring**: where the high ring could not stand (off the lot, in the woods'
    margins), class A+D surveys from above the roof's edge instead: a station every 6 m,
    0.5 m inside the edge, as high as a roof look, facing out; the down camera sees the
    eave below. A station in a margin moves up to 3 m towards the ridge (the down
    camera's wider side then lies across the eave). The far side of the steep roof, behind
    the ridge, was never seen by a scan; the building's unseen cells are now capped also by
    columns the voxel map has seen free from above (frames in flight), which only steers
    the planner.
  - The scene states what can be photographed from above (`trees.expectation`,
    `expect_from: above`); a vehicle without a gimbal (`--class-a`) is excused those.
  - Offline (`sim/mission_check.py`): close_neighbours passes, both long gutters
    measured 13.6 m of 14 m, all 12 sections photographed from above, over the lot and
    clear of the woods; the other scenes as before, the townhouse rows with shorter
    flights (row_middle 308 m, was 444 m), class A+D coming straight down to the photos
    at the back. With pose errors (`--drift 0.2 --heading-drift 3`) the steep roof seen
    from a corner reads rough, and is taken for a crown: it does not pass yet.
  - In Gazebo four flights each found a problem, now fixed (knowledge episodes of
    2026-12-05 and -06): the gable end, plain and between close neighbours, was judged a
    middle unit of a row (the owner's answer now stands over the photo's, and the scene's
    gable has its front door and windows); the roof ring stopped at the back corner (a
    margin left 15 m round, the far side of the roof never looked at, unseen cells over
    the gap); four photos asked twice had no gimbal pitch. In one flight the node's ticks
    stopped for 13.7 s right after a decision and PX4 left offboard mode
    (`log/eval_m2/20261205-235629`, kept); the cause was not found, and the node now logs
    stalled ticks and long garbage collections.
  - close_neighbours passes in Gazebo (`log/eval_m2/20261206-005248`, kept): 12 of 12
    sections right, the debris in all four sections that have it found from above, the
    true flight over the lot and 3 m from every branch.
  - The first full evaluation (`log/eval_m2/20261206-010242`, kept) found two more
    problems (knowledge episodes of 2026-12-06):
    - With the down camera's stream added, gimbal photos went 5 to 10 s without a frame,
      though the node kept up: 12 of 157 were asked twice and two never taken (rotated,
      two_storey). A 6 MB frame comes in about a hundred fragments, and the photo camera
      was subscribed best effort; it now subscribes reliably when the publisher is
      (`camera.Camera._qos`).
    - tree_corner's photo was judged a townhouse middle unit (2 of its 21 Gazebo flights
      so far judged a townhouse), the rest of the house was taken for its neighbours, and
      15 problems were scored. Its neighbour is 3.5 m off, as close_neighbours' are; the
      scene now gives the owner's answer too (`site: {kind: detached}`).
  - Final evaluation (`log/eval_m2/20261206-010242`, with two_storey, rotated, tree_corner
    and tree_front flown again after those fixes in `log/eval_m2/20261206-030808`, both
    kept): 7 of 11 scenes pass (basic_below_lip, clean, close_neighbours, rotated, row_end,
    row_middle, two_storey; 4a: 5 of 10), 166 of 171 judgements right; after the fix no
    photo was asked twice (0 of 89).
  - Open:
    - the shadow in basic's shaded north gutter taken for silt (as in 4a);
    - two_storey_below_lip's garage south section 2, debris below the lip seen only from
      the side, reported partly inspected;
    - tree_corner's west gutter, facing the neighbour across the gap: its south half has
      no viewpoint (in 4a none of it had);
    - tree_front: the east end of the main south gutter, by the garage, skipped (no way
      there clear); in the first run the garage's south section 3, its viewpoint in the
      bare tree's margin, which the survey now measures whole (5 m, was 2.4 m);
    - offline with pose errors close_neighbours' steep roof still reads as a crown;
    - the 13.7 s stall of `log/eval_m2/20261205-235629`: the whole simulation paused,
      the true poses too (knowledge episode of 2026-12-06), as once more on 2026-12-06.
- **The site prior** (2026-12-06, step 5; [OBSTACLE_AVOIDANCE.md](OBSTACLE_AVOIDANCE.md),
  L0): what open data shows of the site before takeoff, as heights over 0.5 m cells in
  two layers, buildings and everything else, each cell keeping the highest surface in it
  as a lidar's surface does; with the date the data was taken, how far off its positions
  may be (2.5 m by default), and today's weather if known (`wukong_mission/prior.py`, the
  map's `prior:`). In simulation it is made from the scene, its surfaces seen straight
  down, with errors put in (`sim/prior.py`: `offset`, `trees_grown`, `missing`, `snow`);
  from the town's open lidar by `wukong_mission/lidar_prior.py` (step 6, below).
  - **Before takeoff**: snow on the site, no flight; something the prior shows in the
    open column above the takeoff point, another spot is asked for.
  - **Placed by what is measured**: each time there are new scans, afresh, every shift
    within its stated error is scored by the heights of its buildings against the points
    scanned, binned into the same cells; the shifts scoring nearly as well as the best,
    more of them where heights fit worse, say how far off it may still be. Offline, over
    80 placements of close_neighbours' prior shifted up to 2.3 m, it was 0.12 m off on
    average and 0.28 m at most; replayed from five Gazebo flights of the two prior scenes,
    none of 147 placements was further off than it claimed (0.88 m claimed on average). On
    the way, a prior was pulled half a metre towards the end of the house seen, until both
    sides were binned alike and the simulated grid's lines kept off the scene's round
    numbers; and in Gazebo a first placement from the look round alone was 0.58 m off
    claiming 0.5 m, until the tie grew with the misfit and placements started afresh
    (knowledge episode of 2026-12-06). Lining the scans up first, as the survey does, took
    seconds of the node's time at every decision: in Gazebo its vehicle status went 2 s
    stale and it landed; the scans are used as they are.
  - **Only adds caution, once placed**: its buildings but the house, and its trees, are
    no-fly zones from the survey on, with their margins grown by its error. A building
    cell measured as tall as the prior gives it is left to the zones of what was seen,
    and a building measured in part is placed by itself, its margin grown by its own
    error (in Gazebo the whole prior's 1.04 m, on a neighbour's unmeasured part, closed
    4 of the 5 viewpoints of close_neighbours_prior's east gutter). A prior said to be
    within half a metre is confirmed rather than narrowed (Codex, PR 20). Where the
    prior has a building, no tree near, and the drone measured no higher, a piece of
    what it measured lying on the building whole is that building, whatever the frozen
    rules made of it (decision 18): two offline flights with a prior held for the pilot,
    a piece of roof and a garage's walls taken for crowns closing the way home
    (knowledge episode of 2026-12-06). Unplaced, the prior adds nothing in flight.
  - Scenes: `close_neighbours_prior` (the prior 2 m off, its trees 2 m lower, the
    addition and a spruce missing), `tree_front_prior` (1.3 m off, the bare tree's
    whole crown in it), `basic_snow` (snow reported: no takeoff).
  - **A station moved over the roof faced nothing**: with a prior, close_neighbours'
    high ring station 2, with no room on the west side, was moved over the roof's back
    corner, and the roof ring took the west eave's middle as surveyed from it; 5 m of the
    eave went unmeasured. A high ring station now counts as facing the edge only if it
    stood 5 m or more out from the house (knowledge episode of 2026-12-06). Without a
    prior this also shortens two_storey's flights (391 m, was 420) and photographs all of
    tree_front's sections planned (26, was 25).
  - Offline (`sim/mission_check.py`): without a prior, basic, basic_below_lip, clean,
    close_neighbours, rotated, row_end, row_middle, tree_front, two_storey and
    two_storey_below_lip pass, tree_corner fails as on main. With an exact prior the
    scenes without trees fly exactly as without, and close_neighbours passes; tree_front
    and tree_corner fly otherwise, with their open problems (tree_front's garage south
    gutter, 3.2 m that cannot be photographed, not explained in the report;
    tree_corner's west gutter's south end). close_neighbours_prior (12 of 12 from
    above), tree_front_prior and basic_snow (no takeoff) pass. `mission_check.py --prior
    JSON` flies any scene with a prior made with those errors.
  - Gazebo, the final code (`log/eval_m2/20261206-225721`, kept): close_neighbours_prior
    12 of 12, all photographed from above, the true flight over the lot;
    tree_front_prior 26 of 26. Before Codex's review (`20261206-214128`, kept): the
    same, but for one clean section of close_neighbours_prior judged to need cleaning.
    Earlier code:
    close_neighbours_prior 12 of 12 (`20261206-160703`), basic_snow stayed on the
    ground. Flown again without a prior after the roof ring's fix: close_neighbours 12 of
    12, two_storey and two_storey_below_lip 26 of 26 (`20261206-171648`); tree_front 25
    of 25 right, the 3.2 m of the garage's south gutter that cannot be photographed not
    explained (`20261206-160703`); tree_corner 23 of 24, the west gutter's south end, as
    on main. Five flights ended for other reasons and were flown again: the computer
    paused (the whole simulation, 7.7 and 5.2 s), PX4 started without ekf2's data, a
    photo was judged a townhouse middle unit, and a photo-planning decision took over
    30 s, Mission's limit, so no photo was taken.
  - Open: the photo-planning decision on big houses takes 10 to 30 s in Gazebo (since
    handled, next item); the model's judgement of a clean gutter in shade or texture; a
    prior from real lidar (step 6).
- **The survey's last decision in time** (2026-12-07): lining the scans up, measuring
  the eaves and planning the photos took 2 to 5 s in Gazebo until the down camera
  doubled the scans lined up (about 46), then 10 to 24 s, once 30.1 s, over Mission's
  limit: no photo was taken (two_storey_below_lip). Two costs had grown. Lining each scan
  up with all the others made their planes afresh every time, a cost growing with the
  square of the scans; the planes now come from sums kept over all the scans, one scan's
  taken away (`register._Together`), the same planes. Checking the photos' routes
  measured the gap from every sample to every voxel around it, nearly all seen free;
  only voxels not seen free are measured now (`VoxelMap.first_blocked`), the same
  answers. A voxel whose points lie in a row is no longer taken for a plane by rounding.
  Replayed offline the decision takes 3.5 to 5.2 s, was 9.1 to 11.6 s. In Gazebo it took
  6.9 to 10.7 s (`20261207-133028`, `-141258`), 9.6 to 30.1 s on 2026-12-06 in the
  same four scenes; the slowest decision of any of those flights took 13.7 s. Every
  decision now logs its thread's processor time and the node's other threads': beside
  Gazebo the same work costs about twice the processor time, and the thread waits about
  a third longer for the others (knowledge episode of 2026-12-07). Open: time it on the
  companion computer. Separately, 4 of the 15 flights that day ended on lost vehicle
  state, PX4's status over 2 s old, in two of them with the node stalled 0.5 to 1.7 s
  while no decision ran; 10 flights had ended so since 2026-12-01. An environment fault
  to look into: after such a stop the status kept arriving about 2 s apart (since found,
  next item).
- **Lost vehicle state, found** (2026-12-07): PX4 sent its status every 0.5 s of its own
  time throughout (its log); the simulation ran at 0.24 to 0.37 of real time for seconds
  at a stretch, so a status came every 2 s of wall time while positions still came every
  0.1 s, and the node, judging both by wall time, took the status for lost. The front
  colour camera rendered 1920 x 1080 at 30 frames a second for photos only; at 5 the
  simulation keeps real time on the ground (0.82 before). The status is now judged by
  PX4's own time as the positions tell it (`px4_link.Px4Time`). Once, the VM's disk
  stopped 30 s (a lost NVMe interrupt, `journalctl -k`), and the node with it: left to
  the VM's settings, the owner's to change (DEV_SETUP.md). Six flights after: no stale
  status, the simulation at 0.79 of real time at its slowest. Of 12 more, one stopped,
  when the whole machine stalled for 9 s and the node got no tick for 2.2 s
  (`20261207-192639/rotated`; the cause of the stall not known). Every flight now logs how
  PX4's messages came and how fast its time ran; the evaluation records the machine's
  stalls (knowledge episode of 2026-12-07).
- **A decision that never returned** (2026-12-07): in two_storey_below_lip a decision
  between the gutter photos hung; Mission went home after 30 s. `explore.sloped` placed a
  level start past its slope's end, the leg after it turned back and asked for one of
  its own, and the route grew without end. A level start now lies inside its leg; the
  node logs where a decision's thread is when Mission stops waiting (knowledge episode of
  2026-12-07). Open, separately: in tree_front_prior the site prior, placed again 0.5 m
  further west, brought the trees' no-fly zone within the way home already planned, and
  the mission stopped (`20261207-160712`; since found, below).
- **The overview, from further back and turned both ways** (2026-12-07): a house as
  tall as the drone was photographed where the drone had found it, 3 m on from the
  takeoff point, and two_storey was judged one storey 12 times in 31. The overview now
  always comes back into the column above the takeoff point and goes down until the
  picture's bottom meets the ground a metre in front of the house (`HouseTask._overview`),
  and from there takes three photos, straight at the house and turned 59° left and right
  (`overview_shots`), so that a house wider than one picture and what lies beyond its
  ends show; the ruler is drawn on each, the red line on the straight one
  (`classify._ClassifyHouse`). Turned aside, the photos made close_neighbours' side walls
  seem to meet the house's corners, the 3 m gaps hidden behind them: judged a townhouse
  in every ask; one sentence in the prompt on what the viewpoint cannot show made it
  detached in 6 of 6, the other scenes' judgements and unit boundaries unchanged
  (knowledge episode of 2026-12-07). In Gazebo (`20261207-180531`) every overview was
  taken above the takeoff point, 2.5 to 3.3 m up; six of seven scenes pass,
  two_storey_below_lip fails as before (the porch eave not found, one section seen too
  shallow). With the sentence (`20261207-192639`, `-195928`): close_neighbours judged
  detached in one flight and a townhouse in the other, the owner's answer then standing,
  its photos judged detached in 30 asks after; an answer from the server's fallback
  model is now logged (`llm.parse`). close_neighbours and rotated pass; tree_corner fails
  on its open problems; one rotated flight stopped when the whole machine stalled for
  9 s (DEV_SETUP.md), flown again.
- **A margin measured, not rounded to cells** (2026-12-07): the tree_front_prior stop
  above. Placed again, the prior's crown moved 0.5 m west and its margin grew to 3.81 m;
  Mission's check then refused the way home's last leg, 4.47 m from the crown, and every
  other way home, and the drone landed where it was. The check grew a height field by
  whole cells, a point up to a cell's diagonal (0.7 m) beyond the margin counting as
  within. It now measures (`skills.Within`); planning keeps the cells' slack. Replayed,
  that decision's plan passes the check. Offline, nine scenes fly exactly as before; in
  five a leg refused before passes and the plans differ after it, and tree_front_prior
  then measures the garage's south gutter behind the tree short and leaves its 3.2 m that
  no viewpoint shows out of the report, the open problem of that gutter (knowledge
  episode of 2026-12-07). In Gazebo (`20261207-210725`) tree_front_prior flew to the end
  twice, 25 of 25 judged right, the garage gutter's 3.2 m left out of the report both
  times; close_neighbours_prior stopped when the whole machine stalled again, 45 tasks
  running at once, and the evaluation now notes which tasks they are
  (`sim/system_sampler.py`). Next: report the part of an eave that was not measured.
- **A gutter past its eave as measured** (2026-12-08): behind tree_front's tree the
  garage's south gutter was measured 2.6 m long from its corner; its west part, up to the
  house's wall, was in no eave and the report said nothing of it (20 of the 37
  tree_front and tree_front_prior flights kept since 2026-12-01). There the survey had
  not seen 1.4 m of the roof, then 0.8 m of it at the eave's height: the eave ended where
  the data did. Each end is now followed along the eave's line (`heightmap.runs_on`):
  where the roof goes on at the eave's height, on the line or just inside it, or is
  unseen for up to 2 m between pieces of it, the gutter may go on. A run of 1 m or more is
  set aside as a part "past its west end", not measured and so not inspected, less what
  the segments reported reach past the end, and the report says so
  (`inspection.unmeasured_parts`; not in a townhouse row). Segments set
  aside are listed as "Not inspected", no longer as "Could not tell". Replayed, the
  Gazebo flight `20261207-210725/tree_front_prior` sets aside 2.4 m and scores 26 of 26
  with no problem; eight other Gazebo flights replay with no part set aside and the same
  scores. Offline every plan is as before, tree_front_prior passes, tree_corner fails as
  before. In Gazebo (`20261208-112333`) tree_front_prior passes, 26 of 26, its report
  naming 2.6 m of the garage gutter not measured; tree_front names that gutter's 2.4 m
  and judges 25 of 25 right, but fails on the house's south gutter, whose eave was
  measured 2.8 m short of its corner and its east 2.55 m not photographed (the open
  problem above). There just inside the edge only the ground under the overhang was
  seen; the edge itself was, on the line, so the line's own cell now counts too, and
  replayed the report names that part as well (3.0 m). Photographing such a part, rather
  than reporting it, is open (knowledge episode of 2026-12-08).
- **Photographing a gutter past its eave as measured** (2026-12-08): the part named
  above was in no segment, so it never got a viewpoint, however clear the view. Each
  eave is now carried on past its measured ends by that run, when it is 1 m or more,
  before the photos are planned (`inspection.lengthened`; not in a townhouse row). The
  plan photographs the stretch like the rest or sets it aside segment by segment. A run
  stops at another eave at about the same height: where that eave's line crosses it (a
  corner; in tree_front the walk went 0.3 m past it, on an edge spread by scans not
  quite lined up), or at that eave's near end along the same line. The report's
  separate parts are gone. A segment set aside now gives its eave's height, as a photo
  does: carried on to the house's wall, the garage's gutter lies, seen from above, along
  the house's, and the evaluation took a set-aside segment's 0.3 m past the corner for
  the house's gutter (`20261208-153131`, tree_front_prior). Replayed, tree_front's
  `20261208-112333` flight plans the house's south gutter up to its corner, the last of
  5 segments photographed from the side. Fourteen other Gazebo flights
  replay with no decision different. Offline every flight is as before but
  tree_front_prior's, whose garage gutter is carried on 2.6 m, and it passes; tree_corner
  fails as before. In Gazebo (`20261208-153131`, `-161138`, `-164020`) tree_front
  passes all three times, 26 of 26, the last with the garage's gutter carried on 2.6 m
  and set aside. tree_front_prior once scores 25 of 25, rescored with the height. Once
  it misses 1.05 m of the garage's north gutter, whose eave was measured 14.6 degrees
  askew (2 of 22 flights since 2026-12-05; open). Once it stops during the survey, before any
  eave was measured, on a leg 4.5 m from a bare crown. The house's front eave was not
  measured short in these flights (knowledge episode of 2026-12-08). Next: the site
  prior from the town's open lidar (step 6).
- **The site prior from the town's open lidar** (2026-12-08, step 6, its first half):
  `wukong_mission/lidar_prior.py` (`ros2 run wukong_mission lidar_prior TILE.laz ... --at
  LAT,LON --out DIR`) reads the points round the takeoff point from the tiles of one
  survey (LAS or LAZ, COPC or not; laspy and lazrs, `scripts/setup/05_python_deps.sh`)
  and writes the site prior and the map's `prior:` section. Buildings are the points
  classified so; trees and the rest every other point 0.5 m or more over the ground
  under it, but noise and water: in the 2023 tiles trees are unclassified with cars,
  fences and wires, and the lawn's returns too, lower. A cloud with no buildings
  classified is refused (the 2018 one): its house would be a tree. The date is the
  points' own (GPS time): the tiles' names are a month off. The UTM grid is turned into
  the local frame by its own north at the takeoff point (about a degree from true north
  in southern Ontario); its datum and the satellite fix's differ by about a metre, not
  corrected but counted: `position_error` 3.5 m by default (2.5 m for the fix). The
  owner's site, read into `private/` (never committed), shows what PLAN said of it: close
  neighbours on both long sides, the woods behind, the spruce at the front corner over
  the eave; next to the house's walls only low things (shrubs, fences) and that spruce
  are unclassified, so no rule was needed to keep its gutters clear of tree margins.
  - **Placed by another survey**: the 2023 prior, placed by the 2018 survey's points as
    if the drone had measured them, lies where it was given (0.00 m, within 0.60 m,
    heights 0.41 m apart on average over 1576 m^2 of buildings); shifted by up to 2.6 m,
    12 times, it was found 0.04 to 0.18 m off, claiming 0.60 to 0.81 m (knowledge
    episode of 2026-12-08). Not yet the drone's own scans of it (M6).
  - **Placing it in time**: 160 x 160 cells, 3.5 m off, a placement took 0.4 s of the
    decision thread and placing each building by itself 0.2 s more, 8 times the
    simulated priors', at every survey decision. `prior.place` now takes the blocks'
    highest points once for each of the q x q phases of a shift, not once a shift, and
    only over the cells some shift puts a point in: 9 times faster, the same placements
    to the last digit over 345 cases (simulated priors and the lidar prior, parts of
    them, other parameters).
  - Next: a private scene of the owner's house (step 6's second half), flown with this
    prior.
- **Taking off from a driveway** (2026-12-08, step 6, its second half begun): the private
  scene of the owner's house (`private/`, made from the lot survey and the 2023 lidar,
  which it matches to 0.06 m in median roof height), flown offline from the front
  driveway, where the owner will take off. No spot on the lot has the 3.5 m open column
  the drone asked for (the widest is under crowns; the lawn has 3 m); on the driveway's
  lawn side nothing taller than a person stands within 2.9 m. Every rule that met a
  narrower column closed it in turn (knowledge episode of 2026-12-08):
  - the site gives the column's radius (the map's `takeoff: open_column_radius`; 2.5 m
    there), 3.5 m by default;
  - where the drone's body is wholly inside the column, a no-fly zone counts only by its
    part inside it, in the plan check and the planner; a leg across the column's edge is
    checked in two parts, as the planner checks each point: out of the column from the
    edge on, no nearer a zone than there, and into it (the way home) no nearer than the
    nearer of its ends;
  - the prior's trees and the rest count from 2.5 m (a car parked on the driveway in the
    2023 lidar refused the spot, and with the shrubs round it closed everything within
    5 m up to 7 m), and its cells inside the column are no zone.
  The 14 scenes fly offline exactly as before. A public scene, `driveway` (two_storey's
  house, the takeoff point at the street end of its driveway between two crowns 2.8 and
  3.0 m off, a prior with a parked car), is refused with 3.5 m and passes with 2.5 m
  offline (26 photos, as two_storey); in Gazebo it passed once (31/31 segments right,
  `log/eval_m2/20261208-233852`) and once missed 6.65 m of the main east gutter above the
  garage, as two_storey has before (`log/eval_m2/20261208-232031`). In the column the
  truth check counts only the branches reaching into it, with the whole tree margin,
  while the drone's body, 1.0 m, not the planning reach, is inside it: Gazebo's position
  drifted 1.3 m from its axis. The owner's scene now gets past
  takeoff, the overview photo and the house type and surveys from above the roof (6
  stations, 3 of 9 eaves, 4 photos, nothing too close); its long sides are the next
  problem: the house is 13 m wide with its overhangs on a 15 m lot, so they are only
  reached from above.
- **Leaving a narrow column** (2026-12-09, step 6): from the owner's driveway every way
  out of the 2.5 m column was refused as not seen free. Looking along a way, the depth
  frame (73° wide) leaves the body's front corners unseen for about 2 m, and there they
  are past the column's edge. When a look along the way has not freed it, the drone now
  looks at what first blocks it, once from each spot, if that is space not seen at all,
  out of the frame along the way and within the frame looking at it
  (`HouseTask._look_at_block`, `VoxelMap.blocking`). `driveway` then reaches the four
  high ring stations it skipped (its `skipped_stations` had blamed the west crown), and
  the main block's east eave over the garage, 13 m from the high ring and with no roof
  station over it now, came out as two pieces 4.6 m apart, the gutter between them
  missed: coverage that had come from skipped stations. Two pieces of an eave on one
  line at one height, up to 10 m apart, are now one where nothing seen between them says
  otherwise (`heightmap._join_hidden`). Offline 13 scenes fly exactly as before, row_end
  reaches a station it skipped and passes, driveway passes (26 photos, 551 m flown
  instead of 655). In Gazebo (`log/eval_m2/20261209-122845`, `-132756`) driveway skips
  no station. Its east eave came out in two pieces once more, on one row between them
  only the garage's ridge seen under the overhang: `runs_on` now walks across something
  lower for up to 0.6 m when the roof is seen again past it, and the next run measured
  the eave whole, 10.3 m (on main 6.65 m of its gutter was missed in one of two runs).
  Both runs still fail, on the porch's gutter (4 m and 1.05 m missed): on main a roof
  ring station stood over the porch only because high ring stations had been skipped,
  and the low ring station in front of it falls in the west crown. The owner's
  private scene, rebuilt to the lidar's roofs (it had not been: the prior's placement
  claimed up to 3.4 m, and its zones grown by that closed the way home), now surveys from
  above the roof and flies home with no hold and nothing too close: 7 stations, 3 of the
  house's eaves, 3 photos, 7 segments skipped for want of a safe viewpoint. Next: a
  survey that looks where it has not seen yet (the porch), then those segments, the
  long sides on the narrow lot (knowledge episodes of 2026-12-09).
- **Looking where nothing past the edge was seen** (2026-12-09, step 6): on driveway the
  porch's gutter was missed in Gazebo, its east half between the low ring stations'
  frames (the one in front of it in the west crown's margin); on main a roof ring
  station had stood over it only because high ring stations were skipped. After the low
  ring, class A+D now goes above the roof again where, along at least 1 m of the
  building's outline, no point and no ray was seen past it (`heightmap.unseen_edges`,
  `unseen_stretches`, `HouseTask._edge_stations`), one station every 6 m at most, as the
  roof ring's. Offline 13 public scenes fly exactly as before; tree_front and
  tree_front_prior add one to two stations and pass, their low gutters measured longer
  (the porch 3.8 m of 4, the garage's south gutter 5.0 m instead of 2.6); the owner's
  scene adds five, its north-west eave measured 7.0 m instead of 4.3, one more segment
  without a safe viewpoint. In Gazebo (`log/eval_m2/20261209-150158`,
  `-153449`) driveway passes twice, 27 of 27 and 26 of 26 right, one station above the
  porch each time (its gutter 3.8 and 3.6 m), and tree_front_prior passes, 26 of 26, with
  two. In one driveway run the east eave came out in two pieces again, the second bent
  0.9 m inwards at its end and so not joined; its gutter was photographed whole all the
  same. Next: that bend, and the owner's long sides.
- **A short piece of an eave squared up** (2026-12-09, step 6): that bend was 0.8 m of the
  east eave by its corner, fitted 18 deg off the house from a few edge cells and
  extended along that. Before pieces are merged and joined, a piece shorter than 5 m
  within 25 deg of the house's square, given by its eaves at least 5 m long when they are
  square to each other, is now turned to it about its middle (`heightmap._square_up`).
  The Gazebo run, replayed to the end of its survey, gives one east eave, 10.4 m square
  to the house, instead of 3.7 m and 2.9 m; the other run's is unchanged. Offline 15 of
  16 scenes fly exactly as before; tree_corner's east eave, two pieces on main, one 11
  deg off, is one and photographed whole (the scene still fails on its west gutter).
  In Gazebo (`log/eval_m2/20261209-183909`) driveway passes, 26 of 26, and tree_corner's
  east eave is whole, 10.4 m; tree_corner fails, 23 of 25, on its west gutter by the tree
  and the south gutter's west end, as in every run since 12-06. Next: the owner's long
  sides.
- **A long side on a narrow lot** (2026-12-09, step 6): offline the owner's scene skipped
  8 segments for want of a safe viewpoint, among them the middle of one long gutter and
  the whole of the other as measured. Replayed, every view from above was closed: on one
  side the lot's line lies 0.55 m past the gutter as measured, so every viewpoint 0.7 m
  out was off the lot; on the other the neighbour's gable end and a chimney on it kept
  the site prior's margins, the chimney the trees' (Ontario's lidar leaves chimneys
  unclassified, with trees), grown by the prior's error of 1.6 m. Where nothing 0.7 to
  2 m out and 2.7 to 4.7 m up is free, a view from above is now also looked for 0.2 and
  0.45 m out and up to 7.7 m above the lip, lowest first (`pathplan.above_viewpoint`).
  Offline the owner's scene photographs 10 segments and skips 1; one long gutter is
  photographed whole, and of the other 3.1 m is missed instead of 10.5, the part whose
  roof was never seen (the survey's next problem: the front of that wing, by the
  spruce). Six public scenes take 2 to 4 more photos from above, of low gutters beside
  the taller block that were photographed from the side; the verdicts are main's. In
  Gazebo (`log/eval_m2/20261209-212420`) two_storey and tree_front pass, 26 of 26 each,
  a low gutter seen from 0.2 m out and 5.2 m up with its whole bottom in view.
  `scripts/sim.sh` now flies a scene generated elsewhere as it is, so the owner's scene
  was flown in Gazebo for the first time. Once the virtual machine paused whole (7.4 s)
  and PX4 left offboard mode; once a scan that had timed out ended as the decision after
  it waited, and its answer was taken for the decision's: the node failed. A scan's late
  answer is now dropped, as a photo's has been (`Mission.scan_pending`). Flown again
  (`log/eval_m2/20261209-220132`), the survey's way home from the back corner was refused
  within 4.5 m of what was taken for a bare crown, and it landed with no photo. A photo
  from 7.7 m up, 0.2 m out, of basic_below_lip's debris below the lip
  (`sensor_check --view-out 0.2 --view-above 7.7`) showed it plainly and was judged to
  need cleaning. Next: the owner's scene in Gazebo, that way home first, then the front
  of the north-west wing, whose roof the survey never saw.
- **Stepped out of a margin onto the planner's slack** (2026-12-09, step 6): that way
  home, replayed. At the back corner of the roof a scan saw the neighbour's gable end in
  pieces, taken for a bare crown (decision 18), 3.1 m off; the drone stepped 2 m out of
  its 4.5 m margin, to where the planner's grid ends (it keeps up to a cell's diagonal
  more than the margin, which the check measures since 2026-12-07). The trail home led
  back into the margin; the straight leg to the trail's point before the corner was
  seen free and passed the check, but the planner refused it, and its ways round crossed
  roof never looked at. A way round a trail leg now tries the straight leg first, on the
  same terms (`HouseTask._rejoin`). Replayed, the plan passes the check; all 16 scenes
  offline decide as before. Flown again in Gazebo (`log/eval_m2/20261209-233355`), the
  owner's scene went through for the first time, 10 photos, 12 of 15 reported segments
  right, both long gutters judged right where photographed; its decisions replay the
  same on main (it backed out 1.2 m higher, where the planner's way home was seen free).
  Its three wrong answers: the pavilion's gable end, its rake at 8 deg taken for an
  eave, reported as not inspected (twice), and 2.1 m of the north-west gutter, with
  debris, skipped for want of a viewpoint. Not reported, as before: the north-west
  wing's front by the spruce, the two short gutters inside the valley between the wings,
  the cross gable's and the canopy's short gutters, the pavilion's north-west gutter.
  Next: the owner's scene, the front by the spruce.
- **A gutter that runs under a crown** (2026-12-10, step 6): the front of the owner's
  north-west wing, replayed from the flight that went through
  (`log/eval_m2/20261209-233355`). The wing's long gutter is 17.5 m; the survey measured
  its eave 13.9 m, ending 3.5 m short of the corner, where the spruce's crown hangs over
  the roof. Past that end lay 1.8 m that neither depth camera could see from outside the
  crown's margin, then the crown. The walk on past an eave's measured end
  (`heightmap.runs_on`) stopped at anything higher than the eave, as at a taller part of
  the house, so the gutter under the crown was in neither the plan nor the report. What
  was seen that is not a building (the rest, and the bare crowns filled out to their
  outline: `HouseTask._over`), standing higher than the eave over its line, now hides the
  eave: the walk goes on under it, within the house's rectangle as measured, and not past
  another eave's line crossing at the end or just behind it (without that, tree_corner's
  west eave ran 2.4 m past its corner under the spruce: the rectangle holds the porch).
  Replayed, the gutter is carried 4.4 m on, all of it hidden, 0.9 m past the corner; the
  last three of its 7 segments, 10.4 to 18.3 m, are set aside for want of a safe
  viewpoint, which covers the 3.5 m no drone can photograph, and 8.3 to 10.4 m, set aside
  in the flight, is photographed. All 16 scenes offline decide and score as on main; none
  takes the walk under a crown (offline the owner's eave is measured 7.0 m and does not
  reach it). In Gazebo the owner's scene was flown with it five times. Once the
  simulation did not start, and once it ran at a fifteenth of real time for 4 s, the node
  lost the vehicle's state and landed. Once discovery fitted the house's rectangle 84 deg
  off round the front seen so far, the takeoff point inside one end, and the overview
  faced away from the house (`log/eval_m2/20261210-132326`). Once, at the high ring's
  back corner, a scan saw the neighbour's gable end, again taken for a bare crown,
  between the drone and its trail: the way back along the trail came within its margin,
  and no level step of up to 4.75 m was clear of the margins of the house, the trees, the
  crown and the lot's edge, so every plan was refused and the drone held
  (`log/eval_m2/20261210-132743`). Once it went through (`log/eval_m2/20261210-143142`):
  11 photos, 12 of 15 reported segments right. Two of the high ring's back stations were
  skipped there, their goals within the margins of the neighbour's back (a building seen
  at one, taken for a bare crown at the other). The north-west eave was measured 4.8 m,
  with 9 m of roof not seen between its end and the crown, and the walk stopped after
  2 m, as it should. In both, the scene's neighbour stands 1.5 to 3 m past the site prior's
  outline at its back. Next: the owner's scene, the neighbour's back at the back corner
  (which of the scene and the prior is right there, then the stations and the way out of
  a margin), then discovery's rectangle round the front.
- **The scene was wrong at the back corner, not the prior** (2026-12-10, step 6): the
  owner's scene, drawn by hand from the site's lidar, against that lidar. It had three
  errors there, and the prior was right each time. The neighbour's back, one 8 m box,
  stood 2 to 3 m past the lidar's building points at both its back corners (the lidar
  shows it narrowing to 7.5 m, then to 4.5 m at its far end). The back-yard tree's crown
  stood 3.5 m nearer the house than anything over 2 m the lidar sees behind it: that was
  the bare crown whose 4.5 m margin took in the trail home in
  `log/eval_m2/20261210-132743`. The pavilion was drawn 0.5 to 0.75 m too large each way.
  All three are corrected in the private scene. Such errors are now found before a
  flight: `sim/scene_check.py` places the site's prior where its buildings agree best
  with the scene's, within the prior's position error, and measures each building block
  and tree of the scene by its area more than 1 m from anything the lidar sees standing
  1 m or higher; over 2 m^2, the object is not the site's and the check fails. Before the
  corrections the neighbour's back had 7.2 m^2 of it, the crown 4.8 m^2, the pavilion
  3.2 m^2; nothing drawn to the lidar had more than 1.2 m^2 (a roof drawn to its edge
  stands half a metre past the lidar's building points, a tree grown since a little
  more). It also lists what the lidar sees standing that no part of the scene comes near,
  nearest the target first, for the modeller to judge: on the owner's site mostly bushes,
  cars and the edges of crowns, and one thing 12 m^2 and 6 m high by the neighbour's
  garage, not drawn yet. Its tests use close_neighbours with a prior moved, with pieces
  left out, and with a fence and a shed added. In Gazebo, flown with only the neighbour's
  back corrected, the drone came home from the back corner with no photo, its way within
  the crown's margin. With the crown moved, three of four flights went through with no
  hold and no way refused at the back corner: 14 of 17 and 13 of 17 reported segments
  right before the pavilion was corrected, and 10 of 12 after
  (`log/eval_m2/20261210-185712`), both long gutters right in every segment. The two
  wrong are the pavilion's gable end taken for an eave (its rake at 8 deg), reported as
  not inspected. The pavilion's own short gutters, now drawn to its outline, have no
  viewpoint 2 m from the buildings, like the valley's, the cross gable's and the canopy's;
  none is reported. High ring station 1 was skipped, its goal between the roof's edge and
  the neighbour's gable end 2.7 m off, seen in pieces and taken for a bare crown
  (decision 18); no margin, a building's or a crown's, leaves room there, and the long
  gutter on that side was right in all 6 segments. The way out of a margin was not met
  again; when no level step clears every margin the drone still holds and lands where it
  is (L5). The fourth flight (`log/eval_m2/20261210-190608`) is discovery's rectangle
  round the front, as in `log/eval_m2/20261210-132326`: the overview faced away from the
  house, which was not judged, and it landed with no photo. Next: discovery's rectangle
  round the front.
- **Discovery seen round a corner** (2026-12-10, step 6): discovery's rectangle round the
  front, replayed from the flights where it went wrong (`log/eval_m2/20261210-132326`,
  `-190608`). From the driveway the first look sees the owner's house round its nearest
  corner only, about 45 m^2 of it: two walls and the edge of the view, nearly a right
  triangle. Its smallest bounding rectangle lies along the walls or along the view's
  edge at nearly the same area (108.9 and 108.6 m^2; a right triangle's two are equal),
  and noise chose. Twice in the last ten flights the rectangle lay 38 to 44 deg off the
  walls, the takeoff point inside it and its "front" a side 0.5 m away: the overview
  photos faced away from the house, which was not judged; once more it went through,
  judged with low confidence. Where the area leaves the angle open (the smallest area at
  least 20 deg from the smallest is at most 5 per cent larger), the outline beside ground
  seen, where the walls are, now chooses between the two (`geometry._best_angle`,
  `heightmap._beside_ground`); the rest of the outline may only be where the view ended.
  It only chooses: seen from the takeoff point the walls lay 5 to 6 deg off their true
  line, and left to set the angle they turned the rectangle that much off later in the
  flight too, where the area alone keeps it within 2 deg. Replayed, all four recorded
  discoveries of the owner's scene lie along the walls (39 to 63 deg, the walls at 45.5)
  and aim the overview at the front 2 m from the takeoff point; in the flight that had it
  right none of its 17 fits changes. Offline 16 of 17 scenes decide exactly as on
  main. In tree_corner one fit during the survey, 55 deg off the walls on main, lies along
  them: two high ring stations are no longer skipped, and then the south gutter's stretch
  by the columnar tree has no safe way to its viewpoint, as in every Gazebo flight of that
  scene since 12-06; it fails on both. In Gazebo the owner's scene was flown twice, and
  discovery faced the house both times. Once (`log/eval_m2/20261210-234640`) the area
  alone gave 84 deg, as in `-132326`, and the walls 42: the house was judged and surveyed.
  At the back corner the prior was placed again, 0.5 m further west and within 1.75 m,
  and a neighbour's chimney, which the lidar does not class as a building and which so
  keeps a tree's margin, 4.75 m, came within 4.3 m of the trail home already flown; with
  no other way seen free the survey ended and it landed with no photo. The other went
  through (`log/eval_m2/20261210-233744`): 13 of 17 reported segments right, both long
  gutters right in every segment; wrong were the pavilion's gable end, as before, and a
  short eave measured 2.2 m long at 7.2 m over the south-east gutter, carried on 3 m and
  judged unclear (that flight replays the same on main). Next: the way home closed when
  the prior is placed again and a margin moves over the trail already flown.
- **Margins that move over the trail** (2026-12-11, step 6): the way home closed in
  `log/eval_m2/20261210-234640`. The site prior is placed afresh at every decision, and
  its stated error, the spread of the shifts that fit nearly as well, grew as more of the
  site was measured where heights fit worse (1.37 m by 68 m^2 of buildings, 1.75 m by
  249 m^2, heights 0.7 m apart on average) while it moved 0.5 m west. A neighbour's
  chimney, which the lidar classes with the rest and which so keeps a tree's margin, 3 m
  and the error, came 4.3 m from a leg flown, inside its 4.75 m. Replayed, the decision at
  the eighth roof ring station had no planned way home class A may fly (its climb not
  seen free) and went back along the trail round the house; that leg failed, and the
  ways round it crossed the margin of a bare crown by the takeoff point or of the same
  chimney. Now a leg along the path flown, all of it within 0.1 m, is not held to the
  prior's zones, only to those of what was seen (`check_plan(..., flown=)`,
  `HeightField.prior`; `Mission.flown` keeps every takeoff and go-to reached, and
  `HouseTask.trail` holds the same points). Each placement holds as it claims, so a leg
  clear of the prior where it lay then is clear of it wherever both say it may lie; and
  the drone has been there. What was seen since still counts on every leg (row_end,
  2026-11-30). Replayed, that decision's plan passes the check with the trail and fails
  without it, as it did. Offline the six scenes with a prior decide exactly as on main,
  and the other eleven have no zone the rule touches. In Gazebo the owner's scene was
  flown twice. `log/eval_m2/20261211-104054` went through, 10 of 12 reported segments
  right (wrong: the pavilion's gable end, as before), and twice its way home went back
  along the same leg past the chimney, inside the prior's margin (4.93 m, later 4.60 m):
  main's check refuses those plans, and Mission took them by the points it had flown. In `-102922` no plan needed the rule (main's code replays it the same): the west
  end of the house's own roof was taken for a bare crown by the frozen rules (decision
  18), filled to 7.8 m, its 4.5 m margin left the edge ring's west stations no place to
  stand, and the ring went first to a station 109 deg round, where its one turn ended:
  only the south-east eave was found. Also fixed: three public functions without full
  type annotations (from PRs 34 and 35), which made `scripts/check.sh` fail on main.
  Next: all 13 problems of the flight that went through are stretches of gutter no
  viewpoint can photograph (in the valley between the wings, on the pavilion and the
  canopy, the north-west gutter's far end), which the report leaves out instead of
  saying they could not be inspected.
- **Pieces of eave left out** (2026-12-11, step 6): the 13 problems of
  `log/eval_m2/20261211-104054` were not what the entry above says. Since 12-10 the
  scene's truth had marked every gutter of the owner's house as one no viewpoint can
  photograph: one block of the private scene was drawn 0 m wide, its walls gave the mesh
  triangles with no area, and `raycast.mesh_distance` put every point inside them, 0 m
  away (so `sim/mission_check.py` also said every leg passed 0.0 m from the house). It
  now measures such a triangle by its edges; no other scene has one. Scored on the
  corrected truth that flight is 10 of 12 right with 23 problems, most of them gutters
  that can be photographed and were never measured. Where a taller block crosses an
  eave, the generator gave a gutter only to the longer stretch outside it; now every
  stretch of 0.5 m or more has one (`sim/buildings._outside_stretches`; the public scenes
  are generated byte for byte as before, the owner's two scenes gain three short
  gutters). On the drone's side `eave_lines` keeps lines from 2 m (from 3 m unless the
  roof is seen to rise behind them), and replayed, 8 of the 11 lines found were dropped,
  among them the corners between the wings, 1.8 m wide, their cells turning three ways,
  and the pavilion's two eaves, its roof rising 0.04 m where 0.08 m is asked. Now what is
  left of the roof's lower edge past the eaves planned is grouped into pieces
  (`heightmap.eave_pieces`: by touching and height, not by the way they face; not where
  the roof falls away behind, as at a gable's apex; not where the air over it was not
  seen free, below). Their straight parts from 0.5 m are short eaves
  (`heightmap.short_eaves`, squared to the house), photographed as the others; what is
  left is reported as not inspected, by side and height, with its cells
  (`HouseTask._eave_pieces`, scored by `evaluate.along_edge`). Not for a unit of a row,
  nor when only some sides were asked for. Replayed, `-104054` photographs 16 segments
  where it photographed 10, with six short eaves, all along gutters, and reports 2
  pieces, over the canopy and on the cross block's south-west gutter. Offline the public
  scenes have no piece but in a row's units, where pieces are not looked for, and decide
  as on main. In Gazebo the owner's scene was flown three times, without its site prior
  (the scene was generated again without it: see the next entry). Twice
  (`-151007`, `-154116`) the survey ended at high ring station 1 and it landed with no
  photo: the back yard's bare trees, seen whole only from high ring station 0, put it
  within their margin, and a piece of the neighbour's roof taken for a bare crown
  (decision 18) closed the way back out; main's code replays both flights the same.
  `-151521` went through, 17 of 27 reported segments right, 22
  problems: three gutters in the corners between the wings were measured as short eaves
  and scored right (a fourth, 2.5 m, was not photographed), the pavilion's south-east
  gutter was right, and its north-west gutter was set aside with no safe viewpoint, and
  said so. Its report also had a piece 4.3 m up where no gutter hangs: the down camera
  at a roof ring station had seen under the eave between the wings to the wall, and the
  roof over it, 6.3 m up, was never in the survey's scans. A piece is now kept only
  where the air over at least half its cells was seen free from 2 m above them down to
  within 0.6 m (the voxel map, `clear_below`): over that piece's cells in none of 11,
  over every other piece's of both flights in all, and of that flight's 202 eave cells
  only those 11 failed. Replayed, that piece is gone and nothing else changes; `-104054`
  replays as without the test. Also in `-151521`: two eaves measured 7.5 and 7.1 m up
  over the south-east gutter, 3 cells each, carried on to 5.2 and 5.6 m and judged
  where no gutter is (5 wrong rows, as in `-233744`), and PX4's landing drifted 1.3 m
  north and passed 2.2 m from the tree by the driveway (margin 3 m). Next: high ring
  station 1, where the survey ended in 2 of these 3 flights.
- **Still before landing** (2026-12-11, step 6): the three flights of the entry above
  flew without the owner's site prior. The private scene is made by its own script,
  which puts the prior from the town's lidar beside the map; generated again with
  `sim/scenario.py` alone after the generator changed, the scene lost it, as
  `scripts/sim.sh` warns, and no flight said so. `sim/scenario.py` now says when it
  removes a prior. What ended those two surveys: the back yard's trees, a bare crown
  filled out to its outline 16.9 m up, were seen whole only once the drone stood at high
  ring station 0, 2.2 m inside their 4.5 m margin, and a piece of the neighbour's roof,
  7.1 m up and seen in part, was taken for a bare crown too. The drone stepped out to a
  point 4.88 m from the trees, but the way back along its trail passed 4.30 m from that
  roof piece and every plan was refused. With the prior, the trees and the neighbour's
  house are known before they are seen: in three flights the high ring stood one station
  at most, 7.7 m from the trees' outline, and the survey went on above the roof. Flown
  with the prior on main's code, the scene went through three times of three
  (`log/eval_m2/20261211-221132`, `-223011`, `-224437`: 13 of 20, 11 of 18 and 16 of 21
  reported segments right). In the first, the drone landed 1.9 m from the tree beside
  the driveway (margin 3 m): the last leg came level into the open column at 3 m/s,
  ReturnHome counted it there within 0.5 m and handed it straight to PX4's land mode,
  which kept its momentum and set it down 2.1 m on, in the direction it had come from.
  So did `-151521` (1.4 m on, 2.2 m from the tree); flights whose last leg came down the
  column landed within 0.2 m. `Mission` already braked before landing on a land request
  (`_brake`) but not at the end of a plan: now ReturnHome and Land hand over to PX4 only
  once the vehicle is over the point and slower than `brake_speed` (0.3 m/s), or still
  moving there `brake_timeout` (5 s) after first reaching it (`Mission._to_land`).
  Flown three times with it: `-225802` came in level at 4.1 m/s, stopped, and touched
  down 0.45 m from the takeoff point (true pose); `-230842` and `-231655` 0.13 m. The
  first two went through (15 of 19 and 12 of 18 right). In `-231655`, with the prior,
  the survey ended at high ring station 1 as without it: the neighbour's roof, seen in
  part, was taken for a bare crown (8.2 m up, 255 cells, 244 of them on the scene's
  neighbour), station 0 stood 3.6 m from it and the trail home within its 4.5 m. The
  prior has that roof, but its building cells stop 0.5 to 0.9 m short of the scene's
  roof edge on that side, as a lidar's do (`sim/scene_check.py`), and the drone had
  placed it 0.5 m further east than the scene's own surfaces place it, within its claim
  of 1.25 m. The measured cells agree with it only within half a metre
  (`prior.as_built`): the roof's edge facing the house did not, and the piece, 23%
  agreeing, stayed a crown. The scene was not drawn off the lidar there: placed by the
  scene's house alone and by its neighbours alone, the prior moves within half a metre
  of the same.
  Next: how a piece measured where the prior's building may lie, within the placement's
  claim, is told from a crown, without taking a crown by a wall for the building (Codex,
  PR 20).
- **A roof seen in part, where the prior may lie** (2026-12-12, step 6): in `-231655`
  47% of the neighbour's roof piece (298 cells) agreed with the placed prior
  (`prior.as_built`), short of the 90% a whole piece needs. The wall under its edge,
  seen from the side, lay about a metre off the outline: a cell (0.5 m) was all the rule
  allowed. Two cells of the lidar's rest, 1.1 m over that roof (a chimney or a vent),
  counted as a tree near. Replayed decision by decision over 18 owner flights, 72 of 607
  pieces lying on the scene's buildings agreed, and none of the 50 of 100 cells or more;
  the rest by the other neighbour's wall, hedges or cars 0.6 to 2.2 m high, made a
  quarter of its cells "near a tree". Now (`prior.agreed_pieces`):
  - A piece that holds half a square metre measured as the prior gives the building
    where it now lies, on its cells away from their edges, is the building if 90% of it
    lies on it at one shift within the claim, every 0.25 m. That positive support keeps
    a tree missing from the prior, by a wall, a crown: no shift gives it any (a test).
    A wall seen from the side with none of its roof stays as it was.
  - The rest near is a crown or a pole 2.5 m high or more, not on a building's cell
    higher than its roof.

  Offline, over every recorded flight with a prior:
  - close_neighbours_prior and tree_front_prior as before: all 340 pieces on buildings
    agreed, none of the 1541 others;
  - owner_home: 256 of 607 pieces, 39 of the 50 large ones, none of 1853 crown pieces,
    none of which came above 10% at any shift.

  Of the flights that replayed unchanged on main, `-231655`, `-225802` and
  `20261209-212420` now fly on to high ring station 1 where they skipped it or ended the
  survey, and `20261210-132743` no longer backs out of a margin there. Flown four
  times (`log/eval_m2/20261212-090945`, `-092302`, `-093234`, `-094127`), with no margin
  broken in any:
  - `-090945`: through, 14 of 19 reported segments right. High ring station 1 was
    skipped for the neighbour's back wings, seen only as slivers at their edges
    (0.7 m² at most), with no more than 0.06 m² of their roof as the prior gives it.
    They stayed bare crowns, by design.
  - `-092302`: through, 14 of 20 right.
  - `-093234`: surveyed through, then a stall of the whole virtual machine (the system
    sampler 3.6 s late, the mission thread idle) took it out of offboard mode while it
    photographed.
  - `-094127`: through, 11 of 18 right.

  In three of the four the high ring stood no station, as in three of the six before.
  Replayed on main's code these four decide as flown, but for late headings: the new
  agreement (27 of their 36 large pieces on buildings, none before) changed little
  where nothing blocked.
  Next: a piece taken for a crown where the prior has a building, with none of its roof
  seen, is told apart only by seeing more of it: look at it from where its roof shows
  before its 4.5 m closes a station.
- **A porch canopy by the takeoff point** (2026-12-12, step 6): in every flight of the
  owner's scene the canopy over the front door was left out of the report, and its
  gutter's three piles of leaves were never photographed. The canopy is 2.7 m up and
  2.8 m from the takeoff point, below the house's gable end. No survey scan saw it: the
  ring stations, 11 m up, were too high for the level camera to see it so near; the
  low ring could not stand in front for the trees; and past the gable's edge the voxel
  map had the air seen free down to the canopy, so the edge ring took it for seen. The
  down camera had seen 2.3 m of it, looking round from 6 m over the takeoff point, but
  those scans were left out of measuring with the forward camera's looks round (M3:
  far away and coarse). Now:
  - The down camera's looks round measure the house with the survey's scans
    (`HouseTask._survey_clouds`), not lined up with them. PX4's heading was 6° off
    then, alike at every heading, in the three flights checked, which moves what
    stands 3 m away by 0.3 m round the column. The canopy's eave came out squared to
    the house, 0.15 m from the scene's gutter line, as close as the house's other
    eaves (0.07 to 0.26 m).
  - `Planner.path` also tries a metre at a time above both ends, up to the ceiling. In
    the first flight the canopy was measured and then skipped, "no safe path to its
    viewpoint": between the previous photo's viewpoint, 9.9 m up at the back, and the
    canopy's, 6.5 m up, stood a crown of the site prior's 18.4 m high, too tall to go
    over under the 18 m ceiling, and margins closed the way round it at both heights
    and at 10.9 m. At 11.9 m it was clear.

  Offline (`sim/mission_check.py`), 13 of the 15 scenes plan as on main. On tree_front
  and tree_front_prior an edge ring station moves 1° and the eaves after it change by
  up to 0.2 m; both pass as before. On tree_corner the south gutter's segment 2, skipped
  with no safe path on main, is photographed and its debris found (the west gutter still
  has no viewpoint). Flown three times (`log/eval_m2/20261212-120757`, `-130113`,
  `-131744`), no margin broken in any:
  - `-120757` (before the planner's change): through, 15 of 22 reported segments
    right, 18 problems (20 to 24 in the three flights of the entry above); the canopy
    reported, skipped with no path.
  - `-130113`: through, 16 of 22 right, 15 problems:
    the canopy's segment photographed and judged in need of cleaning, its three piles
    found.
  - `-131744`: through, 15 of 22 right, 17 problems: the canopy photographed and judged
    right, two of its three piles found (the third lies past the 1.8 m seen of it). High
    ring station 1 and edge ring station 11 were skipped; replayed on main's code the
    flight decides the same until the eaves are measured, and then has no canopy.

  With the ground in front of the house in view, the front gable's rake, where the
  grid's cells step at 45°, gives a short eave 7.1 to 7.4 m up more often (in all three
  of these flights, in one of the three before that measured eaves), photographed and
  scored wrong: telling an eave from a gable is among the frozen rules.
  Next: the cross gable's north-east gutter, 6 m up, seen only in pieces under 1 m
  and reported not inspected in every flight, three piles of debris missed each time.
- **A lower eave between two wings** (2026-12-12, step 6): at the front of the owner's
  house two wings stand 2 m apart, and at the back of the gap runs the cross gable's
  eave, 6 m up, 0.2 m below theirs. In every flight it was reported as 0.7 m or 0.8 m of
  roof edge, too short or broken to measure: not inspected, and its gutter's three
  piles of leaves never photographed. The eave was seen, along its 2 m, at its height.
  It came apart when its cells were sorted into lines. An edge cell faces the way its
  roof slopes, fitted over 1.4 m. By either wing that fit took in the wing's roof, and
  the cells within 0.6 m of a wing went to the wing's short eave along the gap. The
  0.7 m left between turned through 100° and made no line. Now (`heightmap.short_eaves`):
  - A piece's cell faces the one side of the house's square its roof drops on, where
    the roof rises behind it by 0.15 m or more within a metre. Without the rise, four
    cells across the end of the porch canopy, level along it, made a 0.7 m gutter where
    none hangs.
  - A short eave still more than 25° off the square once squared up is left a piece.
    In the first flight the roof by the gap's corner was not seen from above, and rays
    under its overhang had the air there seen free. Its edge stepped back along the
    grid, at 45° to the house; with the eave's cells it made a line 41° off, photographed
    where no gutter hangs.

  Which cells are eaves is unchanged (frozen). Replayed, the three flights of the entry
  above all give the gap's eave, 1.9 to 2.0 m long, within 0.07 m of the gutter's line
  and 0.06 to 0.13 m above it, with nothing of it left over. The same gap at the back of
  the house, 1.5 m deep, gives the cross gable's south-west eave too. Offline
  (`sim/mission_check.py`), all 15 scenes plan as on main. Flown four times
  (`log/eval_m2/20261212-155229`, `-164431`, `-165651`, `-170222`), no margin broken in
  any:
  - `-155229`, before the 25° rule: through, 16 of 24 reported segments right, 17
    problems. The back gap's eave was photographed and judged right. The front gap's
    came out 41° off and was scored wrong twice; replayed with the rule, it is left a
    piece, as on main.
  - `-164431`: through, 15 of 18 right, 15 problems. The back gap's eave was right. In
    front of the front gap's eave nothing was seen, below or free: two of its cells were
    an edge, and no eave.
  - `-165651`: held at the back of the house after 12 decisions, then landed on the
    roof. A bare crown seen at the back, with its 4.5 m, closed every way on and home.
    It replays the same on main's code; the eaves were never measured.
  - `-170222`: through, 16 of 20 right, 12 problems, the fewest yet. All three gutters
    of the front gap were measured. The cross gable's, 1.24 m and 0.08 m from its line,
    was photographed for the first time and judged in need of cleaning: one of its three
    piles found, the other two in its last 0.7 m, by the east wing's overhang. Replayed
    on main's code, that eave is not measured. The west wing's gutter along the gap was
    photographed for the first time too; main's code measures it from this flight's
    scans as well.

  Next, for safety: the drone held and landed on the house's roof when a bare crown's
  margin closed every way (`-165651`). Then seeing into the front gap from above. Of the
  six flights that measured eaves, in one nothing in front of the gap's eave was seen,
  and in another the roof by its corner was not; the west wing's gutter along the gap,
  2.5 m, was measured in one. The edge ring's station over the gap is pushed off by the
  site prior's crown margin there: 3 m and the placement's 1.3 m to 1.8 m.

- **Back the way it came after a hold** (2026-12-12, step 6).
  Goal: a drone held with no way on or home, and nobody taking over, never lands anywhere
  but where it took off. Done when held in Gazebo at three points of the owner's flight
  it comes back down at the takeoff point with no margin broken, the evaluator reports
  any flight that ends elsewhere, and the offline scenes plan as on main.

  In `log/eval_m2/20261212-165651` the drone held above the back of the house, and after
  a minute with nobody taking over `Mission` landed it where it was, on the roof, 7.4 m
  up. The score did not say so. Of 372 flights kept, 33 had ended away from where they
  took off: six after such a hold (five on the ground, one on that roof), 19 when the
  simulator stalled and PX4, with no position, landed where it was, four when PX4 took
  over, and three back home but 2.1 m to 3.0 m off. Now:
  - After `handover_wait` the drone goes back through the points it flew, last to first
    (`Mission._back_out`). Each leg was flown already; a loop flown in between is left
    out, each leg faces the way it goes, and it lands from the first point above the
    takeoff point for the rest of the way. What closed the way is not looked at: the
    risk of something moved into it since is accepted, as for a depth failure (L5).
  - `sim/evaluate.py` reports NOT BACK when the flight's true end is more than 2 m level
    or 0.5 m in height from where it took off.
  - `run_task --hold-at-decision N` (`HOLD_AT=N ./scripts/eval_m2.sh`), simulation only,
    holds at the N-th decision as if its plan had failed the check, to fly the hold.

  The 165651 flight's points, rebuilt from its log, give 7 legs and 38 m back, 6.8 m from
  the nearest tree and 2.6 m from the nearest building, as flown in. Flown three times
  with the hold set, without a model (the hold is geometry), no margin broken in any:
  - `log/eval_m2/20261212-212754`, decision 12, at the back of the house just past the
    wings' ends, 11.4 m up: 8 legs and 55 m back, down 0.03 m from the takeoff point;
  - `-213531`, decision 9, in front of the house by the front gap: 3 legs and 17 m,
    down 0.48 m from it;
  - `-214553`, decision 16, over the east wing's roof: 14 legs and 71 m, down 0.21 m
    from it.
  Offline (`sim/mission_check.py`), all 15 scenes plan as on main (`tree_corner` still
  fails, as there).

  Outcome: goal met. Not in it, each its own goal: why 165651 held (a neighbour's roof
  edge, seen from the side, taken for a bare crown, decision 18); and the landings in
  place that remain, when PX4 loses the position, when its estimate resets, and when a
  leg times out. Next: the cross gable's gutter in the front gap, its three piles found
  in three flights in a row (the goal the entry above did not reach).

**Status (2026-12-03)**: in progress, sensor class A only. The details and measurements
are in [OBSTACLE_AVOIDANCE.md](OBSTACLE_AVOIDANCE.md) section 9.
- Done:
  - finding the house beyond the depth range;
  - the voxel map, from depth frames taken in flight with the pose at the image time;
  - flying only through space seen free (on by default since 2026-11-27), climbing and
    descending no steeper than about 20° outside the open column above the takeoff point;
  - aligning scans by heading (the "scan drift" of M3);
  - surveying townhouse rows at a 10 m range: looking across the roof before crossing
    it, and not extending a row past an end unit's own end.
- The depth range is 10 m by default since 2026-11-30 (18.5 m before). In Gazebo every
  scenario has passed with it (`log/eval_m2/20261130-175102`, `-184737`, `-185856`).
  `two_storey` needed two fixes: scan alignment that no longer lets points off their
  planes turn a scan with few walls, and dropping an eave that is only the back of
  another. With 18.5 m (`WUKONG_DEPTH_RANGE=18.5`) all six still pass
  (`log/eval_m2/20261130-191016`).
- Townhouse rows at 10 m are not yet reliable: each passed 4 of its last 6 Gazebo runs
  (both passed in `log/eval_m2/20261201-093232` and `-121700`). The failures:
  - row_end (`log/eval_m2/20261130-202300`): the way home along the trail met a corner
    seen later, and the step was rejected. Fixed on 2026-11-30: the way home is checked
    on the latest map, and levels to the open column where it may.
  - row_middle (same round): the far low ring was skipped for its slopes. Still open: it
    could not be reproduced offline, nor the decision replayed from what the run saved.
    Since 2026-12-01 every run records its decisions' inputs for an offline replay
    (`sim/decision_replay.py`), and the log says what stopped each slope. It was seen
    once in 8 runs, and flying until it recurs costs more than it is worth now; when a
    survey station is skipped, `eval_m2.sh` keeps the run and says how to replay it.
  - row_end (`log/eval_m2/20261130-230746`): the photo was judged a middle unit, so the
    east end was taken for a party wall and its gutter mostly missed. Fixed on
    2026-12-01: when depth shows the row ending just past the unit read, it is the end
    unit, whatever the photo was judged.
  - row_middle (`log/eval_m2/20261130-220926`): broke off on the known `lost vehicle
    state` flake (DEV_SETUP.md).
  - row_middle (`log/eval_m2/20261201-114002`): the survey was right, but the close-up of
    north gutter segment 1, taken 1.5 m past the party wall, showed unit 4's debris; the
    judge found the boundary and still reported the debris beyond it. Fixed on
    2026-12-01: past a boundary seen, the neighbour's stretch is cut out of the picture,
    not just darkened.
- Tree scenes and their acceptance checks (2026-12-01): `tree_corner` (a spruce twice the
  ridge's height in front of a 3.5 m gap to the neighbour, a narrow conifer against the
  wall) and `tree_front` (a bare deciduous tree 9 m in front, a street light 12 m in
  front), each stating which segments can be photographed at all; the evaluator checks
  3 m from every branch, never under a crown, and that a segment that cannot be
  photographed is reported as such. Neither passes yet: in Gazebo
  (`log/eval_m2/20261201-142710`) tree_corner was judged a townhouse end unit and took no
  photo, tree_front flew home early after a step near the pole was rejected, and came
  2.7 m from a branch and 2.6 m from the pole. Details in OBSTACLE_AVOIDANCE.md section 9,
  step 2.
- A crown is no part of the house (2026-12-01): a building is made of roofs, flat over a
  metre; a crown joins nothing, and unseen cells are crossed only up a roof's slope. On
  the baseline flight's scans the target is now the house, 19.2 x 13.0 m, not house,
  spruce and neighbour (32.8 x 15.6 m, 16.1 m high); offline, tree_corner surveys the
  house alone and photographs nothing of the neighbour's. The house scenes fly offline
  exactly as before. In Gazebo (`log/eval_m2/20261201-202024`, `-210917`) clean, row_end,
  basic and rotated pass; row_middle and two_storey did not finish a flight in three tries
  each, the simulation stalling that evening (DEV_SETUP.md). Both tree scenes were judged
  detached and still took no photo: their rings ran into the neighbour's roof
  (tree_corner) and past the deciduous tree (tree_front), and found no way on through
  space seen free. Next: stations and paths that another building or a tree blocks.
- Plans start outside the margin (2026-12-01): both tree flights had stopped because,
  once something was seen within 2 m of where the drone hovered, the next station and
  the photos were planned from there, and the planner refuses every way that starts
  inside a margin; now they start where the way back out leaves it. In Gazebo
  (`log/eval_m2/20261201-231247`) both tree scenes fly through: tree_corner 23 of 25
  right, the corner behind the trees missed; tree_front 23 of 28, and its way home, a
  level leg straight to above the takeoff point, crossed the bare tree's crown 1.5 m
  from a branch, its twigs too thin for the depth camera; flown again
  (`20261202-002615`), 25 of 26, its photo legs 1.4 m from the branches and under the
  crown. row_middle 7/7, two_storey 28/28 (`20261202-000122`). Next, in the
  user's order: eaves behind a crown against the wall, a viewpoint for the west
  gutter's south end, the 3 m margin for trees and never under a crown.
- 3 m from trees, never under a crown (2026-12-02, moved ahead for safety): the photo
  route is planned against every scan (it had left out those after takeoff and on the
  way, which saw most of the bare tree); what is not a building, told by its roofs,
  keeps 3 m, and a crown is filled to its outline and top; a way home along a trail
  leg that something seen later puts within its margin goes round it. In Gazebo
  (`log/eval_m2/20261202-120732`) tree_front flew through, for the first time never
  within 3 m of a branch or the pole nor under the crown, but every ring station in
  front of the house was refused and 10.5 m of the south gutter was not found;
  tree_corner 23 of 27, never within 3 m. Next: survey stations in front of a tree,
  then eaves behind a crown against the wall, a viewpoint for the west gutter's south
  end.
- Stations moved out of a margin (2026-12-02): a ring station in a no-fly zone moves to
  the nearest free spot within 4.5 m, keeping 1.5 m more from a tree. In Gazebo
  (`log/eval_m2/20261202-152746`) tree_front measures 7.6 m of its 13 m south eave
  (2.4 m before) and finds the porch, 22 of 22 right, still missing the east part of the
  south gutter towards the tree; tree_corner 22 of 27; never within 3 m. Next: eaves
  behind a crown against the wall, a viewpoint for the west gutter's south end.
- Eaves behind a crown (2026-12-03): an eave that stops at a crown against the wall runs
  on to its corner; a segment with no viewpoint in front is photographed from 2 to 6 m
  further along the eave, judged on the survey's points, where the space round the
  viewpoint was seen free and the view does not pass near another building (the
  viewpoint ladder's side view). In Gazebo tree_front misses nothing
  (`log/eval_m2/20261203-003824`, 25 of 25), and tree_corner photographs its whole south
  eave (`20261203-030739`, 23 of 26), in four of eight flights at the stages of this
  change (none of five before). Still open: tree_corner's west gutter, facing the
  neighbour across the 3.5 m gap (next), and the report's silence on its middle; a
  tree_front survey station once came 2.7 m from twigs not yet seen.
- Bare crowns (2026-12-03): a crown whose outline is mostly gaps, seen from above, is bare,
  and while surveying it keeps 4.5 m rather than 3 m: its twigs are too thin for the depth
  camera, and a ring station 3.3 m from what had been seen of tree_front's bare tree
  hovered 2.7 m from them. In Gazebo tree_front passes for the first time
  (`log/eval_m2/20261203-110350`, 25 of 25) and keeps 4.4 m or more from the tree in two
  flights; tree_corner and the house scenes make the same decisions as before. Next, for
  safety, before tree_corner's west gutter: the side of a crown the camera never faced,
  which a way check came within 2.8 m of offline.
- Seen on the way (2026-12-03): that side of the crown had been seen, by the depth frames
  taken in flight, but the no-fly zones were made of the scans alone. What the voxel map
  holds of a bare crown and no zone does is now a zone too, with the crown's margin.
  Offline tree_front keeps 3 m from every branch; the house scenes and tree_corner make
  the same decisions as before, offline and in all 38 of their recorded flights. In
  Gazebo tree_front passed once (`log/eval_m2/20261203-173747`); once the crown's high
  branches seen in flight, counted down to the ground, closed the way to a low station
  7 m from the tree, and part of the front gutter went unmeasured; once it landed early,
  as main's code would, its way home along its trail too near the bare crown seen since
  (4.5 m kept while surveying). Tried and dropped: taking in everything seen only in flight. On
  tree_corner the neighbour's front roof, 3.5 m from the house and seen only in flight,
  kept the high ring off it, and once round its far side, where the drone was hemmed in
  and landed; on main the drone comes 1.6 to 1.7 m from that roof. Next: tree_corner's
  west gutter and the survey past that neighbour (keeping 2 m from its roof), then the
  eave merge that leaves a short piece turned at a corner as a second eave (a false
  eave offline on tree_front, and once in a recorded row_end flight).
- Past the neighbour (2026-12-03): what the depth frames in flight see of a building more
  than 1 m outside the house keeps 2 m too, as a bare crown's keeps its margin; where the
  way back out of a margin would pass nearer what was seen since, the drone moves
  straight out; a side view is given up for what the judged part of its photo would
  hold (another building's roof edge, or a crown by one), not for lines of sight near
  another building; and pieces of one eave are joined measured from the longer one, on a
  line weighted by length. In Gazebo tree_corner never comes within 2.27 m of the
  neighbour in four flights (main 1.6 and 1.7 m) and photographs the west gutter's
  north end; tree_front, two_storey and both rows pass; offline tree_front passes, its
  false eave gone. The first flight was too slow to decide (3 s at the median) and PX4
  left offboard mode: fixed. Not fixed: the west gutter's south end (every view from
  before the neighbour holds its gutter), the east eave above the garage roof in three
  of four flights (main: 4 of 11). Next: the way home within 4.5 m of a bare crown seen
  since.
- Not started: real-time braking (L3), evacuation and the abnormal events, class B,
  visual localization, wind and sensor noise.

### M5 General inspection (simulation)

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

### M6 Real drone preparation

- Real depth data first (from 2026-12, before buying the drone): one or two candidate
  stereo cameras, carried by hand around the owner's house. Measure the valid range and
  the missing pixels on leaves, twigs, sky, white walls and snow, the plane-fit error at
  8–10 m, and whether a pixel with no return can count as free; replay the perception
  code on it. Poses come from the camera's own visual-inertial odometry, which is also
  the first test of the localization the real drone needs. The data stays in `private/`
- Get the Canadian basic operations pilot certificate, and register the drone
- Choose and buy the hardware (class A+D, section 5), and assemble it
- Bench tests: communication between the flight controller and the onboard computer,
  camera, RC takeover
- Manual test flights, then the simplest autonomous takeoff and landing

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
several times in a row with no intervention (section 1).

### M8 Extensions

- Houses never flown before; on-site recognition by models where hand-written geometry
  decides today
- Evaluate moving some of the models onboard
- Explore a second scenario beyond houses, to verify that the platform is general

## 7. Pace

Work proceeds in spare time, with an AI coding agent writing most of the code. The first
estimate was three to four months for the simulation stages M0 to M5. In practice M0 to
M3 took eight days (2026-11-17 to 2026-11-24); M4 started on 2026-11-25. The pace is now
set more by Gazebo runs and by finding the causes of failures than by writing code. There
is no new estimate for M4 and M5. The certificate and hardware purchase of M6 can run in
parallel with M4 and M5. On 2026-12-04 development paused for an external review of the
direction, and M4 was revised (section 6); the real depth data of M6 starts now, in
parallel.

## 8. Open decisions

- [x] Development environment: a VMware Fusion virtual machine on a MacBook Air M2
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
- [ ] Onboard computer and camera models (decided before M6)
- [x] Neighbours' lots (2026-12-04): planned routes stay over the owner's lot and roof,
  which the photos from above need anyway; today's survey rings still go round a close
  neighbour, a goal to meet from M4 on. Before the real flights the owner agrees with the
  neighbours that, in an emergency, the drone may cross their lots or land on open ground
  in their yards, for safety

## 9. Main risks

| Risk | Response |
|---|---|
| The Mac virtual machine is too slow to run simulation with cameras | Keep control development on the Mac; for vision simulation, evaluate a cloud GPU or a computer with a discrete graphics card when the time comes |
| GPS is unreliable near houses | Visual-inertial odometry from the stereo cameras (no lidar for now), first tested on the real depth data of M6; keep a distance from buildings |
| Priors are stale or wrong for the season (trees grow, structures change, snow, covers) | A prior only adds caution (principle 6); each item carries its date; on site the measurement wins |
| Snow and cold: stereo depth finds nothing on smooth snow, gutters under snow, icicles, less battery | Measured in the real depth data this winter; the go or no-go before takeoff declines a gutter inspection under snow |
| Map data whose terms forbid the use | Read each source's terms before using it (section 10) |
| Obstacles that are hard to detect, such as power lines and thin branches | Leave enough margin in flight height and distance; in the real-drone stage, limit flights to houses that have been surveyed; for now, do not fly at sites with overhead power lines near the house (see [OBSTACLE_AVOIDANCE.md](OBSTACLE_AVOIDANCE.md)) |
| In a residential area, the distance from bystanders does not meet the basic certificate requirements | Check the regulations and airspace before test flights; if needed, get the advanced certificate or change sites |
| Large differences between simulation and the real drone | Keep recording the differences in M7 and go back to correct the simulation |
| Private information committed to the public repository by mistake | See the next section |

## 10. Repository and privacy rules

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

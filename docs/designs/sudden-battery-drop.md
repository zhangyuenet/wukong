# Landing safely after a sudden battery drop

**M4 simulation. Implemented; all 21 acceptance checks passed on 2026-12-25** (sections 6.5
and 6.6). The owner accepted this design and gave the go-ahead to
implement it on 2026-12-23, with the `AwaitTakeover` timeout exception in section 5,
item 6. The owner accepted a revision of it on 2026-12-24: how fast the drone turns, what
the ordinary budget counts, when a flight may leave the takeoff point, acceptance checks
AC12 to AC14 and AC19, and how long a flown flight stays valid. What was measured for that
revision, and what was not chosen, is in its own section at commit e507c9d. The same evening,
during the acceptance flights and after one had failed AC10, the owner accepted a change to
that check (section 6.1, "The keeper's time").

Sections 4.4 and 4.5 define when control changes hands. Section 6 gives worked examples
for the battery budget and the timing of a drop.

## Summary

**Goal.** A battery fault can take away in seconds the charge the drone needs
to fly home. Today the mission keeps heading home until PX4 takes over with a
straight return or a landing in place, which can cross a tree crown or end on
a roof. After this change, a confirmed sudden drop makes the drone stop and
take the fastest route to the ground that has been checked against the map. A
neighbour's ground is allowed. Ordinary low-battery returns keep their routes
and their 15% reserve. They turn more slowly, and their budget counts the turns.
No flight leaves the takeoff point before it knows how fast its battery drains.

**Solution.**

1. **Detect.** A drop is a reading ten percentage points below what the charge
   of about 10 s earlier predicts, confirmed by the next reading or by 2 s
   without one. Detection runs throughout the flight, including an ordinary
   return.
2. **Stop and choose.** The drone brakes where it is. The *keeper*, a thread
   that reads the map, lists *ways* from that stop point. A way is a level
   path that first moves away from walls and crowns, then a straight descent,
   all checked as a whole. The mission takes the fastest way. It never plans
   or waits in its 20 Hz control loop.
3. **Keep checking.** The keeper rechecks the way in use every 0.5 s. Whatever
   it finds closes that leg or column for the rest of the flight, even if the
   map later forgets it.
4. **Fall back.** With no way, the drone retraces only the path it has flown
   (the *way back*). It lands at the takeoff point or down a checked column
   on the way. If the way back is blocked, it holds and tries one last way.
   If that fails too, it reports failure and holds for takeover. It never
   chooses to descend where an obstacle was seen.

Section 6 gives the 21 acceptance checks, including 18 simulated drops.

## 1. Problem

Wukong normally goes home when the remaining charge can just cover the trip, a
possible wait for the pilot, landing and a reserve. A battery fault can take away
enough charge in seconds to put home out of reach. The budget can still choose a
route home. It cannot choose a nearer safe landing site.

In the 2026-12-22 simulations on `basic` and `tree_corner`, the trip home at the
time of injection took an estimated 42 to 269 s. At 4% of a full charge per minute,
269 s costs about 18 percentage points. A drone left with 12% cannot make that trip.
In `tree_corner` run `20261222-162314`, charge fell from 52% to 6.9% and PX4 took
over two seconds later. In this simulation PX4 can climb and return in a straight
line at 7%, then land where it is at 5%. A straight return can cross a tree crown.
Landing in place can put the drone on a roof.

[The M4 plan](../PLAN.md) calls for injected fault tests. Ordinary low battery is
already covered. The next case is the sudden fault in
[the obstacle-avoidance design](../OBSTACLE_AVOIDANCE.md), L5 and section 5.
An earlier attempt (PR 81) checked landing sites but left the flight layer to
choose how to reach them. It could cross forbidden space or fly 71 m in 61 s
to the first site on the way home. Its scorer also passed flights in which the
injection never happened.

## 2. Goal

On confirmation of a sudden drop, brake and take the fastest **checked route**
available from the stop point. The map layer (the *keeper*) checks the whole route
including the descent. `Mission` selects the route and produces the setpoints
that the flight node sends to PX4. Move level away from nearby walls and
crowns first. Stay level until the descent, avoid
narrow passages and allow an emergency landing on a neighbour's ground. Section
4.1 defines the search area, approximation and clearance rules.

If the search fails, retrace only the path actually flown, including its changes
of height. If that path is blocked, hold and allow one last checked route. If
that fails, report failure and request takeover. The report must say what
happened, where the drone came down if known, and what remained uninspected.

Throughout the design, “from the drop” means from the tick that confirms it.
The scorer records injection, the first affected sample and confirmation
separately so detection delay stays visible.

**What must keep working.** Ordinary battery returns keep their 15% reserve and
their rules for choosing a route with detection enabled (AC12). Their budget
counts turns and descents too, and never rests on a guessed drain away from the
takeoff point (section 4.4). A first suspect reading leaves
that budget active. Confirmation takes priority even during a return (AC5).
The control loop must keep its timing (AC8) and fault-free inspections must
retain their outcome and decision-time bounds (AC13).

**Outside the scope.**
- Real-time braking on what the cameras see (L3, not built; `PLAN.md` section 10).
- What PX4 does below its critical level; set for the real drone in M6.
- What the ground is (water, glass). The map tells free space from occupied.
- A better end for the ordinary return when a leg flown before cannot be flown.
- The model choosing what to give up in a fault: M4's next item.
- The figures that tell a sudden drop on a real pack (M6).
- A pack that drains fast without falling at once, or whose drain rises after it was
  measured: the budget's case, as today, with the limits in section 5. Asking
  all along the flight whether the charge still carries the drone home is the next
  design and pull request after this one.
- Other faults while this rule flies. The mission's own checks in flight keep their
  rules, as today, and end this one: the vehicle's state lost, or a reset of PX4's
  position estimate that could not be followed (a landing where the drone is), and a
  landing the operator asks for. Lost link and lost localization are M4's later items.

## 3. Alternatives

| | Option | For | Against |
|---|---|---|---|
| A | Leave it: PX4's battery action | Nothing to build | A straight return crosses crowns and roofs; a landing where it is may be on the roof. Fails the standard |
| B | Land where it is, at once | The simplest; seconds | Where it is may be over the roof or beside a crown. A hold that came down where it was ended on the roof, 7.4 m up (owner's scene, 2026-12-12) |
| C | Cut the way home at its first open place (pull request 81's core) | No new leg | Not the nearest: 71 m and 61 s measured; none on the way means all the way home |
| D | Give the flight layer the places, let it find the lines (pull request 81 as it grew) | Near places | Lines nobody checked; state spread over flags |
| E | Fixed safe spots set before the flight (a site map, PX4 rally points) | Simple; PX4 knows rally points | Fixed before the drone has seen anything; PX4 flies to them straight |
| F | Search when the drop comes, in the task's decision | Always the newest map | A decision holds the task for up to 14 s, and frames wait to be taken into the map until one asks (up to 174 frames, 1.3 s): both measured. The tick must not wait |
| G0 | Ways kept ready all the time, from the ends of the leg the drone is on | Nothing to wait for | The ground right below the drone is no candidate, and that is the soonest place at 2 to 8 of 10 positions (measured, 4.2) |
| **G** | **The layer that holds the map makes the ways, on a thread of its own. At a drop the drone stops and takes the ways made from the point it stopped at; the mission only stops, chooses and checks** | **Every way starts where the drone stands. The map is fresh. The answer comes while the drone brakes, which it must do before it can leave its leg** | **A thread, a lock on the map and a state object to get right; processor time on the development machine; a stop of about 2 s where the soonest place lay straight on** |

We choose G because it checks the path from the actual stop point while keeping
the search out of the control loop. The [research report](../references/2026-12-22-emergency-landing-after-a-sudden-battery-drop.md)
describes related approaches and the limits of the evidence. AC8 and AC10 test
whether this split works on the simulation machine.

## 4. Design

### 4.1 A way down, and the one check for every way

A *way* (emergency route) includes the path from the *stop point*, where the
drone holds, and the column it descends in. The keeper lists ways from that
point. The *way back* is the fallback along the flown trail. A *return waypoint*
is a point on that fallback. The keeper sends a *route check* for the selected
way and a *return check* for the way back. The flight report records the outcome.

| Field | Meaning |
|---|---|
| The list: `stop`, `start` | Which stop of the mission it answers (a count), and the stop point. Every way in it starts there |
| The list: `complete` | Whether the search ended because nothing not yet tried could be sooner than the soonest way found, or because its time ran out |
| `legs` | From the start to over the place, all at the start's height: round an obstacle or not at all, never over it. None where the place is right below |
| `place` | Where it comes straight down, and from what height |
| `seconds` | From the start to the ground: a leg at 3 m/s and 2 s, the column at 1 m/s, PX4's landing of the last 1.5 m |
| `off_lot` | Whether any point of it lies off the owner's lot. For the report: it does not weigh in the choice |
| `checked` | When the keeper last checked the whole of it not yet flown. A check names the stop and the way it is of (4.3) |

*Open space* is every point inside the flight's limits of height and distance that keeps

- outside each zone by that zone's margin and 1 m more: 3 m from a wall or a roof, 4 m
  from a crown in leaf, 5.5 m from a bare one; and
- 3 m from everything *seen occupied*, zone or not. Zones are made only in decisions,
  and no decision runs after a drop, so what a camera first sees from then on is in
  the voxel map and in no zone. Every occupied voxel higher than 0.5 m above the
  ground is therefore kept from like a wall, whatever it is: 2 m and 1 m more round
  it, in three dimensions. What lies lower is the ground the drone lands on. From the
  drop on, seen occupied is for good: the keeper keeps every such voxel, though the
  map may clear it again (4.3).

The keeper checks against the zones and limits of the last decision, on a planner of its
own with the lot taken out and every margin 1 m wider, and against the voxel map with
every frame up to the round. A way is *good* when all six hold:

1. **Level.** Every leg is at the start's height. No climb.
2. **Away first.** Where the start is not in open space, the first leg is one straight
   leg that ends in open space, and along it:
   - a zone within whose widened margin (the margin and 1 m) the start lies, it goes no
     nearer than it starts: the rule the plan check has for a plan that starts within a
     margin (`check_plan`: the margin is cut into eight bands, and no leg enters a band
     nearer the zone than the one it starts in), with the margin 1 m wider;
   - every other zone it keeps out of by the full widened margin, as every later leg
     does. A leg away from one wall is not held to its distance from another wall
     across the yard;
   - what was seen occupied it goes no nearer than it starts, or than 3 m where it
     starts farther off: each occupied voxel by itself, an eighth of the 3 m allowed.
     Each by itself, because voxels are not sorted into things: taken together, a leg
     away from one thing could pass close by another.

   Of the legs that pass this and rules 4 and 6, the shortest (tried in 16 directions,
   to 8 m).
3. **No gap.** Every other leg, and the column, lie in open space. So nothing is nearer
   than 3 m on either side of them: no passage under 6 m wide is flown, between walls,
   crowns, or things no zone holds. The first leg is the one leg not in open space: it
   begins where the drone already is, which may be a narrow place, may go on through
   that place by rule 2, enters no narrow place from open space, and ends in open space.
4. **Seen free.** What the body sweeps along every leg (1.5 m round it, 0.75 m above
   and below, as for any leg: `explore.reach`) was seen free by the depth cameras.
5. **The column.** In open space from the place's height down: outside the widened
   margins to the lowest height flown at, and 3 m from what was seen occupied to 0.5 m
   above the ground. And all of it within 1 m seen free, unbroken, to 0.5 m above the
   ground (`may_land`, from pull request 81).
6. **Not closed.** No leg and no column goes against a column or a stretch of the
   mission's record (4.3).

The owner's lot does not bound a way. The takeoff point is a candidate like any other;
only the part of its column the drone flew at takeoff is taken as seen free where no
camera has looked (L0). Seen occupied, it is occupied like any other.

**Which ways are made, and what "soonest" means.** The candidates are the column at the
start (where there is a first leg away, the column at its end), the takeoff point, the
points flown through and a 2 m grid round the start, all within 12 m of it. They are
tried nearest first. A candidate is reached by one straight leg where that is good,
otherwise by a search at the start's height on the planner's 0.5 m grid (as
`Planner._astar` searches, with the six rules as its test of a point), straightened. No
candidate at a level distance d can be reached sooner than d / 3 m/s and 2 s, and the
descent takes the same for all; so the search goes on until no candidate not yet tried
could be sooner than the soonest way found, or until 0.3 s are used, and `complete` says
which. The six soonest are kept. A list that holds no way and is not complete says
nothing yet: the next is waited for.

What this does not promise: a column up to 1.4 m nearer may lie off the grid (0.5 s); a
searched way may be a few tenths of a metre longer than the shortest; the first leg is
the shortest leg out, which need not lie on the soonest way; and nothing farther than
12 m is tried, beyond which the way back leads out. AC17 holds the list against an
exhaustive search of the test's own.

### 4.2 Who does what

```mermaid
flowchart TB
    subgraph P["The map: wukong_perception"]
        V["VoxelMap: what was seen free, what is occupied.<br/>Depth frames kept in flight wait here to be taken in"]
    end
    subgraph T["The keeper: wukong_mission, a class and a thread of its own"]
        K["Each round: takes in the frames, then checks the way in use,<br/>or makes the list for the point the mission gave"]
    end
    subgraph F["The mission: wukong_flight, the 20 Hz tick"]
        S["Holds the newest list and the newest check.<br/>Never waits, never plans, never reads the map"]
        E["Confirms a sudden drop, stops, chooses by the decision table,<br/>keeps the record, checks every move against it, flies"]
    end
    X["PX4: below its critical level, or when a pilot takes over,<br/>the vehicle is no longer the mission's"]
    V --> K
    K -- "candidate list, route check, return check<br/>each replaced whole" --> S
    S --> E
    E -- "the point it stopped or holds at, the way it took,<br/>the way back as it stands, the record" --> K
    E -- "setpoints and the land command" --> X
```

| Layer | Answers for | Does not |
|---|---|---|
| The map (`VoxelMap`, the zones, the limits) | What space was seen free and what is occupied | Know of batteries, of ways, or of the drone's plan |
| The keeper (a class of its own in `wukong_mission`, owned by `HouseTask`, its own thread) | Turning the map and the record into ways down from the point the mission gave, soonest first; checking the way in use again each round, whole; saying what it found; keeping what it has seen occupied since the drop | Send a command, or decide when a way is used or which |
| The mission (`Mission`, in the tick) | Confirming a drop, stopping, selecting a route, retaining the flown trail, enforcing the record and deadlines, producing setpoints and landing requests | Read the map, search for a path or wait for a planner |
| PX4 | What happens below its critical level and when a pilot takes over | Get contested by the mission |

- **A round of the keeper.** Take in the depth frames kept since the last round. Then
  one of three. A way in use (the mission says which): check everything of it not yet
  flown, whole. On the way back: the column at the point the drone is at. Otherwise
  make the list for the point the mission gave: in normal flight where the drone was
  when the round began (what a drop there would find, counted for AC9); at a stop the
  stop point, made again each round until a way is taken. A round a second in normal
  flight; from the drop to the ground every 0.5 s, and at once when the mission reports
  a stop or reaches a point of the way back. From the drop on, and for a round still
  under way as it is confirmed, 0.4 s of work at most. The search stops after 0.3 s in any
  round. In normal flight a round may take longer: the mission takes no way from its list
  (6.1, "The keeper's time"). From the drop on every round also gives a return check
  (4.4). An error in a round is caught and costs that round, not the keeper.
- **Threads.** The tick reads the newest list and the newest check, which the keeper
  replaces whole, and takes no lock that a keeper or a decision can hold. The answer to
  a slow keeper is an old list, never a late setpoint. Frames are taken into the map by
  one thread at a time, under one lock: by a decision while one runs, by the keeper
  between decisions; the keeper reads the map under the same lock. A decision still
  running when a drop is confirmed is asked to give up, and its answer is dropped.
- **What the code does today**, each read before the rule that rests on it was written:
  - Frames kept in flight enter the map only when a decision asks
    (`HouseTask._update_voxels`), and zones are made only in decisions (`_seen_zones`,
    `_seen_in_flight`): between decisions, and after a drop, the keeper takes the
    frames in and no zone is added.
  - `Planner.free` refuses a point off the lot and counts the plain margins;
    `Planner.path` tries heights above both ends. So the keeper has a planner of its
    own and searches at one height (`Planner._astar`).
  - The mission stops by holding where it is (`_brake`). PX4's landing cannot be
    stopped by the mission, so the descent is flown.
  - `Mission.flown` stores reached targets, including revisits. `Mission._way_back`
    removes loops among reached targets. Neither records progress along the
    current leg. A planned route home can include unflown legs (section 4.4).
  - `ChargeReading.measured()` compares the full flight with its recent window.
    `rate()` retains the highest measured rate or the configured floor. The
    drop detector uses its own earlier baseline (section 4.4).
    PX4 gives the charge once a second at most (`dds_topics.yaml`, `rate_limit: 1.`).
  - A voxel hit by a ray is occupied, and free again once later frames have crossed
    it three times for each hit (`VoxelConfig.clear_ratio`): the map can forget what
    it found, so what is found from the drop on is kept apart from it (4.3).
    `VoxelMap.blocking` tells occupied from unseen only at the first voxel a path
    meets, so the way back's check reads every voxel.
  - A depth frame is kept every 1 m of flight or 15° of turn (`geometry.py`): while
    the drone holds still, nothing new comes into the map.
  - PX4 in the simulator starts with `COM_LOW_BAT_ACT 3`: at its critical level it
    returns, climbing and straight, and it lands where it is only at its emergency
    level.
  - The mission's own checks in flight end in a landing where the drone is for a lost
    vehicle state, for a position reset it could not follow and for a landing
    requested (`Mission.step`); they are not this rule's (section 2).
- **Measured, offline** (ray-cast depth, no Gazebo; a script of the same steps, not
  yet the keeper; positions are where a decision was taken and the middle of each leg
  of 2 m or more):

  | Scene | Positions | A way found | Soonest right below |
  |---|---|---|---|
  | `basic` | 77 | 77 | 65 |
  | `tree_corner` | 152 | 143 | 73 |
  | `driveway` (a car parked on it) | 134 | 119 | 69 |
  | `close_neighbours` | 69 | 45 | 15 |

  The soonest way took 8 to 13 s at the median on the first two scenes, 38 s at most;
  the nine positions without one there were all over the house, 10 to 30 m up. On
  `close_neighbours` the figure is the lot: with a neighbour's house a few metres to
  either side a third of the positions have no open space within 12 m. A depth frame
  is taken into the map in 6 to 7 ms, 40 ms at most; a list takes 5 to 8 ms at the
  median and 55 ms at most, and the distances to what was seen occupied 20 to 57 ms
  and up to 0.36 s where worked out afresh for a position, so the keeper keeps them
  from round to round. AC10 measures the same under Gazebo's load.

### 4.3 What allows a move, and what forbids it

A *route check* covers everything still to fly in one round using every frame
available then. It covers the remaining part of the current leg, all subsequent
legs and the entire descent column. It identifies the stop number, selected
way, position and any closed leg or column. `Mission` accepts a route check
only for the way in use. The check must be no older than 2 s to start or
continue a way, subject to the descent exception in section 4.4.

A *return check* identifies the position it was made from. At a return waypoint
the mission waits for a check made there. Keep every reported obstruction regardless of
where the keeper made the check. Timestamp both checks and candidate lists
on the link clock (`Mission._clock`), which keeps running through a wait for
vehicle state.

A map update away from the route leaves it in use. Stop on a closure or
when a route check is missing for 2 s, then apply the rules for the current
state in section 4.5.

Only the keeper proposes new ways. The takeoff point is one candidate among
the others. Cancelling the ordinary plan discards its commands. A segment of
that plan can still belong to the way back if the flown trail proves the
segment was traversed (section 4.4).

**The moves.** The rule commands six kinds of move and no seventh. Each needs something
that allows it:

| Move | Allowed by |
|---|---|
| A level leg of a way (the last way of 4.4 is a way) | The keeper's check of that way, whole, no older than 2 s |
| The descent of a way, to 1.5 m | The same check when the descent begins; after that, with the keeper silent, the four conditions of 4.4 |
| A leg of the way back: level, up or down, as it was flown | The drone flew it before, and the record does not forbid it |
| A descent on the way back, short of the takeoff point | The keeper found the column good (rules 5 and 6) within 2 s |
| PX4's landing from 1.5 m | The descent that reached 1.5 m with nothing found against its column until PX4 is seen landing (4.5, the order in a tick). From then on the mission cannot stop it |
| PX4's landing over the takeoff point | The column flown at takeoff (L0), and the record does not forbid it, until PX4 is seen landing |

Three of them rest on something other than a fresh check: a leg flown (the risk L5
accepts for every way back; a leg the plan had and the drone has not flown is not one),
the takeoff column, and a descent that goes on under a silent keeper; and the last
1.5 m are PX4's, on the descent that led to them. Each lets off margins and space not
seen, and nothing the mission was told was found.

**Nothing found is forgotten.** The map can forget: later frames that cross a voxel
clear it (4.2). From the drop to the end of the flight what is found is therefore kept
apart from the map, in two places.

- *The keeper keeps what it saw.* Every voxel higher than 0.5 m above the ground that
  was occupied at the drop, or that a ray of any frame taken in since has hit, stays
  occupied for the keeper, whatever the map says later: in the six rules of 4.1 and in
  every return check. This is exact, and it holds wherever something was seen,
  also where the drone never was.
- *The mission keeps the record* of what it may not do again, whether the keeper
  answers later or not. It has three kinds of entry:
  - *A column*, when a descent in it stops (found closed, or it cannot be flown), or
    when a check names the column of the way in use as the part closed. Within 2 m of
    that column's line nothing goes lower than the drone was then, 0.1 m allowed: no
    descent, and not PX4's landing.
  - *A stretch*, when a leg cannot be flown: every point more than 0.1 m ahead of
    where the drone stopped, in the leg's direction, to 2 m beyond the leg's end and
    within 2 m of its line. Nothing was seen there, so only the record knows of it.
  - *A place on the way back*, when a return check finds an occupied point
    on the body's path along a leg or down the takeoff column (section 4.4).
    The check identifies the first such point on each affected line, and the
    mission keeps that point. No leg of the way back is flown whose line passes within
    1 m of it, and PX4's landing is not asked for where it lies within 1 m of the
    takeoff column's line.

A level leg of a way that a round finds closed makes no entry: what closed it was seen,
and the keeper keeps that. A region round a leg the drone has not reached could take in
the point it stands at and leave it no way out; what was seen is exact.

A column or a stretch lies below the drone or ahead of it when it is made. A move that
starts outside one has no point in it. A move that starts inside one, because the
drone has drifted over its edge, goes no deeper: along the move the distance to the
entry's nearest edge never grows (0.1 m allowed). So a drone over an edge is not shut
in: it may leave by the way it came in, and may not go on into what failed. The keeper
gets columns and stretches with every point the mission asks about and holds its ways
and columns to them in the same way (rule 6).

**What follows**, and the tests hold every flight to it (AC21):

- *No move goes against the record.* The mission checks this itself, by arithmetic,
  before each of the six moves, and on a leg of the way back when a return check arrives:
  against the columns and stretches as above, and against the places said seen
  occupied. With the keeper answering or silent, whatever the map says by then, on a
  way, on the way back and on the last way.
- *Down a column only on a check.* A descent that is no leg flown before begins only
  in a column found good, whole, within 2 s, or over the takeoff point.
- *Where nothing allows a move, the drone holds* (4.4, no known safe way). Standing
  still is always allowed.

### 4.4 The terms of the decision table

**Detecting a sudden drop.** Use the distinct in-flight samples accepted by
`ChargeReading`, in order of their timestamps on the link clock. A repeated
cached value with the same timestamp supplies no new evidence. Charges are
fractions of a full battery. For example, a loss of 0.10 means ten percentage
points.

1. **Establish a baseline.** At sample time `t`, take the three newest samples
   at least 10 s old. Use the median by charge, keeping that sample's timestamp
   `tr` and charge `qr`. Apply the same operation to the first three samples
   of the flight to get `t0` and `q0`. For equal charges keep the samples in
   timestamp order. Use `r = (q0 - qr) / (tr - t0)` when
   `tr - t0 >= 20 s`. Otherwise use the configured `battery_rate`. Detection
   starts when three samples are at least 10 s old. At 1 Hz this takes
   12 s from the first sample. A drop during the first three samples can be missed.
2. **Flag a suspect reading.** If the charge at `t` is at or below
   `L = qr - r × (t - tr) - 0.10`, save `t` and **that numeric value of L**.
   Keep both fixed while awaiting confirmation.
3. **Confirm or clear.** Compare the next distinct sample through `t + 2 s`
   with the saved L. At or below L confirms the drop. A higher reading clears
   the suspicion. If no new sample arrives, confirm on the first tick at or
   after the deadline. Process a sample available exactly at the deadline first.
   A later recovery cannot undo a confirmed drop.

**Interaction with the ordinary return.** A suspicion belongs to the detector.
The mission stays in `Kept`. Continue the ordinary budget and missing-reading
checks wherever they apply. Waiting for confirmation must never delay a return
that is already due. Clearing a suspicion leaves any return in progress intact.

Keep running the detector on every ordinary route home, even when the budget
itself no longer runs (`_homebound`, `_backing_out` or `ReturnHome`). Preserve
the sample history, pending reading and deadline across a change of plan.
Subject to row 23, on the tick of confirmation take row 2 before any ordinary
decision or command. Capture the flown trail and progress on the active leg
before discarding the plan, including any ordinary return. Hold at the
**current** position and request checked ways from there. From this tick the
emergency owns the flight regardless of remaining charge. A landing already
requested from PX4 on an ordinary flight is outside this transition.
Section 6.3 gives the timing and interrupted-return cases.

**Limits of the detector.** At 1 Hz the reference is usually 11 s old. An extra
drain of about 0.9 percentage points per second can look like a step. A gap in
the data can age the reference for about 10 s after samples resume. After a
steady 4% per minute, 0.9% per second in total triggers with two missing samples
at the change of rate. A full battery in 150 s triggers with seven missing and
does not with five. Log the gap and reference age. With no pending drop, the
existing rule for lost readings still applies. Resume detection when readings
return. An earlier loss below threshold can raise the estimated drain and mask
a later drop. For example, after 9.9% lost at 25 s, a drop at 40 s may need to
be about 14% to cross the line immediately.

**The stop.** Set the hold target to the current position as `_brake` does. Send
the keeper this *stop point* and a new stop number. While braking, the drone
may travel a little further along the checked leg and come back. It *stands*
when it is within 0.5 m of the stop point and slower than 0.3 m/s. Plan each
route from that stop point.

**The heading.** In every phase, ordinary flight too, the heading sent to PX4 turns at 45°
per second at most, by the shorter side. The limit is on what is sent. The drone follows
it unevenly: up to 58° within one second in flight, and 67° per second for a moment. A
turn takes its torque from the lift, and the simulated drone hovers at 83% of its thrust.

At any stop (a confirmed drop, a brake, a hold, a turn for home), hold the **last heading
sent**, not the one the drone has at that moment. Amid a turn the drone is 12° to 21°
behind it (26° at most in three flights). Holding the heading it has would move the
setpoint back by that at once, against the turn, at the moment the lift is needed. So the
drone turns on by what it is behind, and no further. Tests of the stop use a vehicle that
lags in this way.

**The ordinary budget.** Budget each leg of a way home by the longest of three times, and
add 2 s for its end:

- its length at 3 m/s;
- what it goes down at 1.5 m/s, PX4's speed for coming down;
- its turn at 45° per second, from the last heading sent, or from the heading the leg
  before it ends with.

The three run at the same time, so the longest counts and not their sum. The leg being
flown counts what is left of the three, without the 2 s, as before. The landing stays at
0.4 m/s, and the reserve of 15%, the margin of 3% and the pilot's 60 s stay. The budget
and the way back read the same list of legs, so what is budgeted is what is flown.

**Before the drain is measured.** The drain is the flight's own once two of its samples lie
20 s apart (`battery_measure`). Until then no leg leads away from the takeoff point. The
drone stays where it took off to, at that height. What the plan has for it there it does
meanwhile: turns in place, photographs, scans, hovers and decisions. Then the leg begins.
A leg leads away if its end is 0.5 m or more from that point, straight up included. A plan
whose takeoff goes higher than 20 m is rejected before takeoff.

The wait ends by itself. While samples come it ends 20 s after the first of them. Where
they stop, the rule for a lost reading lands the drone 5 s after the last one. Too
little charge lands it as well. Either way it comes down where it is: the choice between
ways home begins with a measured drain. Nothing times out for the wait. A drop confirmed
during it is handled as anywhere else. A charge that has not fallen in those 20 s counts
as measured: a pack that tells whole percent may not have moved yet, and is then spent
slowly.

So every leg of an ordinary flight is budgeted at a drain this flight has shown. With a
steady drain and a full battery at takeoff, the way home is covered from the first leg on.
That holds for every pack whose drain is not itself told as a drop (a full charge in about
100 s or more). A drain that rises later is another matter
(section 5).

**A leg cannot be flown** when the drone has not come 0.5 m nearer its end in 5 s, or
the leg has taken twice its time and 5 s. The descent is a leg too, and cannot be flown
either once the drone is 0.5 m off the column's line.

**Descent and handover.** Descend at 1 m/s under mission control to 1.5 m.
The downward camera feeds the map throughout the descent. Request PX4 landing
at 1.5 m only if the column remains clear under the rules below. Start the
confirmation timer with the first request for this attempt. Hold the setpoint
and retry every second as in `Mission._land`. Retries do not restart the timer.
Until PX4 reports landing, a finding against the column cancels further
requests. Once PX4 reports landing, the mission can no longer stop it.

- *Something is found.* A round finds the column closed, or the descent cannot be
  flown. The drone stops at once and goes no lower there, now or later: the column
  below goes into the record.
- *Nobody looked.* No check comes for 2 s. Nothing was found. The drone stands 1 s (not
  if the keeper was waited for before in this emergency) and then goes on down, for as
  long as all four hold:
  1. the descent began on a check of the whole column no older than 2 s;
  2. nothing has been found against the column, before the silence or since;
  3. the drone is within 0.5 m of the column's line, and the vehicle is still the
     rule's: in Offboard, its state fresh, its position valid and not reset beyond
     following;
  4. the keeper keeps its veto: a check that comes later and finds the column closed
     stops the descent at once, at any height, as long as PX4 is not seen landing (4.5).

  Why on: the column was checked whole; standing spends a failing pack; the other way
  out is a climb and a flight home without a map; and PX4's battery action would not
  keep to the column (in the simulator a return at the critical level, climbing and
  straight). This is the one place where a way is flown on a check older than 2 s.

**The way back after an interruption.** Keep an ordered trail from takeoff to
the drone, including turn points partway along a leg. Its reverse gives the
remaining path home. Preserve the full flight history for reporting.

- As the drone flies new ground, extend the trail only as far as it has flown.
  Apply the existing `_way_back` loop and takeoff-column rules to reached
  waypoints. An intended arrival cannot close a loop.
- When retracing the last leg, shorten that leg as the drone moves towards
  its earlier endpoint. Remove it when that endpoint is reached. Identify
  the leg by its place in the trail and its direction in three dimensions.
  A crossing in plan view, proximity to another leg or a shorter distance
  home never authorises a shortcut.
- At confirmation, end the trail at the stop point. If the same tick satisfies
  the arrival test, account for that reached endpoint without starting the
  next ordinary leg. The end of the plan's own return is such an endpoint. The
  drone stops there before it lands, so it counts from when it was first
  reached, and a drone that has slid on goes back to that point only. Omit any
  zero-length leg. Give the keeper the remaining
  trail immediately, even while choosing a way. A planned destination alone
  gives no evidence of traversal.

| Motion at confirmation | If the emergency later enters `Back` |
|---|---|
| Retracing a flown leg, including the return from a mid-leg turn | Continue from the stop towards the earlier endpoint on that leg, then follow the remaining trail home. Omit the part already retraced |
| A planned return (`_homebound` or `ReturnHome`) on a leg without a proven reverse traversal | Reverse the portion flown to the stop, back to the leg's start. Then retrace the earlier trail. Discard the unflown remainder |
| Finishing a leg before turning back (`_backing_out` with `index == _flying_out`) | Until arrival, reverse only the portion actually flown on this new leg and retrace the earlier trail. After reaching the loop closure, use the shortened trail. The flag alone cannot establish a retrace |

**Executing the way back.** At confirmation, brake and try the search in
rows 3–5 even on an ordinary return. Only when the table directs entry to
`Back`, retrace the flown portions of all failed emergency routes, newest
first, to rejoin the saved trail at the first stop. Include a partial descent
as an upward return leg. Follow the original changes in altitude. Use the
remaining legs for the time bound in section 4.5. While in `Back`, start no
new way. At every waypoint apply rows 14–18, including the possible checked
descent and the record's veto. A blocked continuation cannot revive a
discarded leg.

**Return checks.** From confirmation onwards, send the remaining path to the
keeper and update it as legs are added or passed. Every round, the keeper
checks all remaining legs and the takeoff column for occupied space within
0.5 m of the centreline, down to 0.5 m above ground in the column. Report
the first occupied point on each affected line. Margins and unseen space
alone do not prohibit a flown leg. In `Back`, also assess the column at the
current position for descent.

Record an obstruction immediately in any state. Stop if already flying the
affected leg. At a return waypoint, wait up to 1 s for a return check made
while standing there. Without one, follow the flown trail subject to the
record and allow landing only over takeoff. After a missed check, skip
further waits at waypoints until checks resume.

**No known safe way.** The way back is cut short of the ground: its leg ahead, or the
takeoff column, is in the record, or the leg cannot be flown. This is not the silent
keeper's case, where nothing was found, and it is not answered by a landing: what was
found ahead or below is what forbids one. It has two parts, and the first has its limit.

- *NoWay, 5 s at most.* The drone holds where it stands, reports that it knows no safe
  way (where it holds, what ended the way back, what the keeper said of the column
  below), and gives the keeper the point as it gives a stop point. From a list for it
  that comes within those 5 s, checked within 2 s, the soonest way is taken, once: the
  *last way*. It is flown as any way is (4.3). Whatever ends it short of the ground
  ends the rule's choosing for good. A `complete` list that holds no way ends the wait
  at once: the drone holds still, no new frame comes (4.2), and no later list differs.
- *AwaitTakeover: flying by itself has ended.* No way taken in those 5 s, or the last
  way failed. The drone holds its position, at the point and the height it stopped
  at. The mission goes on sending that one setpoint, reports that the autonomous
  flight has failed and the drone must be taken over, takes no list, plans nothing,
  and starts no move again whatever comes later. It ends when the vehicle is no
  longer the rule's (row 23).

In simulation, only the hold in `AwaitTakeover` is exempt from
[the timeout rule](../CONVENTIONS.md#6-safety-coding-rules) under this design.
A timeout cannot make a blocked column safe. The autonomous search ends after
the bounded attempts above. The hold can continue until takeover, with the
existing checks in section 4.5 still active. PX4 may then return or land under
its own battery policy. Count the flight as a failure even if it eventually
lands safely (AC2, AC14), and report the observed outcome. Revisit this policy
and PX4 settings before real flight in M6.

### 4.5 The decision table and the states

One table says what the mission does. Its rows are grouped by state; "the record" is
4.3's, and every move in it is one of 4.3's six.

| Row | State | When | What the mission does | To |
|---|---|---|---|---|
| 1 | Kept, including ordinary return | The ordinary budget requires a return and there is no confirmed drop | Start the normal return with its reserve and lot limits. Keep monitoring the battery for confirmation | Kept |
| 2 | | Drop confirmed on a leg, while stationary, during a decision or hold, or on an ordinary return, before any ordinary PX4 landing request | Save progress on the flown trail as in 4.4, then cancel the plan. Hold at the current position and give the keeper the stop point. Issue no ordinary command on this tick | Stopping |
| 3 | Stopping: holds at the stop point | The drone stands, and a list for this stop, checked within 2 s, holds a way | Takes the soonest, on the lot or off it, of a list `complete` or not (the log says which), after checking by arithmetic that the list answers this stop, that every leg is at the stop's height, that the place is below the last point, and that the way does not go against the record (4.3). A way that fails this is passed over. Tells the keeper which way it took | Flying; Descending where the place is right below |
| 4 | | A `complete` list for this stop holds no way: nothing within 12 m may be landed on | The way back, at once | Back |
| 5 | | No way taken within 5 s of the stop, whatever lacks: the drone not standing, no list for this stop, a list older than 2 s, no way that passes | The way back | Back |
| 6 | Flying, LastFlying: a level leg of a way | The leg's end is reached | The next leg; over the place, the descent | The same; Descending, LastDescending |
| 7 | | A round finds closed a part of the way not yet flown; or the leg cannot be flown | Stops. The way has failed. Into the record (4.3): the column, where the check names it; the stretch ahead, where the leg could not be flown | From Flying: Stopping where it stands, after the first or second failure; Back after the third. From LastFlying: AwaitTakeover |
| 8 | | No check of this way for 2 s | Holds on the leg. The keeper is waited for once on a way in an emergency, 1 s at most | From Flying: Waiting, if the keeper was not yet waited for; else Back. LastFlying waits in itself, as rows 9 and 10 say; no check in that 1 s, or the wait used before: AwaitTakeover |
| 9 | Waiting: holds on the leg, 1 s at most | A check of the way comes | By what it says | Good: Flying, on along the same way. Closed: as row 7 |
| 10 | | No check in 1 s | The way back | Back |
| 11 | Descending, BackDescending, LastDescending: down a column at 1 m/s | 1.5 m is reached | Asks for PX4's landing, as today: the command every second and the setpoint held until PX4 is seen landing. Until then the drone is in this state still: of row 12 the round that finds the column closed and the 0.5 m off its line still apply; the leg's times and row 13 do not | Landing, once PX4 is seen landing |
| 12 | | A round finds the column closed, whenever it comes, as long as PX4 is not seen landing; or the descent cannot be flown | Stops at once, asks for the landing no more where it had been asked for, and goes no lower there. The column below goes into the record | From Descending as row 7: the next way level from where it stands, the way back beginning up the part flown. From BackDescending: Back, up the part flown, and no other column on the way back. From LastDescending: AwaitTakeover |
| 13 | | No check for 2 s | Stands 1 s if the keeper was not yet waited for (a check that comes: by what it says), then goes on down while the four conditions of 4.4 hold | The same |
| 14 | Back, following the remaining trail (4.4). At each waypoint check the column first | Short of takeoff, a return check made while standing here within the last 2 s finds the column good (rules 5 and 6), and no descent was tried on the way back | Descend here | BackDescending |
| 15 | | The record permits the next leg and either the return check made while standing here has arrived or the wait has ended under section 4.4 | Fly the remaining part of the leg towards the next return waypoint | Back |
| 16 | | The record blocks the next leg, including when a return check arrives in flight, or the leg cannot be flown | Stop or stay still. If the leg cannot be flown, record the stretch ahead | NoWay |
| 17 | | Over takeoff, the record permits its column and the return check has arrived or the wait has ended as in row 15 | Request PX4 landing from the return height as in row 11. Apply row 18 until PX4 reports landing | Landing, once PX4 is seen landing |
| 18 | | Over the takeoff point; its column is in the record | Does not land there, and asks for the landing no more where it was asked for | NoWay |
| 19 | NoWay: holds, reports that it knows no safe way, gives the keeper the point | Within 5 s the drone stands, and a list for this point, checked within 2 s, holds a way that passes row 3's arithmetic | Takes the soonest: the last way | LastFlying; LastDescending where the place is right below |
| 20 | | 5 s have passed and no way was taken; or a `complete` list for this point holds no way | Nothing more of its own | AwaitTakeover |
| 21 | AwaitTakeover: holds its position, reports that the drone must be taken over | Anything but row 23 | The one setpoint. No list, no plan, no move | AwaitTakeover |
| 22 | Landing: PX4 is seen landing; with the time limits it has today | On the ground | The report | End |
| 23 | Any state | The vehicle is no longer the rule's: it left Offboard other than into the landing the mission is asking for (PX4's battery action, another failsafe, a pilot; in Landing: it is in neither Offboard nor PX4's landing) or was disarmed off the ground; PX4 is not seen landing within today's limit after it was asked; or one of the mission's own checks in flight ended the flight (below) | Commands nothing more of this rule's. An existing check does what it does today. The report says which it was, the mode, and where the drone came down | TakenOver |

```mermaid
stateDiagram-v2
    [*] --> Kept: in flight
    Kept --> Kept: pending sample or ordinary return
    Kept --> Stopping: drop confirmed, including on return
    Stopping --> Flying: standing, a list for this stop, the soonest way
    Stopping --> Descending: the same, and the place is right below
    Stopping --> Back: a complete list with no way, or no way taken in 5 s
    Flying --> Flying: next leg
    Flying --> Descending: over the place
    Flying --> Waiting: no check for 2 s, the keeper not yet waited for
    Waiting --> Flying: a check within 1 s, good
    Waiting --> Stopping: a check within 1 s, closed, a failure left
    Waiting --> Back: no check in 1 s, or closed and it was the third failure
    Flying --> Stopping: found closed or cannot be flown, a failure left
    Flying --> Back: the third failure, or no check for 2 s with the wait used
    Descending --> Descending: no check for 2 s, stands 1 s if not yet waited for, then on down
    Descending --> Landing: at 1.5 m, PX4 seen landing
    Descending --> Stopping: found closed or cannot be flown, a failure left
    Descending --> Back: the third failure
    Back --> Back: next leg of the way back
    Back --> BackDescending: short of the takeoff point, a good column, no descent tried yet
    BackDescending --> BackDescending: no check for 2 s, as in Descending
    BackDescending --> Landing: at 1.5 m, PX4 seen landing
    BackDescending --> Back: found closed or cannot be flown, up again, no other column
    Back --> Landing: over the takeoff point, nothing against its column, PX4 seen landing
    Back --> NoWay: the leg ahead or the takeoff column is in the record, or the leg cannot be flown
    NoWay --> LastFlying: within 5 s a list for this point with a way
    NoWay --> LastDescending: the same, and the place is right below
    NoWay --> AwaitTakeover: 5 s and no way taken, or a complete list with no way
    LastFlying --> LastFlying: next leg, or the one wait of 1 s for a late keeper
    LastFlying --> LastDescending: over the place
    LastFlying --> AwaitTakeover: found closed, cannot be flown, or the keeper late beyond its one wait
    LastDescending --> LastDescending: no check for 2 s, as in Descending
    LastDescending --> Landing: at 1.5 m, PX4 seen landing
    LastDescending --> AwaitTakeover: found closed or cannot be flown, no lower there
    Landing --> [*]: on the ground
    AwaitTakeover --> AwaitTakeover: holds its position, decides nothing
    AwaitTakeover --> TakenOver: the vehicle is no longer the rule's
    Kept --> TakenOver: not in Offboard any more, or an existing check ends the flight
    Stopping --> TakenOver
    Flying --> TakenOver
    Waiting --> TakenOver
    Descending --> TakenOver
    Back --> TakenOver
    BackDescending --> TakenOver
    NoWay --> TakenOver
    LastFlying --> TakenOver
    LastDescending --> TakenOver
    Landing --> TakenOver: neither Offboard nor PX4's landing
    TakenOver --> [*]: this rule commands nothing and reports
```

One object holds the state, stop number, selected way, failure count, record,
remaining trail, progress on the active leg, clocks and whether a return
descent, a keeper wait or a missed return check has already occurred.

**The order in a tick.** Use the same order for every state.

1. Apply row 23 and the existing flight checks described below first. If they
   end control by this rule, issue no further command from it.
2. Take in the keeper's lists, route and return checks and any failure to fly a leg
   or descent. Record all findings before selecting a move. In `Kept`, update
   the detector, including its deadline, before evaluating the budget.
3. Take the first applicable row in the order below. Check every move, including
   a retry of a landing command, against the updated record (section 4.3).
   Only the selected action may issue commands on this tick.

| State | Its rows, in this order |
|---|---|
| Kept | 2 before 1. With only a pending reading, ordinary flight continues under its usual rules |
| Stopping | 3, 4, 5 |
| Flying, LastFlying | 7, 8, 6 |
| Waiting; LastFlying in its wait | 9, 10 (from LastFlying to AwaitTakeover, as row 8 says) |
| Descending, BackDescending, LastDescending | 12; the 1 s of row 13, where it is due; 11 |
| Back, at a waypoint short of takeoff | 14, 16, 15 once the local return check arrives or the wait ends (row 15) |
| Back, on a leg | 16 |
| Back, over the takeoff point | 18, 17 |
| NoWay | 19, 20 |

So a finding comes before an arrival: at a leg's end, at 1.5 m, at a point of the way
back and over the takeoff point, and as long as PX4 is not seen landing. A command
already sent may still be taken by PX4 after the asking stopped: the vehicle is then no
longer the rule's (row 23), and the report says so. What arrives once PX4 is seen
landing stops nothing (section 5).

**The checks the mission has today.** From the drop on, the states above take the
place of the plan's: the budget, the rule for a reading that stops, the plan's time
limit for a leg and the hold for a pilot do not act in them. The mission's own checks
in flight do, in every state but Landing and TakenOver, and not while PX4's landing is
asked for (from its first command a landing's checks are today's: `Mission._land`). They
do what they do today (`Mission.step`): with the
vehicle's state lost (no message for 30 s, or no valid position for 1 s) PX4 is asked
to land where the drone is; after a position reset that could not be followed, or when
the operator asks for a landing, the drone brakes and lands where it is. They are other
faults with rules of their own (section 2), and each ends this rule (row 23). In NoWay,
in AwaitTakeover and above a column found closed, such a landing may be into what was
found. This design does not change those checks; it says so here and in section 5.

**Time.** With t the time of a leg (its length at 3 m/s and 2 s; a column at 1 m/s),
the drone is on the ground, or PX4 is landing it, or it awaits takeover, no later than

- 5 s for each stop, three at most;
- the sum of (2 t + 5 s) over the legs of each way begun, three at most;
- 1 s for the one wait for a late keeper on a way;
- 1 s and (2 t + 5 s) for each leg of the way back;
- one column down and up again on the way back, (2 t + 5 s) each;
- 5 s in NoWay, and the sum of (2 t + 5 s) over the legs of the last way;
- for each asking, the time PX4 takes to be seen landing, with the limit it has today

after confirmation. The tests reckon this from the ways given and the points flown
and hold every flight to it (AC4).

**It ends.** The states fall into four groups, and no arrow leads from a later group to
an earlier one. *Choosing* (Stopping, Flying, Waiting, Descending): a way is begun three
times at most; a way has finitely many legs; every stop, wait and leg has its limit;
Waiting is entered once at most, since the keeper is waited for once. *Going back*
(Back, BackDescending): the points of the way back are finite and passed in one
direction; BackDescending is entered once. *The last way* (NoWay, LastFlying,
LastDescending): NoWay is entered once and lasts 5 s at most; one way is begun at most.
*The ends* (Landing, AwaitTakeover, TakenOver). A map that keeps changing stops nothing;
only a part of the way in use found closed does.

## 5. Risks

**Assumptions that can fail, and what then**

| Assumption | If it fails | Response |
|---|---|---|
| From the drop on, a keeper's round fits 0.4 s under Gazebo's load, and so does one still under way as the drop is confirmed | No way taken within 5 s of a stop: every sudden drop ends in the way back | Measured in every drop flight (AC10), with the distances to what was seen occupied kept from round to round. If it does not hold, work stops and this design is revised |
| A slow round in normal flight does no harm: the mission takes no way from its list, and it is over long before a drop | A drop confirmed during one waits for its end: one of 0.62 s, the longest seen, leaves about 0.9 s of the 1.5 s for the first list | The round under way is held to 0.4 s, the first list to 1.5 s with the wait included (AC10). Slower ones are told in every score |
| A place lies within 12 m | The way back: a flight on a failing pack until a point with a good column. On a narrow lot this is no rare case: on `close_neighbours` 24 of 69 positions had no place | AC9 sets a floor on the two scenes the flights are flown on; the report says how the flight ended. The figure for such a lot is set with the real site |
| The detector can distinguish a drop from noise | Two low readings, two high readings in a reference group or one low sample followed by silence can cause false alarms. An early drop, a marginal drop or an elevated baseline can mask a fault | Keep the 2 s confirmation deadline for simulation. With one missing sample, a recovery at 2.0 s clears the suspicion but one at 2.2 s comes too late. A longer wait also delays response to a real drop followed by silence. Test both sides in AC18 and revisit with real sample timing in M6 |
| The drone can stand where the drop is confirmed | In wind it does not stand within 5 s | The way back, and where a leg of that cannot be flown, NoWay |
| One lock keeps the keeper and the decisions apart | A deadlock or a starved keeper is a silent keeper | The way back; the tick takes no lock (AC8) |
| The keeper's six checks are right | A way is given that is not good | Random worlds judged by the test's own geometry (AC17, AC20); every way given on eight scenes judged on their truth (AC11) |
| The mission flies the way it said it took | It changes between ways in motion, or cuts across | The random flights follow the way announced, leg by leg (AC3) |
| 1 m beyond the margin is open enough | Too little, and the drone comes down 3 m from a wall; more, and fewer places are left | Measured offline with 2 m in its place: a way from 217 of 229 positions against 220. A figure for the simulator that can be set; with wind, position error and a real camera it is set again (M6) |
| Everything the map holds occupied higher than 0.5 m above the ground is a thing to keep 3 m from; the ground is at one height | A voxel wrongly occupied, or ground that rises more than 0.5 m, closes space that is open: fewer places; on the way back a leg not flown, and NoWay. A thing lower than 0.5 m is taken for ground. A crown first seen after the drop is held at a wall's 3 m | Measured offline (4.2); on truth in eight scenes (AC11) |
| The route flights of the ordinary return can be brought to their place by a drain that is no sudden drop (first reckoned offline, then flown twice in a row; section 6.6) | A case does not pass twice in a row in the simulator | Its plan or its steering is changed, never the rule: no switch and no looser figure. If a case cannot be made to pass, work stops and the owner is told |
| Nothing found is forgotten: what the keeper saw occupied stays occupied, and what the record closes stays closed (4.3) | A voxel wrongly seen occupied, or a thing that has moved away, closes space for the rest of the flight. A stretch closes 2 m round what lay ahead of a stop, also where the cause has gone; after a turn of more than 90° it can take in the leg flown just before the turn, and the way back is then cut at the corner: NoWay. A column closes 2 m round its line below the height it was made at: the takeoff column too where that is nearer than 2 m, and lower legs of the way back. A place within 1 m of a corner of the way back closes the leg into the corner too. A way back that the record already cuts far off is still flown up to the cut | Meant: what was found is not flown into on the word of a map that forgot it (AC21). What it costs in places is seen offline and in the flights (AC9, AC14) |

**What can regress.** The ordinary return (the same file changes), and its tests, whose
inputs change while what they assert stays: AC12. The tick's rate
and the decisions' time, with one more thread on the same processor: AC8, AC13. The
places `may_land` gives: AC11.

**What remains, and is not given by this work**

- *Between two rounds* the drone may fly on for nearly a second, about 3 m, towards
  something the frames already show. Every planned leg has this exposure today; L3
  closes it, and this design does not rest on L3.
- *The soonest of the candidates*, not of all places (4.1).
- *What the ground is.* Water or a glass roof low down is ground to the map.
- *The last 1.5 m*, and the takeoff column from the return's height, which are PX4's:
  what is found once PX4 is seen landing stops nothing, and a command sent just before
  something was found may still be taken. And everything below PX4's critical level.
- *A descent with a silent keeper* goes on with nobody looking.
- *What the keeper saw after its last check* before it fell silent (a round: a second
  with a keeper on time) never reaches the mission; and what it would have seen later,
  nobody sees.
- *The mission's own checks in flight* still land the drone where it is (4.5): for a
  lost vehicle state, a position reset or a landing asked for, also in NoWay, in
  AwaitTakeover and above a column found closed. They are other faults; lost link and
  lost localization are M4's later items, and this state is theirs to look at.
- *A pack that fails and a keeper that does not answer*, on a level leg, send the drone
  home along the legs flown, without a map, however near a place was.
- *Retracing the trail* may require a climb where the outward leg descended
  (L5). A planned shortcut home that has never been flown may be shorter.
  If a drop interrupts that shortcut and the search fails, reversing the
  flown portion and retracing the earlier trail may cost more time and
  charge than the pack has left. The remaining shortcut has no evidence of
  traversal and cannot serve as the fallback.
- *The first leg away* is not in open space (4.1, rule 3).
- *A narrow lot can have no place in reach.* On `owner_home`, the model of a real lot, the
  keeper finds no way from any of the 96 positions checked. By the scene's truth it is
  right: the nearest ground that keeps the distances of 4.1 is 12.4 to 25 m off, and 12 m
  is searched (4.2). There every sudden drop ends in the way back. AC14 flies on `basic`
  and `tree_corner`, where each drop so far found a way, so the way back after a sudden
  drop is shown by the random flights (AC21) and not in Gazebo.
- *AwaitTakeover* is a degraded end, not a safe one (4.4): shown in simulation only,
  and looked at again before real flight.
- *Detection takes time.* Ordinary flight, including a return, can advance
  between the first suspect sample and confirmation. If the ordinary landing
  request has already been sent, the emergency cannot redirect that landing.
  A drop confirmed across a gap may have been a fast drain.
- *A fast drain that is no sudden drop* goes home by the budget, and where the charge
  does not last PX4's action takes it: today's behaviour, and the next design's
  subject (section 2). The case is a drain that rises after it was measured. If it doubles
  for good as the drone turns for home, the drone can land with less than 15%. On `main`
  that needs a long trail (8% at worst). With the turns limited, many short turnabouts do
  it too: 5.5% on a plan with 29 in a row, where a kept inspection has at most 5. **Look at
  this again before real flight**, with the endurance and the drain measured on the real pack.

**Design decisions.** These choices apply to the simulator.

1. Use the provisional threshold of ten percentage points below the predicted
   charge. Confirm on the next sample or after 2 s of silence as in section 4.4.
2. Choose the fastest checked route even with ample charge. Permit a neighbour's
   ground with no preference for the owner's lot.
3. Continue an active descent during keeper silence only under all four
   conditions in section 4.4.
4. Add 1 m to each clearance margin for open space.
5. Leave continuous drain below the drop threshold to the existing budget.
   A separate design will address insufficient range without a sudden drop.
6. **Timeout exception approved by the owner on 2026-12-23.** In `NoWay`,
   wait at most 5 s for one last route. If none is taken or that route fails,
   enter `AwaitTakeover`. The hold has no timeout. It ends on takeover or
   when an existing flight check ends emergency control (section 4.5, row 23).
   The flight counts as a failure. All other time limits remain in force.
7. Limit the heading sent to 45° per second in every phase, count turns and descents
   in the ordinary budget, take off to 20 m at most, and leave the takeoff point only
   once the flight has measured its drain (section 4.4). Leave a drain that doubles
   after that as a known limitation of the simulation, looked at again before real
   flight. Accepted by the owner on 2026-12-24.
8. Keep drop detection enabled throughout acceptance. Use a 150 s default for
   `BATTERY_FAST` and adapt the inputs of ordinary return tests (section 6.1).

## 6. Acceptance

The PR includes the keeper, mission logic, fault injection, scoring, tests and
recorded flights. Every protection stays on. A test can choose an input or
inject a failure such as the silent keeper in AC19. It cannot bypass a
protection or loosen a threshold to pass. Expected results must be independent
of the logic under test.

Three test arrangements use geometry and searches implemented by the tests
independently of the mission, keeper and planner.

- **Random worlds** exercise the keeper alone. Generate zones with margins,
  occupied boxes outside zones, free space observed by the test's own rays,
  varied starts, closed columns and blocked stretches.
- **Random flights** exercise the mission and keeper together. Include ground
  beyond the lot, instant and gradual drops, trails that rise and fall, the
  three interrupted returns in section 6.3, and a keeper that is late, silent
  or resumes. Independently simulate failure to make progress on a clear leg
  (section 4.4) and discovery of an obstacle. Add obstacles at least 6 m
  ahead on current and future legs, on the way back,
  and in descent and takeoff columns. Clear some from the map again. Deliver
  findings on any tick, including at arrival. Drop some landing commands. In
  these flights PX4 accepts the others in the same tick. AC15 separately tests
  delayed acceptance. Exclude obstacles that appear on the path after the last
  observation before silence, or in a column after the last observation before
  an accepted landing command. The mission has no evidence of them.
- **Synthetic lists and checks** exercise mission decisions in isolation.

### 6.1 Test inputs and evidence

`BATTERY_DROP=<part>` removes that fraction of a full simulated charge at 20
percentage points per second when `BATTERY_STEP=<pattern>` matches. Keep the
injection record and check the actual change in the readings (AC1, AC14).
`BATTERY_STEP` alone changes the drain rate for an ordinary return test.

| Existing input | Ordinary return coverage with detection active | Emergency coverage |
|---|---|---|
| `BATTERY_STEP` alone, formerly 40 s per full charge | Default to `BATTERY_FAST=150` s. Check the actual samples for gaps and drops | Retain the 40 s rate in AC18 |
| `loop`, `hover`, `home`, `away`, `hold` | Adjust the drain and, where necessary, a wait or a leg length to reach the intended decision | Replay the original 10 s or 20 s rate offline in each setting (AC5) |
| Two unit tests that hold charge at 5% | Start lower or drain gradually to exercise the same route choice. Keep the separate single-reading dips to 20% and 30% followed by recovery | Retain the sustained step to 5% in AC18 |
| Short packs and random draws, including a 90 s pack and early gaps on 120 s or 160 s packs | Adjust only inputs that the independent detector classifies as drops. Preserve every case, assertion on behaviour and minimum coverage count | Replay the original positive traces through the detector (AC18) |

**Controlling the input.** Fixed rates can trigger the budget on a different
leg when takeoff takes longer. A test may use the mission's reported margin
to time a change in simulated drain, as `blind` times its fault. It may never
use that margin to decide whether the answer was correct. Freeze the plan
and injection policy for both consecutive runs. If a case cannot be made
repeatable, report it to the owner and stop as in section 5.

The first round of the route flights (`log/eval_battery/20261225-011900`) did not hold `home`
to this. Seven of the nine passed. In `hover` PX4's simulated battery had stopped: not valid.
`home` failed by its input: it is to meet the budget on its last leg, and the charge is held
1.5% above the line in the hover before. The simulated battery takes up a change of its drain
over about two seconds, while the line rose by up to 0.8% a second as the measured drain
did. The charge fell through the line, and the drone turned home from the hover, as the
rule says, and landed with 55.5%. The last 4.5% above the line are now approached on a drain
of 1000 s a charge instead of 250 s. Nothing else changed: no rule, no figure of a scorer. The
offline test had no such lag. It has now, and `home` fails it with the old steering at each of
the ten sample times. All nine cases are flown again, twice in a row, with the new steering.

**Judging a route.** Identify the expected phase and leg or hold in the test plan
before flight. Record the time, active leg and phase **before** each decision
changes the plan. For the first five cases, match the first budget decision to that
occurrence and the true pose at that time (within 1 m of the leg or stationary
point). Passing the same coordinates earlier or later does not count. Check the
decision and the subsequent route against the true trajectory.

| Case | Required ordinary decision |
|---|---|
| `loop` | Finish the leg closing the loop, then take the single leg back |
| `hover` | Leave the hover and use the plan's own return |
| `home` | Recognise that the current leg already leads home and finish the plan |
| `away` | Turn back along the flown trail before finishing the outbound leg |
| `hold` | Cut short the wait for the pilot and retrace the flown trail |
| `turns` (new) | None. Twelve legs of 3 m from side to side, then one of 4 m that times out halfway. On a steady drain the whole 60 s wait is flown out. Then retrace the flown trail: thirteen legs, each facing another way than the one before |

**Judging `turns`.** This way home begins when the wait is over, not with a budget
decision. The other routes are judged to 2 m: with legs of 1.5 m the second review passed a
straight line home through that scorer, and the third a line down the middle through this
one. So the legs are 3 m, the middle is 1.5 m from every end, and the case is judged by
itself, from the true poses and from two records the mission writes, `hold` when it begins to hold
and `return` when it begins a way back. All five must hold:

1. One hold is recorded, on the thirteenth leg, because that leg timed out. The drone was
   truly within 1 m of the leg. No budget decision is recorded in the whole flight.
2. The way back begins 60 to 61 s after the hold.
3. The thirteen legs back are flown in their order. Each counts once the **true** heading
   is within 20° of the leg's direction with the drone within 1 m of its end, after the leg
   before it has counted. A leg left out leaves a turn too few.
4. The seconds flown are no more than the seconds budgeted. Both run from the `return`
   record to disarmed, on the link clock.
5. The seconds budgeted are the sum of section 6.2 to within 1 s. The scorer works that sum
   out from the case's own points and the true place and heading at the start.

The scorer passes the case flown offline. It must fail each of these: a straight line home,
a line down the middle that turns at each leg,
any one leg or any two neighbouring legs left out, two legs in the wrong order, every leg
flown without turning, a wait of 50 s, a hold on another leg, a turn for the battery, more
seconds than budgeted, and a budget that is not the sum. The other routes' scorer must fail
a way home that cuts a corner (`away` and `hold`, the two with corners).

`early` now loses its reading over the takeoff point, 15 s after the takeoff began, while the drone
waits for its drain.
It must still land 5 s after the last sample, and never be more than 1 m from that point.

**Judging the input.** Write a trace from takeoff through landing with start
and end markers, sequential record numbers, distinct samples delivered to
the mission with their original timestamps, and the times of suspicions,
confirmations and commands. Keep file I/O off the control loop. Use the link
clock for detection and align events with simulation truth for scoring. The scorer independently
applies section 4.4 to the samples, including the timeout. It must distinguish
a gap in telemetry from a truncated log. A missing marker or record fails AC12(c).
For ordinary budget tests a confirmed drop by either the scorer or the mission
fails the case. Keep the independent true-charge checks in the random flights
and the landing reserve checks. The following calculation tests the budget
itself, including whether it sends the drone home too early.

**Which flights count.** A flight is evidence for the version proposed for merge as long as
nothing it depends on has changed since. The kind of change says what to do again:

| What changed since the flight | What is done again |
|---|---|
| Documents only | Nothing |
| A scorer | Every flight it judges is scored again with the final scorer |
| Unit tests | Those tests |
| How a fault is injected, or a scene's configuration | The flights of the cases it touches |
| Code that flies | The flights of every case it can affect |
| Something whose reach cannot be told | The flights of every case it might affect |

Two passes in a row count only if both were flown with the same flight logic and the same
injection, as far as either bears on the case. Each flight keeps its commit, its run id, its
configuration and its raw records. Every flight flown for acceptance is reported, also one
that failed or was not valid. Nothing else runs on the machine meanwhile.

**The keeper's time (AC10), changed during acceptance.** The check had held every round of a
flight to 0.4 s. Two acceptance flights at 68f1213 broke that, both in normal flight, minutes
before the drop:

| Flight | The round | Before the drop | Else |
|---|---|---|---|
| `20261224-202700`, turnabout | 0.495 s | 471 s | The turn was not met: counts for nothing. The whole machine was slow |
| `20261224-210033`, silent keeper on `tree_corner` | 0.557 s | 463 s | All else passed. A decision was running in the same process; that this made it slow is likely, not shown |

As the design then asked, the flights stopped. In the 32 drop flights of 2026-12-24, 4 of
15,922 rounds that were over before the drop took more than 0.4 s, 0.620 s at most. The 877
rounds after it took 0.293 s at most, the three under way as it was confirmed 0.063 s, and
all 32 first lists were there within 0.41 s.

The mission takes a way only from a list made for the stop it is at, so it uses no list made
in normal flight. What such a round can do is hold up the first round after the drop: the
keeper does one at a time. So the limit now binds the rounds an emergency depends on:

- *Over before the drop was confirmed:* told in the score, with the longest and how many
  took more than 0.4 s. Fails nothing.
- *Under way as it was confirmed, or after it:* 0.4 s at most.
- *From a stop to its first list:* 1.5 s at most, now with the wait for the round before it.

The median over all rounds and the complete list stay as they were. A round is over, for the
scorer, by the second tick recorded after it, which is a little late and never early.

This lowers a check after a flight had failed it. It is done because the old limit on normal
flight protected nothing that the limits above do not. The first verdicts stay with the
flights and are reported. Not chosen: no round while a decision runs. That changes code that
flies, sends every flight up again, and does nothing for a slow machine.

**The turnabout (AC14).** The fault that stopped the first flights has a named case of its
own, `turnabout`, on `basic`. The charge is dropped about one second into the first leg of
6 m or more that is flown among the photographs, facing the way it goes. The battery lasts
1500 s: on the default one the first low reading (74% in a trial flight) still covers the
way home. Here the first low reading makes the ordinary budget turn the drone for home. The way back lies behind it, so
that turn is a turnabout. The next reading confirms the drop.

A flight counts for this case only if the turn was really met. The scorer decides that
from the trace's record of the return and from the **true** heading, never from the
heading the mission sent:

1. the first leg of the ordinary return began 0.5 to 1.5 s before the confirmation;
2. it asked for a turn of 120° or more from the true heading at that moment;
3. at the confirmation 60° or more of it were left, and the drone was turning at 20° per
   second or more.

The kept flights show that these conditions tell the case. They hold for the three flights
that sank (turns of 174° to 176°, 106° to 119° left, 97 to 124° per second) and for
`-045259` (152°, 134°, 27° per second). They hold for no other of the 23 drop flights
checked. A flight that misses the turn is reported with its figures, counts for nothing and
is flown again. A flight that breaks a margin fails, whether it met the turn or not. After
three flights in a row that miss it, stop and mend the input.

### 6.2 Independent budget calculation (AC7, AC12)

Use isolated decision snapshots with fixed inputs. No feedback controls these
tests. The plan at 4 m altitude goes north from home through 30 m towards
45 m, with a hover at 45 m before returning home. Set the drone at 36 m,
heading north. Only the points at 0 and 30 m have been reached. For the hold
cases the leg timed out at 36 m. Two more hold cases have their own trail:

- *Short legs.* 0, 30, 33 and 31 m have been reached, always heading north. The leg
  from 31 to 37 m timed out at 34 m. On the way back each of the first three legs
  turns about.
- *High up.* 0 and 30 m have been reached at 4 m, then 30 m at 22 m, straight up. The
  leg to 45 m at 22 m timed out at 36 m. The way back comes 18 m straight down.

Use 3 m/s, 1.5 m/s coming down, 45° per second for turning, 2 s per return leg
for stopping, 0.4 m/s for landing, a 60 s pilot wait and a steady drain of 0.25
percentage points per second. A leg takes the longest of its length, its descent
and its turn (section 4.4). The return
threshold adds 15 points of reserve and 3 of margin to the estimated cost.
The decision to continue budgets the remaining outbound distance and the
return from its end. In a hold, budget only the remaining wait and the return
from the current position. Landing takes 10 s in every case.

| Snapshot | Seconds calculated by hand | Cost | Return threshold | Readings below / above |
|---|---|---|---|---|
| Continuing towards 45 m | 60 + 9/3 + (max(15/3, 180/45) + 2) + (30/3 + 2) + 10 = **92** | 23% | 41% | 40.9% / 41.1% |
| Just entered `HOLD` | 60 + (max(6/3, 180/45) + 2) + (30/3 + 2) + 10 = **88** | 22% | 40% | 39.9% / 40.1% |
| After 20 s in `HOLD` | 40 + (max(6/3, 180/45) + 2) + (30/3 + 2) + 10 = **68** | 17% | 35% | 34.9% / 35.1% |
| Just entered `HOLD`, short legs | 60 + 3 × (180/45 + 2) + (30/3 + 2) + 10 = **100** | 25% | 43% | 42.9% / 43.1% |
| Just entered `HOLD`, high up | 60 + (180/45 + 2) + (max(18/3, 18/1.5) + 2) + (30/3 + 2) + 10 = **102** | 25.5% | 43.5% | 43.4% / 43.6% |

Use ten independent snapshots, one for each reading in the last column.
For the 88 s case, construct `HOLD` and query the budget at the instant of
entry, before advancing the clock. One 50 ms tick later the expected value
is 87.95 s. Supply 21 samples at 1 Hz ending at the specified charge after
20 s of steady drain. Use the table's constants as expected values. Compare
both seconds and charge from `battery_needed` to them before checking the decision. Allow only
floating-point roundoff. Below the threshold the drone must turn back
immediately, through the last point it reached. Above it the drone must continue the leg or stay in the
hold. Reusing the mission's path, time or rate helpers to derive expected
values would hide the very error this test checks.

As a negative control, add a second 60 s pilot wait to the hold budget. This
adds 15 percentage points at this rate. The changed calculation must fail
both the cost check and the above-threshold decision check when tested
separately. Removing the wait must also fail the tests. So must leaving out
the turns, and taking a descent to be as fast as a climb.

**The worst battery for a way home (AC12).** The snapshots check the sum. This
checks that the sum is enough. Fly random plans of 3 to 30 short legs, most of
them turning about, some up to 25 m high, with the last leg timed out. The
vehicle is as slow as the one in Gazebo: 0.8 s behind the setpoint, 1.5 m/s
coming down, 0.3 s behind in heading, landing at 0.4 m/s. For each plan find
the smallest battery on which the drone still waits its whole 60 s, by trying
batteries. That flight starts for home with nothing to spare. Every flight on
the way there must land at the takeoff point with 15% or more by the true
charge. The seven plans known to land short with a budget that leaves the turns
out are always among them. The older random plans use a vehicle that turns at
once and flies at 20 m/s, which is why they never showed this. They stay as
they are.

**A short battery, found out in time (AC12).** On the same slow vehicle, fly the plan of
the second review: 30 legs, 1.8 m on and 0.6 m back in turn, all facing one way, then a
hover of 5 s and the way home. All its turns fall on the way back. The drain is steady,
nothing times out and there is no fault. With a full charge in 105, 125, 150, 160 and
200 s, and in 100 s from a takeoff to 20 m, the drone must turn back for the battery and
land at the takeoff point with 15% or more by the true charge. So must 60 random plans
of short legs on batteries of 100 to 260 s.

The wait has a test of its own, on plans with work at the takeoff point, without it,
straight up, and off by steps of 0.4 m. By the test's own account of the samples, no leg
leads away before two of them lie 20 s apart. A drone with nothing else to do there
leaves within 3 s of that. A reading that stops, or too little charge, ends the wait with a
landing there, also from 10 m up where the plan's own legs would be down sooner. A takeoff
above 20 m is rejected, and a climb to 30 m after one to 20 m is not.
Where the wait takes flights out of the count of an older test, add flights. Do not
lower the count.

### 6.3 Decision priority and interrupted returns

Use the running snapshot of section 6.2 with a **different** sample history.
Start the in-flight series at 100% at 0 s, draining 0.25 percentage points
per second through 39 s. At 40 s the prediction is 90% and the frozen line
is 80%. Hold the observed pose fixed for these decision ticks and keep
vehicle state fresh. Only battery samples can be missing. The budget column
gives the first return decision in isolation, calculated from the fixed
inputs, so a test can establish a tie without disabling detection.

| Reading at 40 s | Next distinct reading | Budget alone | Required result |
|---|---|---|---|
| 74% | 73.75% at 41 s | Due at 40 s | Begin ordinary return at 40 s. Interrupt it and enter `Stopping` at 41 s |
| 78% | 71.75% at 41 s | Due at 41 s | Enter `Stopping` at 41 s without issuing an ordinary return command |
| 78% | 77.75% at 41 s | Still sufficient at 41 s | Enter `Stopping` at 41 s regardless of charge |
| 74% | 89.75% at 41 s | Due at 40 s | Clear the suspicion and keep the ordinary return already in progress |
| 78% | None through 42 s | Still sufficient at 42 s | Confirm at 42 s even if the cached sample is repeated every tick |
| 78% | 89.5% at exactly 42 s | Still sufficient | Process the recovery before the timeout. Stay in ordinary flight |

For example, at 40 s a 74% reading implies a measured rate of 26/40
percentage points per second. The threshold is `92 × 26/40 + 18 = 77.8%`.
At 78% the threshold is only 68.6%. In the tie case the next reading
raises it to `92 × 28.25/41 + 18 ≈ 81.39%`. Check the sequence of decisions,
the first emergency hold at the current position, and the absence of any
further ordinary command from confirmation onwards. Test this interrupt
both while retracing a trail and while already following the plan home.

Also replay the old `home` input (10 s per full charge) and each of the other
four route inputs (20 s) offline. Establish the confirmation tick independently
from the actual samples. Each trace must reach confirmation before an ordinary
PX4 landing request. A trace without that event cannot establish priority.
Allow an earlier budget return. From confirmation onwards only the emergency
may direct the flight, subject to row 23. Keep a separate test that an ordinary
landing already requested is left to the existing landing logic.

**Interrupted returns (AC3, AC4, AC5, AC21).** Run each named case at a
constant altitude. Give the mission an empty, complete list, a clear return
path and no suitable intermediate column. Compare the fallback sent to the
keeper, the commanded legs and the trajectory up to the takeoff column with
the expected path. Use coordinates
in metres relative to takeoff. A scalar gives north at zero east.

| Case | History and confirmation point | Expected way back |
|---|---|---|
| Retrace in progress | Fly 0 → 30 → 45. With work left, the budget starts a retrace. Reach 30 and confirm at 15 on the way to 0 | 15 → 0. The remaining horizontal length is 15 m. Going via 30 would cost 45 m and must fail |
| Unflown planned return | Fly (0,0) → (30,0) → (30,30). Start the direct diagonal home and confirm at (15,15) | (15,15) → (30,30) → (30,0) → (0,0). No continuation down the unflown diagonal |
| Finishing the leg before returning | Fly (0,0) → (10,0) → (10,30) → (40,30) → (40,0). A hover is planned after returning to (10,0). The budget elects to finish that leg and go home. Confirm at (25,0) before reaching (10,0) | (25,0) → (40,0) → (40,30) → (10,30) → (10,0) → (0,0). The unflown remainder cannot close the loop |

Confirm a drop on every tick from 1.5 m before the takeoff point to the landing
request, for plans that end with `ReturnHome` and with `Land`, at the takeoff's
height and above it, stopping at the point and sliding 0.8 m past it. Once the
drone has passed the arrival test there, the way back holds no point away from
takeoff.

Repeat the first case with a finding on the remaining 15 m and no safe
column at the stop. Expect `NoWay` without a command into the blocked leg
or back towards 30. In another run fly part of a checked emergency route
from the 15 m stop, then lose keeper checks through the wait in rows 8–10.
Retrace that portion to 15 before continuing towards 0.

Within the 1,000 random flights, independently reconstruct the expected
remaining trail from the test's motion history and turn points. Count
confirmations during each of the three motions separately. For each motion
assert a nonzero count that reaches `Back` and exercises the first return
leg. Check direction, waypoint order and progress against that trail (AC3),
compute the deadline from it (AC4) and apply the independent veto checks
to the remaining legs (AC21). A sample that only enters `Stopping` cannot
satisfy these coverage counts.

### 6.4 Named regression cases

**Simultaneous events (AC5).** Deliver both events on the same tick unless
the case explicitly spans a landing request.

| Events | Required action |
|---|---|
| Reach 1.5 m and receive a closed-column finding, in each of the three descent states. Also test reaching 1.5 m while 0.5 m off the line | Stop, record the column and send no landing command |
| Reach 1.5 m when the check reaches 2 s of age and the one wait remains available | Hold first |
| Lose the first landing command and then receive a closed-column finding before PX4 reports landing, both in a descent and over takeoff | Cancel retries and follow row 12 or 18 |
| With a landing asked for and not taken, in each of the three descent states and over takeoff: receive a finding against the column on the tick the drone leaves Offboard for another mode, is disarmed, or reaches today's limit for PX4 to be seen landing | Row 23: no further command or setpoint. The finding decides nothing |
| Reach a leg end in `Flying` or `LastFlying` as a check closes the route or reaches 2 s of age without a fresh check | Apply row 7 or 8 before any next leg or descent |
| At a return waypoint the next leg is blocked but the column is good and the one descent is available | Descend there |
| Arrive at a return waypoint as the keeper reports the next leg occupied | Do not begin that leg |
| Arrive over takeoff as the keeper reports its column occupied | Send no landing command |

**Eight sequences (AC5).** Exercise each separately.

1. The keeper is one round late. Continue on the same route.
2. Use the single wait during descent. A second loss of checks on a level
   leg sends the drone straight to `Back`.
3. The first leg away from an obstacle fails. Take a different first leg.
4. Several routes share the failed leg. Take none of those routes.
5. The third failure is a descent. Retracing the path cannot reopen that column.
6. The plan includes an unflown route home. Retrace only the flown path.
7. The leg ahead is blocked. Start down a checked column on the way back,
   stop above a newly detected obstacle, retrace the descent upwards and
   enter `NoWay` at the top. A last route must avoid that column.
8. Drift 0.6 m from the descent line while the keeper is silent. Stop.

**Isolation from ordinary flight (AC15).** Use paired snapshots for each of
the 12 states after confirmation. Cover `Stopping`, `Flying`, `Waiting`,
`Descending`, `Back`, `BackDescending`, `NoWay`, `LastFlying`,
`LastDescending`, `AwaitTakeover`, `Landing` and `TakenOver`. For each state
exercise these four ordinary triggers separately.

1. Charge below the ordinary return threshold.
2. Battery readings absent for over 30 s with fresh vehicle state.
3. The old plan's leg deadline has expired.
4. The ordinary wait for the pilot has expired.

Verify each trigger on an eligible ordinary flight in `Kept` first. Then
compare each emergency snapshot with its control, varying only the trigger.
Keep emergency timers, keeper inputs and vehicle authority identical. Use
already expired ordinary deadlines in short-lived states. In all 48 pairs,
both runs must produce the next state, chosen route, record, setpoint and
commands required by the applicable emergency row in section 4.5.
In `Landing` retain PX4's landing logic. For terminal `TakenOver` check
the final output and that no ordinary command stream restarts. Assert
coverage per state and trigger, including a pending landing request in the
applicable states. Keep takeover and existing flight checks active (row 23).

Also hold in `AwaitTakeover` for more than 60 s with a closed return leg,
fresh vehicle state and Offboard retained. Cross the ordinary budget
threshold, then stop battery samples for more than 30 s. Until takeover,
only the original hold setpoint is allowed. The veto and failed outcome
must persist. On takeover, stop sending setpoints.

**Detector boundaries (AC18).** Except where specified, use 1 Hz samples,
a baseline drain of 4% per minute and the configured rate of 1/900 per
second. Count time from the first in-flight sample. Losses below are extra
percentage points of full charge. A stated drain rate replaces the baseline.
Run each listed variant separately.

| Input | Expected result |
|---|---|
| Instant loss of 10.5 points at 70 s and at 300 s, or 10.2 at 70 s | Confirm |
| Instant loss of 9.5 at 70 s and at 300 s | No confirmation |
| At 15 s, lose 9, 10.2 or 11 points | Only 11 confirms |
| Lose 11 in 2 s after 70 s, 12 in 9 s, or 12 across a 12 s gap | Confirm each |
| Lose 12 over 15 s, then 11.5 at once 100 s later | Only the later drop confirms |
| Lose 10.1 inside a 30 s gap, then supply two readings 1 s apart | Confirm on the second reading after the gap |
| Lose 30 at 8 s | First suspect reading at 12 s, confirmation at 13 s |
| Lose 30 with the second reading of the flight | No confirmation |
| One sample 15 points too high or too low, then recovery. Also try a high at 300 s with the 301 s sample missing | No confirmation, including at 310 and 311 s |
| Lose 10.5 at once 100 s after one sample 15 points too low, or at 70 s after an initial sample 15 points too high | Confirm the drop in each case |
| Ten minutes of steady drain, or double the drain with all samples or across a 40 s gap | No confirmation |
| Start at 70 s with a drain of 0.9% per second. Test all readings, two missing at the start and 13 s without readings | Confirm only the two gap cases and log the gaps |
| Start at 70 s with a 150 s pack. Omit zero, five or seven consecutive samples immediately after 70 s | Only seven missing triggers confirmation. Log the gap |
| Begin draining a full charge in 10, 20 or 40 s at 40 s of flight | Confirm within 4, 5 or 7 s respectively |
| Set charge to 5% at 40 s and keep it there | Confirm on the next reading |
| Drain from takeoff at a full charge in 90 s or 110 s | Confirm at 13–14 s for 90 s only |
| No sample follows the first suspect reading | Confirm after 2 s as in section 6.3 |
| One low reading at 40 s, then recovery to the baseline at 42.0 s or 42.2 s. Tick every 50 ms | Only the later recovery results in confirmation at 42.0 s. Keep the emergency active when the recovery arrives |

### 6.5 Acceptance checks

<!-- Agree on the first three columns before coding. Replace Pending with actual results
     and evidence before opening the PR. -->

| ID | Condition and expected outcome | How to verify | Observed result and evidence |
|---|---|---|---|
| AC1 | Without a recorded `BATTERY_DROP` injection and a corresponding observed loss, the drop scorer reports “not injected” and cannot pass the flight. A fast ordinary drain alone does not prove injection | Run `sim/fault_check.py drop` on the two retained flights `20261220-161931` and `20261220-164355`. Test absent injection records and recorded injections with no observed loss in `sim/test_fault_check.py` | Pass. Both retained flights: “NOT INJECTED: no drop is recorded in battery.txt”, FAIL. The missing record and the record with no loss are cases of `sim/test_drop_check.py` (the drop scorer's tests are there, not in `sim/test_fault_check.py`) |
| AC2 | The scorer fails a drop flight that ends on a roof, under a crown, within 1 m of a house or away from the place it named; one that goes lower in a column after the mission recorded it closed (0.5 m allowed for the stop); one that ends awaiting takeover, wherever the drone came down afterwards; one that rises above the start of the way it is on; one whose first leg goes nearer a wall it began beside; and one that leaves the lot before the drop was confirmed | Unit tests on traces made for each, in `sim/test_fault_check.py`; the count of cases is asserted | Pass. 30 ways to fail, each failing for its own reason, the count asserted (`sim/test_drop_check.py`, `test_a_flight_with_one_thing_wrong_fails_for_it`) |
| AC3 | The way announced is the way flown, and the whole flight is safe by geometry. In 1000 random flights, from the drop on: (a) between a way's announcement and its end every position is within 0.5 m of that way's own line (start, legs in their order, column), and the progress along it never goes back by more than 0.5 m; the last way is a way in this; (b) a way is announced only with the drone standing within 0.5 m of its start; (c) on the way back every position is within 0.5 m of the independently reconstructed remaining trail (section 6.3), in the required order and direction, or in the one column gone down on the way back: down, and where that fails up again; (d) every way announced is, by its own line and the test's own distances, as the six rules allow against the boxes known at its stop; and the path flown, straight between each two positions and sampled every 0.1 m, is in no box and never more than 0.5 m above the start of the way it is on; (e) off the lot only after a sudden drop | `pytest src/wukong_mission/test/test_way_down_flights.py`; Assert the three interrupted-return counts in section 6.3 and counts for the place right below, a first leg away, a failure followed by another way, each of the four ways into the way back (rows 4 and 5, a third failure, a late keeper), a way back that climbs and one that comes down, a descent on the way back, a box on a leg and in a column, a box only seen, a last way, a place off the lot | Pass, 1000 flights. Counted: right below 539, a first leg away 280, another way after a failure 661, the way back after a list with nothing 233, no list 78, a third failure 114, a late keeper 19; a way back that climbs 244, one that comes down 106; a descent on it 22; a box on a leg 48, in a column 461, only seen 49; a last way 106; off the lot 112; back along the trail from a retrace 67, a planned return 43, finishing a leg 20 |
| AC4 | It ends. In the same flights each ends on the ground or in AwaitTakeover; three ways begun at most; the one wait for a late keeper on a way (row 8) used once at most; the way back entered once at most and no way begun on it; one descent on the way back at most; NoWay entered once at most and left within 5 s; one last way at most; NoWay only where, in the test's own world, the leg ahead of the way back or the takeoff column held a box, lay in the record or could not be flown; nothing commanded in AwaitTakeover but the one setpoint; a map that changes every round away from the way stops nothing; and the deadline in section 4.5 met by touchdown, confirmed PX4 landing or AwaitTakeover, using the test's own clock and route lengths including the remaining trail for each interrupted return (section 6.3). After a confirmed handover also require touchdown in the simulated flights within the existing landing timeout | The same test, by the test's own clock and count; counts asserted for flights that end on the ground by a way, by the way back and by a last way, and in AwaitTakeover | Pass, the same flights: down by a way 518, by the way back 123, by a last way 19, waiting for a takeover 302; 38 ended before the drop was due |
| AC5 | Exercise all 23 rows and every alternative of section 4.5. Check the action and next state for each, including row 2 in each listed phase, rows 6–8 and 11–13 in each applicable state, all six timing cases and five offline route replays, the named interrupted returns and their failure cases in section 6.3, and the simultaneous events and eight sequences in section 6.4 | `pytest src/wukong_flight/test/test_way_down.py -k "row or tie or chain or priority"`. Assert coverage by name against each list | Pass, 265 tests; each of the 23 rows has one under its own number |
| AC6 | The mission's choice. Against lists and checks of the test's own (good ones; too old; grown 2 s old before the drone stands; empty and not complete; made for another stop; with a leg that climbs; with a place not below the last point; that goes against the record; on the lot and off it; a check that names another way or another stop; a return check made at another waypoint; a check that grew old while a lost vehicle state was waited for): the way taken is the soonest of a list that answers this stop and is no older than 2 s; an empty list that is not complete is waited on; a way that fails the mission's arithmetic is passed over; a check that does not name the way in use is no check of it; a return check made elsewhere cannot authorise a local descent, and its findings of occupancy are kept; the lot makes no difference; and the ordinary return takes none | `pytest src/wukong_flight/test/test_way_down.py -k choice`; counts asserted | Pass, 15 tests |
| AC7 | Reintroduce at least 30 defects individually, covering every finding of PRs 81 and 82 and the design reviews. Include counting the pilot wait twice, omitting it, delaying an ordinary return pending confirmation, giving the budget priority on a tie, suppressing detection during return, sending a retracing drone back to the last waypoint it passed, using an unflown leg, reactivating the ordinary budget after confirmation (including in `AwaitTakeover`), going on with a turn at a stop, turning at once, leaving the turns or the descents out of the budget, and leaving the takeoff point before the drain is measured, on a leg of the plan or on a way home. Each fails its intended test. Each budget test whose input changed must still catch the defect that motivated it, including the reserve failures in PR 68's versions `41c76b5` and `74942ca` (keep their changes as patches) | Run `python3 sim/mutation_check.py way_down` and `python3 sim/mutation_check.py battery`. Report the failing assertion for each deliberately introduced defect, including the separate calculation and decision checks in section 6.2 | Pass. 77 defects put back one at a time, 77 found: 19 of `battery`, 58 of `way_down`. The failing assertion of each is in the pull request |
| AC8 | The tick never waits. (a) With a keeper blocked for 5 s while it holds the map's lock, the mission goes on stepping, a setpoint each step, no step over 50 ms. (b) In flight the node records for every tick the time since the setpoint before it was sent to PX4, which a slow tick and a late tick both show, and the time the mission's own step took. In the flights of AC14 and AC19 no interval is over 0.3 s (PX4 leaves Offboard after 1 s without a setpoint) from the confirmation of the drop until PX4 is seen in its landing: from then on the mission sends none, as today (`Mission._land`). And no step of the mission is over 0.1 s from the confirmation of the drop to the ground | (a) a unit test. (b) both figures for each flight, printed by `sim/fault_check.py drop`; a unit test of it on a trace that PX4 lands: the silence after the hand-over fails nothing. Baseline first: the same record on two flights before the keeper exists, reported beside. The virtual machine stalls at times (of 35 kept flights of 2026-12-22, 8 had a tick of 0.3 s, and the longest gap between ticks was 1.1 s): a flight over either figure is reported, is no valid flight of AC14 or AC19, and is flown again | Pass. (a) No step waited on a keeper stuck for 5 s. (b) Over the 20 flights that count: 0.207 s between two setpoints at most, 30 ms a step at most. Baseline without the keeper (`20261223-214326`): 0.273 s and 39 ms on `basic`, 0.142 s and 20 ms on `tree_corner` |
| AC9 | The keeper finds something. On `basic` and on `tree_corner`, from the positions where a decision is taken and from the middle of each leg of 2 m or more, the list holds a way at 85% or more and is `complete` at 95% or more. (The estimate of 4.2: 100% and 94%.) | `sim/mission_check.py basic tree_corner -v` prints both shares for each scene | Pass. `basic`: a way at 97 of 102 positions (95%), the list complete at 99%. `tree_corner`: 167 of 178 (94%), 99% |
| AC10 | The keeper fits its time under Gazebo's load: in every flight of AC14 and AC19 the median work over all rounds is 0.1 s or less; no round from the confirmation of the drop on, and none still under way at it, is over 0.4 s; the list for a stop is there within 1.5 s of the stop, the wait for the round before it included (the rule allows 5 s); and every list a way was taken from is `complete`. A round over before the confirmation has no limit; the longest is reported (section 6.1, “The keeper's time”) | Each round logs its work; `sim/fault_check.py drop` prints the median, the longest before, at and after the drop, the time to the list and whether it was complete. Test the scorer on a round of 0.45 s before the drop (passes), under way at it and after it (both fail), and on a list that was late only because it waited (fails) | Pass as changed during acceptance (section 6.1). Over the 20 flights that count: median 0.022 to 0.031 s; from the confirmation on 0.293 s at most, under way at it 0.093 s; first lists within 0.41 s, every list a way was taken from complete. Longest round over before a drop: 0.557 s, the only one of these flights over 0.4 s |
| AC11 | Every way the keeper gives is good on the scenes' truth: level; the first leg no nearer the house mesh or a crown it begins beside (within the margin and 1 m of it) than it starts (0.7 m allowed: an eighth of the widest margin), and the margin and 1 m from every other; every later leg and the column the margin and 1 m from all of them (0.5 m allowed for what measuring adds), and 2.5 m from every other thing the scene's truth holds higher than 0.5 m (the car on `driveway`); the column clear to the ground. Eight scenes, `driveway` among them, ways on the lot and off it, no problem | `sim/mission_check.py` on the eight scenes prints ways checked and problems for each; on `owner_home` none of a way, and otherwise the same problems, line for line, as the same check on main (a photo from above, and stretches of gutter missed: the inspection's, not looked into here) | Pass. 897 ways on the eight scenes, 8 of them off the lot, 0 problems. `owner_home`: no way from 96 positions, and otherwise main's own problems, line for line |
| AC12 | Ordinary return with detection enabled. (a) Steady drain and a timed change using the new default both trigger a budget return. (b) The six flights in section 6.1 each take the specified route in the intended phase twice consecutively, `turns` by the five checks of its own. For (a) and (b) require landing at home with at least 15%, no PX4 battery action, no confirmed drop and no emergency route. Keep the original checks for `blind`, `early` and `ground`. (c) Both scorers independently verify the charge trace from takeoff through landing for (a) and the six in (b), and print the closest approach to the drop threshold. (d) All ten budget snapshots in section 6.2 pass, and every flight on the worst battery there lands with at least 15%: short legs, turnabouts, a leg timed out and the whole wait for the pilot. So does every flight on a short battery there, with nothing timed out, and none leaves the takeoff point on a drain not yet measured, by a leg or by a way home. A takeoff above 20 m is rejected. Preserve the original assertions and minimum counts of the budget tests with the inputs in section 6.1 and the defects in AC7 | (a) `BATTERY=<s> OFFLINE=1 ./scripts/eval_m2.sh` on `basic` and `tree_corner` and `BATTERY=1500 BATTERY_STEP=<pattern> OFFLINE=1 ./scripts/eval_m2.sh basic` once. Require PASS from `sim/fault_check.py battery`. (b) `./scripts/eval_battery_routes.sh` twice consecutively, all cases passing both runs. (c) Test both scorers with a reported drop, a missed drop visible in the samples, a truncated trace, a decision on the wrong leg, and the wrong ways home listed in section 6.1. Each must fail for the expected reason. (d) `pytest src/wukong_flight/test/test_mission.py`. Report the ten pairs of calculated and expected values, the decisions, the least charge at landing over the worst and the short batteries, and the coverage counts beside those on main | Pass. (a) `20261225-004835`, `-005645` and `-010801` landed with 31.8%, 29.1% and 50.3%, nearest to a drop by 9.4, 10.0 and 3.5 points. (b) Nine cases twice in a row (section 6.6), least charge at landing 33.8%, nearest to a drop by 3.9 points. The first round failed `home` by its input, mended in 22e8bd2 (section 6.1). (c) `sim/test_drop_check.py`, `sim/test_battery_routes.py`. (d) The ten snapshots agree with the sums by hand to 0.01 s. Least at landing: 25.0% on the worst battery, 52.2% on the short ones. Coverage on the 310 random flights, on main's 300 in brackets: turned 204 (162), timed out on the way back 16 (20), reading lost 192 (186), reckoned 6 (3), no rate 61 (52), checked 158 (126), blind 47 (36) |
| AC13 | A mission without a fault is as it was. One flight on `basic` and one on `tree_corner`, without the model, passes only if all of these hold. (a) The inspection is flown to its end, and the drone lands at the takeoff point (2 m level, 0.5 m in height, as for any flight). (b) By the scene's truth every gutter that can be photographed is: no gap over 0.5 m, every piece of debris in a photograph, no more than 0.5 m of any other building's gutter. (c) A stretch passes as “not inspected” only where the scene allows it to be skipped, with the reason in the report. (d) Only two things are excused, both listed: a photo that was not judged because there was no model, and a photographed or skipped piece where the scene has no gutter at all. The scene's truth alone decides the second: no gutter, the target's or another's, runs along the piece at its own place and height, and a photo of it has a true pose and a recorded crop. An excuse never fills a gap in (b). (e) From takeoff to the ground the margins hold: 2 m from every house, the margin of each tree, the lot. (f) Neither the mission nor the scorer tells a drop. (g) No decision takes more than half as long again as the longest of the kept flights of 2026-12-22 (4.5 s in `20261222-110322` on `basic`, 14.0 s in `20261222-104538` on `tree_corner`): 6.75 s and 21 s. (h) The survey takes at most 10% longer than on `20261223-214326`, flown on both scenes before the keeper existed. The time runs from the first `-> running` in `run_task.log` to the first `skill` line after `survey done`, less the seconds of the `decide … took` lines between them, which depend on the machine's load: 429 s and 582 s there, so at most 472 s and 640 s | `OFFLINE=1 ./scripts/eval_m2.sh` once a scene, scored by `sim/plain_check.py`, a check of its own that reuses the measures of `sim/evaluate.py`. Test that check on a kept flight with a photographed stretch changed to “not inspected” (it must fail for the gap and the debris), on one with a decision over the bound, and on one that comes within 2 m of a house. Test that these are not excused: a real gutter the photo missed because it was aimed beside it, a photo with no true pose, and a crop on the wrong part of the picture. Both flights of `20261223-214326` must pass (a) to (e) | Pass. `20261225-001919` on `basic`: longest decision 3.3 s, survey 462 s. `20261225-002942` on `tree_corner`: 7.2 s and 608 s. Never nearer than 2.5 m to a house. Only the photos not judged for want of a model were excused, 8 and 29. Both flights of `20261223-214326` pass |
| AC14 | The finish line of 2026-12-20: the fall injected in each of four phases (survey, going to a viewpoint, photographing, return) on `basic` and on `tree_corner`, each case passing twice in a row: 16 flights that count (section 6.1, “Which flights count”). And the turnabout of section 6.1 on `basic`, met and passed twice in a row: 18 in all. None of the 16 stands in for it. A pass is the scorer's, on the simulation's truth, with the keeper's time by AC10. Of the flight: the fall shown in the charge recorded, and the drop confirmed within 3 s of the first reading that shows it (the time from the injection is printed too); clear of every house (2 m) and tree by the margins from takeoff to the ground, by the true poses; the report true. Of each way taken: begun standing; never more than 0.5 m above its start; its first leg no nearer a house or crown it began beside than its start (0.7 m allowed) and the margin and 1 m from every other (0.5 m allowed); the soonest of the list logged at its stop, and that list `complete`. Of the way that reached the ground: down at its place, the margin and 1 m from every house and from the edge of every crown, 0.5 m allowed (2.5 m from a house, 3.5 m from a crown in leaf, 5 m from a bare one), within its seconds, half as much again and 5 s. A flight that ends by the way back passes only where a complete list for its stop held no way and it came down at the takeoff point or in a column the keeper found good; it is named in the pull request. A flight that ends in AwaitTakeover, or taken over, does not pass | `BATTERY_DROP=<part> BATTERY_STEP=<pattern> OFFLINE=1 ./scripts/eval_m2.sh <scene>`, PASS by `sim/fault_check.py drop`, for the turnabout with `BATTERY=1500 BATTERY_STEP=turnabout` on `basic` and `--turnabout`; the run ids, the commit and the figures of each flight in the pull request, and for the turnabout the three figures of section 6.1 and every flight that missed the turn. Test the scorer on the kept flights: `20261224-031402`, `-032228` and `-040312` met the turn and fail for the margin, `-045259` met it and passes, `-041422` did not meet it | Pass, 18 flights (section 6.6). Told 1.0 s after the first low reading in each; 2.4 m from a building at the nearest; down within 0.2 m of the place named. Every one came down by a way, none by the way back. The scorer gives the five kept flights the verdicts named here |
| AC15 | From confirmation onwards, ordinary budget, lost battery readings, plan timeouts and pilot waits cannot redirect the emergency. Preserve an ordinary landing requested before confirmation. After takeover the emergency issues no further command or setpoint and the report identifies the outcome | Run the ordering tests in section 6.3 and all 48 state/trigger pairs, ordinary controls and prolonged `AwaitTakeover` case in section 6.4. In each applicable state simulate loss of Offboard to another mode and disarm in flight. Test PX4 accepting a request one tick after a veto stopped retries, and a landing request timing out. Outside Landing, TakenOver and a pending landing request, exercise each existing flight check (lost state, an unhandled position reset and an operator landing request). Verify its existing action and the end of emergency control | Pass, in the tests of AC5: 48 pairs of state and reason, the count asserted, the ordinary controls, the long wait in `AwaitTakeover`, and row 23 for each loss of the vehicle, also on the tick a finding comes with a landing asked for (section 6.4) |
| AC16 | `./scripts/check.sh` passes | The command, on the last commit | Pass on the last commit: 1011 tests of the three packages, 284 of `sim/`, style, annotations, knowledge base and its three skills |
| AC17 | Nothing sooner is left out. In 500 random worlds, with the start anywhere a drone could stand (in open space, in the band beside it, beside a stretch of the record or just over its edge): every way the keeper gives is good by the test's own check of the six rules; the place right below the start is given wherever the test finds it good; a place that can be reached only over an obstacle is reached round it at one height or not given; and where the list is `complete`, the test's own exhaustive search over the same candidates, from the same first leg where the keeper's ways have one, finds no way more than 1 s sooner than the keeper's soonest | `pytest src/wukong_mission/test/test_keeper.py -k soonest`; counts asserted for: the place right below, a place reached by one leg, by a search round a box, a first leg away, the column at the first leg's end, no way at all, lists not complete | Pass, 500 worlds. Counted: right below 101, one leg 211, a search round a box 76, a first leg away 124, the column at its end 25, no way at all 94, not complete 47 |
| AC18 | Every detector case in sections 6.1, 6.3 and 6.4 agrees with the independent expectation, including the confirmation time, recovery at the deadline, missing readings and outliers | `pytest src/wukong_flight/test/test_battery.py -k sudden` for the detector and AC5 for the mission. Assert the case counts. For each AC14 flight `sim/fault_check.py drop` reports the time from the first reading showing the fall to confirmation | Pass, 43 tests, the 37 cases of 6.4 among them with their count asserted. In each AC14 flight the mission told the drop 1.0 s after the first low reading, at the same reading as the scorer's own reckoning |
| AC19 | A silent keeper during the descent, in simulation: the keeper is stopped by the test as the descent begins, after the check the descent began on. The drone stands 1 s at most: by the trace it goes on at the first tick after that second. It goes down within 0.5 m of the column's line, by its true poses from the beginning of the descent to the ground, and lands at the place named; the scorer passes the flight as in AC14, the keeper's time by AC10 included; the report says the keeper fell silent. One flight on `basic` and one on `tree_corner` | `KEEPER_STOP=descent BATTERY_DROP=<part> BATTERY_STEP=<pattern> OFFLINE=1 ./scripts/eval_m2.sh <scene>`, PASS by `sim/fault_check.py drop --keeper-stop`; the run ids in the pull request. Something found in the column during a descent is row 12's test and a count of AC21: Gazebo has nothing to put there | Pass. `20261224-205018` on `basic`: stood 1.00 s, within 0.24 m of the line. `20261224-210033` on `tree_corner`: 1.05 s and 0.29 m. The second first failed for its keeper's round of 0.557 s, minutes before the drop, and passes the changed AC10 |
| AC20 | Away first, and no gap. In random worlds with the start within a widened margin, or within 3 m of a box only seen (200 at least), by the test's own distances: along the first leg the distance to a box whose widened margin held the start never falls by more than an eighth of that margin; from every other box the first leg keeps the margin and 1 m; to every point of a box only seen it comes no nearer than the start was, or than 3 m where the start was farther, by more than an eighth of 3 m; its end, every later leg and the column keep the margin and 1 m (3 m) from every box. Two cases by name: a wall 2.1 m to one side and another 7.9 m to the other, and a leg of 1 m towards the far one is good; 1.6 m from one box only seen and 2.9 m from another, and a leg that passes the second at 2.1 m is not. In worlds where the start is in open space and the only near ground lies beyond a gap of 3 to 5.9 m between two boxes, both zones, both only seen, or one of each (150 at least): no way passes the gap | `pytest src/wukong_mission/test/test_keeper.py -k "away or gap"`; counts asserted, for each kind of pair too. On truth in flight: AC11 and AC14 | Pass. 371 starts, 316 in a margin, 76 by a thing only seen, a leg away in 326. 156 worlds with a gap, 52 of each kind, none passed |
| AC21 | No move without what allows it, and nothing found is forgotten (4.3). (a) In the 1000 random flights, including all three interrupted returns in section 6.3, by the test's own record of what the keeper said and when: from the drop on, every descent that is no leg of the way back begins in a column the keeper found good within 2 s before, or is PX4's landing from 1.5 m, or is PX4's landing over the takeoff point; no command for PX4's landing is sent in a tick by which a finding against that column had reached the mission, the first command or a later one; once a descent has stopped or a leg could not be flown, no later move goes against the column or stretch as the test itself reckons it by 4.3 (no setpoint in it; from a start over its edge, none deeper in it); once the keeper has said the body's path along a leg of the way back, or down the takeoff column, seen occupied, that leg is not begun, no setpoint lies farther along it where the drone is on it, and that column is not landed in; all this in every state, with the keeper silent before or after, and with the box that caused it gone from the map again; no way given comes nearer than the rules allow to a box seen since the drop, gone from the map or not; no column or stretch holds the stop point it was made at; and with no known safe way nothing is commanded but the hold and the one last way. (b) Four cases made by hand on the project's own `VoxelMap`, each with the box cleared from the map again by later frames, and each failing when the part named is taken out. The third review's: a box found in a column during a descent, the descent stopped; that column is in no later list and is not the last way's (the keeper's memory and the record's column, each by itself). The same in the takeoff column, the keeper then silent: the way back does not land there (the record's column). A box seen beside a later leg of the way in use, the way failed: no later way passes within 3 m of where it was (the keeper's memory). A box seen on a later leg of the way back and in the takeoff column while the keeper answers, the keeper then silent: that leg is not flown, that column not landed in (the record's places) | (a) the same test as AC3; counts asserted for: a column found closed in each of the three descents, a column closed after a silence, the takeoff column said seen occupied and after a failed descent in it, a leg of the way back said seen occupied before the way back began, before the drone reached it and with the drone on it, a stop over the edge of an earlier column or stretch, a finding in the tick of an arrival (a leg's end, 1.5 m in each of the three descents, a point of the way back, the takeoff point), a finding between the first command for PX4's landing and PX4 seen landing, a box the map forgot, NoWay with a last way and without. (b) `pytest src/wukong_mission/test/test_way_down_flights.py -k forgotten`; the parts taken out are defects of AC7's list | Pass. (a) A column closed in a descent 311 times, in the one on the way back 14, in the last way's 41, after a silence 122; the takeoff column said occupied 348, after a failed descent in it 151; a leg back said occupied before the way back 238, before it was reached 125, with the drone on it 23; a stop over an edge 9; findings on arrival at a leg's end 137, at 1.5 m 44, 7 and 14, at a point of the way back 96, at the takeoff point 2; while PX4 was asked to land 41; a box the map forgot 330; NoWay with a last way 106, without 215. (b) The four cases pass |

### 6.6 The flights flown for acceptance

Every flight flown for acceptance from 2026-12-24 19:55 on, also those that do not count. All are
offline (`OFFLINE=1`), with nothing else running. The records are local, in `log/eval_m2/` and
`log/eval_battery/`; each run's `KEEP` file names its commit and configuration. No code that
flies changed between 64673a2 and the last of the flights of 2026-12-24 and 25. Eight times in these flights PX4's
simulated battery stopped by itself just after the takeoff, a known fault of the simulator
([DEV_SETUP.md](../DEV_SETUP.md)). Nothing had been injected yet, and the case was flown again.

**Sudden drops (AC14, AC19).** 40% of a charge was taken, and 15% on `tree_corner`'s return, where a
battery of 900 s had sent the drone home in its survey. *Fell*: percentage points in the readings.
*Told*: s from the first reading that shows the fall. *Nearest*: m to a building, by the true poses.
*Off*: m from the place named, at the ground. *Setpoints*: the longest time between two after the
drop, s. *Round*: the keeper's longest after the drop, s. *List*: s from the stop to its first list.

| Run | Case | Commit | Result | Fell | Told | Nearest | Off | Setpoints | Round | List |
|---|---|---|---|---|---|---|---|---|---|---|
| `20261224-215218` | survey, `basic` | cb9db35 | PASS | 39.5 | 1.0 | 7.8 | 0.0 | 0.068 | 0.041 | 0.10 |
| `20261224-215628` | survey, `basic` | cb9db35 | PASS | 39.8 | 1.0 | 7.8 | 0.1 | 0.066 | 0.074 | 0.15 |
| `20261224-225937` | survey, `tree_corner` | cb9db35 | PASS | 39.5 | 1.0 | 2.9 | 0.1 | 0.065 | 0.084 | 0.15 |
| `20261224-230512` | survey, `tree_corner` | cb9db35 | PASS | 39.6 | 1.0 | 2.8 | 0.1 | 0.070 | 0.044 | 0.10 |
| `20261224-220037` | going to a viewpoint, `basic` | cb9db35 | PASS | 40.0 | 1.0 | 2.5 | 0.1 | 0.059 | 0.075 | 0.15 |
| `20261224-220941` | going to a viewpoint, `basic` | cb9db35 | not valid: the simulated battery stopped | – | – | – | – | – | – | – |
| `20261224-221028` | going to a viewpoint, `basic` | cb9db35 | PASS | 39.8 | 1.0 | 2.5 | 0.1 | 0.069 | 0.063 | 0.15 |
| `20261224-231024` | going to a viewpoint, `tree_corner` | cb9db35 | PASS | 40.1 | 1.0 | 2.4 | 0.1 | 0.069 | 0.069 | 0.15 |
| `20261224-232245` | going to a viewpoint, `tree_corner` | cb9db35 | PASS | 39.3 | 1.0 | 2.5 | 0.1 | 0.071 | 0.087 | 0.20 |
| `20261224-221926` | photographing, `basic` | cb9db35 | PASS | 39.5 | 1.0 | 2.5 | 0.1 | 0.060 | 0.096 | 0.20 |
| `20261224-222832` | photographing, `basic` | cb9db35 | PASS | 39.2 | 1.0 | 2.5 | 0.1 | 0.066 | 0.070 | 0.15 |
| `20261224-233446` | photographing, `tree_corner` | cb9db35 | PASS | 39.2 | 1.0 | 2.5 | 0.0 | 0.079 | 0.078 | 0.15 |
| `20261224-234658` | photographing, `tree_corner` | cb9db35 | PASS | 39.6 | 1.0 | 2.5 | 0.1 | 0.066 | 0.055 | 0.15 |
| `20261224-223742` | return, `basic` | cb9db35 | PASS | 40.0 | 1.0 | 2.5 | 0.0 | 0.051 | 0.080 | 0.15 |
| `20261224-224818` | return, `basic` | cb9db35 | not valid: the simulated battery stopped | – | – | – | – | – | – | – |
| `20261224-224905` | return, `basic` | cb9db35 | PASS | 39.5 | 1.0 | 2.5 | 0.1 | 0.068 | 0.073 | 0.15 |
| `20261225-000012` | return, `tree_corner` | cb9db35 | PASS | 15.3 | 1.0 | 2.9 | 0.1 | 0.067 | 0.045 | 0.15 |
| `20261225-000929` | return, `tree_corner` | cb9db35 | PASS | 15.0 | 1.0 | 2.9 | 0.2 | 0.064 | 0.091 | 0.15 |
| `20261224-195523` | turnabout, `basic` | 68f1213 | not valid: the simulated battery stopped | – | – | – | – | – | – | – |
| `20261224-195655` | turnabout, `basic` | 68f1213 | turn not met: counts for nothing | 39.7 | 1.0 | 2.6 | 0.0 | 0.073 | 0.054 | 0.15 |
| `20261224-200710` | turnabout, `basic` | 68f1213 | PASS | 39.6 | 1.0 | 2.5 | 0.0 | 0.051 | 0.072 | 0.15 |
| `20261224-201655` | turnabout, `basic` | 68f1213 | turn not met: counts for nothing | 39.4 | 1.0 | 2.5 | 0.0 | 0.083 | 0.117 | 0.20 |
| `20261224-202700` | turnabout, `basic` | 68f1213 | turn not met: counts for nothing | 38.3 | 1.0 | 2.5 | 0.0 | 0.088 | 0.161 | 0.25 |
| `20261224-204013` | turnabout, `basic` | 68f1213 | PASS | 39.9 | 1.0 | 2.4 | 0.0 | 0.079 | 0.086 | 0.15 |
| `20261224-205018` | silent keeper (AC19), `basic` | 68f1213 | PASS | 39.6 | 1.0 | 2.5 | 0.0 | 0.081 | 0.076 | 0.15 |
| `20261224-205945` | silent keeper (AC19), `tree_corner` | 68f1213 | not valid: the simulated battery stopped | – | – | – | – | – | – | – |
| `20261224-210033` | silent keeper (AC19), `tree_corner` | 68f1213 | PASS | 37.6 | 1.2 | 2.6 | 0.0 | 0.207 | 0.293 | 0.41 |

`20261224-210033` was flown before AC10 changed and failed it. The verdict here is by the final
scorer, by which every flight at 68f1213 was scored again. In the two turnabouts that count the turn
for home began 1.0 s before the drop was confirmed, with 156° and 159° still to go, at 44 and
46 degrees a second.

**After the first review of the pull request.** a3486f3 changed the order of two looks in one tick: with
PX4's landing asked for, whether the vehicle is still the mission's now comes before what the
keeper found (row 23 first, section 4.5). It can only tell in a flight in which the drone leaves
Offboard for another mode, is disarmed, or is not taken down by PX4 in time. In none of the
flights in these tables did that happen: PX4 took the landing each time, but in `ground`, which
never takes off. And 1000 random flights gave the same output in every tick before and after the
change, 41 of them with a landing taken back. So the flights above stand (section 6.1, "Which
flights count"). The landing was flown once more on the changed code, as for any change to flight
behaviour:

| Run | Case | Commit | Result | Fell | Told | Nearest | Off | Setpoints | Round | List |
|---|---|---|---|---|---|---|---|---|---|---|
| `20270101-172357` | survey, `basic` | a3486f3 | PASS | 39.8 | 1.0 | 7.8 | 0.0 | 0.053 | 0.117 | 0.20 |

**After the second review.** 6d6287e counts the end of the plan's own return as reached (section 4.4).
Before it, a drop told as the drone stopped over the takeoff point kept the whole trail for the way
back. With no way from the keeper the drone would have left again and flown its circuit. The change
only tells in a flight that enters `Back` after such a drop. None of the flights that count entered
`Back`, and the ordinary flights do not run the changed code, so all of them stand. 1000 random
flights again gave the same output in every tick: none is told of a drop where it matters. The test of
section 6.3 covers each tick there.

It was flown once in Gazebo on 6d6287e: round a square of 25 m, straight home at 3 m/s, and 40% of the
charge taken so that the drop was told as the drone stopped. There was no keeper, so only the way
back was left.

| Run | Told | Way back | After it |
|---|---|---|---|
| `20270101-175434` | 0.15 m from the takeoff point, by the mission's position | no leg | Never more than 0.33 m from the takeoff point by the true poses, down 0.06 m from it. 54% left |

**Ordinary flights (AC12a, AC13), at cb9db35**

| Run | Case | Result |
|---|---|---|
| `20261225-001919` | no fault, `basic` | PASS |
| `20261225-002942` | no fault, `tree_corner` | PASS |
| `20261225-004835` | a battery of 600 s, `basic` | PASS: home from the survey, 31.8% at the end |
| `20261225-005556` | a battery of 900 s, `tree_corner` | not valid: the simulated battery stopped |
| `20261225-005645` | a battery of 900 s, `tree_corner` | PASS: home from the survey, 29.1% at the end |
| `20261225-010801` | a drain that rises on the way to a viewpoint, `basic` | PASS: 50.3% at the end |

**Ways home (AC12b), on `basic`**

| Run | Commit | Cases | Result |
|---|---|---|---|
| `20261225-011900` | cb9db35 | all nine | Seven pass. `home` failed by its input (section 6.1), `hover` not valid: the simulated battery stopped |
| `20261225-014735` | 22e8bd2 | all nine, first round | Eight pass. `early` not valid: the simulated battery stopped |
| `20261225-021242` | 22e8bd2 | `early`, first round | PASS |
| `20261225-021338` | 22e8bd2 | all nine, second round | Eight pass. `hold` not valid: the simulated battery stopped |
| `20261225-023702` | 22e8bd2 | `hold`, second round | PASS |

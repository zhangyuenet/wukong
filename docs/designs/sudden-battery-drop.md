# After a sudden battery drop, land at the soonest safe place by a checked way

## 1. Problem

**What happens today.** The mission keeps a battery budget
([OBSTACLE_AVOIDANCE.md](../OBSTACLE_AVOIDANCE.md), L5): while the charge covers the way
home, a wait for the pilot, the landing and a 15% reserve it flies on, and at that line
it goes home, back the way it came. The budget counts with the rate it has measured. For
a charge that falls at once (a pack's fault) there is no rule: the budget turns the drone
for home whatever is left, and under 7% PX4's own battery action takes the drone from the
mission, with a straight return that climbs and crosses what the mission flies round,
and at 5% a landing where it is.

**An example.** In the flights of 2026-12-22 on the scenes `basic` and `tree_corner`,
the way home at the moment of an injected fall took 42 to 269 s. At the scenes' ordinary
drain (4% a minute) 269 s cost 18%; a fall that leaves 12% does not get home. One flight
(`20261222-162314`, tree_corner) fell from 52% to 6.9%: PX4 took over two seconds later.
A drone that lands where it is, or returns in a straight line, can end on the roof, in a
crown or in a neighbour's tree. The owner and the neighbours bear that.

**The standard exists, the behaviour does not.** "Where to land" in L5 gives a sudden
battery fault seconds: "first move level away from walls and crowns into open space, then
land at the nearest safe spot; no climb, no gap". "Injected faults and wind: what passes"
(the owner's, 2026-12-20) says how it is judged. Owner, 2026-12-22: a sudden drop is an
emergency, and wherever it is safe the drone may come down on a neighbour's ground.

**Why now.** Injected faults are M4's current item ([PLAN.md](../PLAN.md) section 13,
due 2027-01-31). They do not depend on what a camera shows, so simulation can settle
them. The drained-as-planned case is merged; this is the next.

**What was tried.** Pull request 81 (closed) gave the flight layer a list of safe places
and let it work out, from flags of its own, which line led to one. Three review rounds
and an independent read each found a line that nobody had checked, or one place chosen
again and again; it flew to the first place on the way home (up to 16 legs, 71 m, 61 s),
not the nearest; and its scorer passed flights in which no fall had been injected. A
first discussion of the present design (pull request 82, documents only) found a way
made for an older map, a way that climbs, a column not checked again, and a drone that
stops at every change of the map. The first review of this document (commit `85d786c`)
found the same kind once more: ways began only at the two ends of the leg the drone was
on, so the ground right below it was no candidate; the way home was let off the check
though part of it had never been flown; the closing of a failed leg shut the drone in;
and the fallback could go round. The lesson of all of it: a place being safe says
nothing of the way to it from where the drone is; a way is made from where the drone
stands, or it is not the nearest; and a rule must be read against the code it rests on
before it is written.

## 2. Goal

**One result.** When the charge falls at once, the drone stops, moves level away from
walls and crowns where it stands near them, and is on the ground at the safe place it
can reach soonest from where it stopped, by a way every part of which was checked from
there. It does not climb, passes through no gap, and never comes down on a roof or in a
tree. The report says what happened, where it landed and what was not inspected.

**Must keep working.** The ordinary return of a battery drained as planned, flown as it
is today and passing as it does today (AC12). The tick's rate: PX4 leaves Offboard when
the controller's proof of life stops (AC8). Missions without a fault: the same result,
and decisions within AC13's bound.

**Outside the scope.**
- Real-time braking on what the cameras see (L3, not built; `PLAN.md` section 10).
- What PX4 does below its critical level; set for the real drone in M6.
- What the ground is (water, glass). The map tells free space from occupied.
- A better end for the ordinary return when a leg flown before cannot be flown.
- The model choosing what to give up in a fault: M4's next item.
- The figures that tell a sudden drop on a real pack (M6).
- A pack that drains fast without falling at once (4.4): the budget's case, as today. A
  question to the owner in section 5.

## 3. Alternatives

| | Option | For | Against |
|---|---|---|---|
| A | Leave it: PX4's battery action | Nothing to build | A straight return crosses crowns and roofs; a landing where it is may be on the roof. Fails the standard |
| B | Land where it is, at once | The simplest; seconds | Where it is may be over the roof or beside a crown. A hold that came down where it was ended on the roof, 7.4 m up (owner's scene, 2026-12-12) |
| C | Cut the way home at its first open place (pull request 81's core) | No new leg | Not the nearest: 71 m and 61 s measured; none on the way means all the way home |
| D | Give the flight layer the places, let it find the lines (pull request 81 as it grew) | Near places | Lines nobody checked; state spread over flags; three P1s of one kind |
| E | Fixed safe spots set before the flight (a site map, PX4 rally points) | Simple; PX4 knows rally points | Fixed before the drone has seen anything; PX4 flies to them straight |
| F | Search when the drop comes, in the task's decision | Always the newest map | A decision holds the task for up to 14 s, and frames wait to be taken into the map until one asks (up to 174 frames, 1.3 s): both measured. The tick must not wait |
| G0 | Ways kept ready all the time, from the two ends of the leg the drone is on (this design as first reviewed), or from points every metre of it | Nothing to wait for | From the ends, the ground right below the drone is no candidate, and that is the soonest place at 4 to 9 of 10 positions (measured, 4.2). From every metre, ten times the work each round, for points the drone has passed by the time it stands |
| **G** | **The layer that holds the map makes the ways, on a thread of its own that keeps step with the flight. At a drop the drone stops and takes the ways made from the point it stopped at; the mission only stops, chooses and checks** | **Every way starts where the drone stands. The map is fresh and the keeper's time is known before it is needed. The answer comes while the drone brakes, which it must do before it can leave its leg** | **A thread, a lock on the map and a state object to get right; processor time on the development machine; a stop of about 2 s where the soonest place lay straight on** |

G is chosen. It is the only one in which the line from the drone to the place is checked
from where the drone is, and the tick never waits for a search. It is also what the
published work found does
([reference report](../references/2026-12-22-emergency-landing-after-a-sudden-battery-drop.md),
weak evidence, said there): landing sites and the ways to them are worked out apart from
the control loop, and the part in the loop only selects.

## 4. Design

### 4.1 The unit is a way down

The stretch from where the drone stands to a place, every part checked, and the column
it descends in. The keeper makes a *list* of them for one point, the *stop point*: where
the mission holds the drone.

| Field | Meaning |
|---|---|
| The list: `stop`, `start` | Which stop of the mission it answers (a count), and the stop point. Every way in it starts there |
| The list: `complete` | Whether the search ended because nothing not yet tried could be sooner than the soonest way found (below), or because its time ran out |
| `legs` | From the start to over the place, all at the start's height: round an obstacle or not at all, never over it. None where the place is right below |
| `place` | Where it comes straight down, and from what height |
| `seconds` | From the start to the ground: a leg at 3 m/s and 2 s, the column at 1 m/s, PX4's landing of the last 1.5 m |
| `off_lot` | Whether any point of it lies off the owner's lot. For the report: it does not weigh in the choice |
| `checked` | When the keeper last checked the whole of it not yet flown, with every depth frame up to then in the map |

**One check, for every way.** *Open space* is every point that keeps outside each zone
by that zone's margin and 1 m more (3 m from a wall or a roof, 4 m from a crown in leaf,
5.5 m from a bare one) and inside the flight's limits of height and distance. The keeper
checks against the zones and limits of the last decision, on a planner of its own with
the lot taken out and every margin 1 m wider (`Planner.free` as it stands refuses a
point off the lot and counts the plain margins), and against the voxel map with every
frame up to the round. What was first seen after the last decision is in the voxel map
only: it has no margin yet, and rule 4 keeps the body's sweep, 1.5 m round, clear of it.
A way is *good* when all six hold:

1. **Level.** Every leg is at the start's height. No climb.
2. **Away first.** Where the start is not in open space, the first leg is one straight
   leg that ends in open space and goes no nearer any zone than it starts: of the legs
   that pass rules 4 and 6 as well, the shortest (tried in 16 directions, to 8 m). "No
   nearer" is the rule the plan check already has for a plan that starts within a
   margin (`check_plan`: "no leg nearer the zone than where it starts", by eighths of
   the margin), applied with every margin 1 m wider.
3. **No gap.** Every other leg, and the column, lie in open space. So no zone is nearer
   than 3 m on either side of them: no passage under 6 m wide is flown.
4. **Seen free.** What the body sweeps along every leg (1.5 m round it, 0.75 m above
   and below, as for any leg: `explore.reach`) was seen free by the depth cameras.
5. **The column.** In open space from the place's height to the lowest height flown at,
   and all of it within 1 m seen free, unbroken, to 0.5 m above the ground (`may_land`,
   from pull request 81; there it was checked on the scenes' truth for places on the
   lot by the plain margins, and AC11 checks it again as it is used here).
6. **Not closed.** No point of a leg or of the column lies in a stretch closed in this
   emergency (4.4).

The owner's lot does not bound a way. The takeoff point is a candidate like any other;
only the part of its column the drone flew at takeoff is taken as seen free, for which
the person who placed the drone answers (L0).

**Which ways are made, and what "soonest" means.** The candidates are the column at the
start, the takeoff point, the points flown through and a 2 m grid round the start, all
within 12 m of it. They are tried nearest first. A candidate is reached by one straight
leg where that is good, otherwise by a search at the start's height on the planner's
0.5 m grid (`Planner._astar`), straightened. No candidate at a level distance d can be
reached sooner than d / 3 m/s and 2 s, and the descent takes the same for all; so the
search goes on until no candidate not yet tried could be sooner than the soonest way
found, or until 0.3 s are used, and `complete` says which. The six soonest are kept.
A list that holds no way and is not complete says nothing yet: the next is waited for.

What this does not promise, said here so that it is not found later: a column up to
1.4 m nearer than the one given may lie off the grid (0.5 s); a searched way may be a
few tenths of a metre longer than the shortest; where the start is not in open space,
the first leg is the shortest leg out, which need not lie on the soonest way; and
nothing farther than 12 m is tried (6 s of level flight), beyond which the fallback
leads out. AC17 holds the list against an exhaustive search of the test's own.

### 4.2 Who does what

```mermaid
flowchart TB
    subgraph P["The map: wukong_perception"]
        V["VoxelMap: what was seen free, what is occupied.<br/>Depth frames kept in flight wait here to be taken in"]
    end
    subgraph T["The keeper: wukong_mission, a class and a thread of its own"]
        K["Each round: takes in the frames, then checks the way in use,<br/>or makes the list for the point the mission gave"]
        C["Its checks: the six of 4.1, by a search at one height,<br/>the plan check's margin rule, swept space seen free, may_land"]
    end
    subgraph F["The mission: wukong_flight, the 20 Hz tick"]
        S["Holds the newest list and the newest check.<br/>Never waits, never plans, never reads the map"]
        E["Tells a sudden drop from drain, stops, chooses by the table,<br/>checks by arithmetic, flies, counts time and failures"]
    end
    X["PX4: below its critical level, or when a pilot takes over,<br/>the vehicle is no longer the mission's"]
    V --> K
    K --> C --> K
    K -- "a list or a check, replaced whole" --> S
    S --> E
    E -- "where it is, the point it stopped at, the stretch ahead of a leg that failed" --> K
    E -- "setpoints and the land command" --> X
```

| Layer | Answers for | Does not |
|---|---|---|
| The map (`VoxelMap`, the zones, the limits) | What space was seen free and what is occupied | Know of batteries, of ways, or of the drone's plan |
| The keeper (a class of its own in `wukong_mission`, owned by `HouseTask`, its own thread) | Turning the map into ways down from the point the mission gave, soonest first; checking the way in use again each round, whole; remembering the stretches closed and giving no way through them | Send a command, or decide when a way is used or which |
| The mission (`Mission`, in the tick) | Telling a sudden drop; stopping; choosing; refusing a list that is old or was made for another stop; flying the way; the time limits; the count of failures; the fallback | Read the map, search a path, or wait for anybody |
| PX4 | What happens below its critical level and when a pilot takes over | Get contested by the mission |

- **A round of the keeper.** Take in the depth frames kept since the last round. Then
  one of three. A way in use: check everything of it not yet flown, whole (4.3). The
  fallback: the leg ahead and the column at the drone's point (4.4). Otherwise make the
  list for the point the mission gave: in normal flight where the drone was when the
  round began (what a drop there would find, counted for AC9), at a stop the stop point,
  made again each round until a way is taken.
  A round a second in normal flight, at once when the mission reports a stop, every
  0.5 s from the drop to the ground. 0.4 s of work at most, 0.3 s of it the search. An
  error in a round is caught and costs that round, not the keeper.
- **Threads.** The tick reads the newest list and the newest check, which the keeper
  replaces whole, and takes no lock that a keeper or a decision can hold. The answer to
  a slow keeper is an old list, never a late setpoint. Frames are taken into the map by
  one thread at a time, under one lock: by a decision while one runs, by the keeper
  between decisions; the keeper reads the map under that lock. A decision still running
  when a drop is told is asked to give up (it looks at a flag between its steps), and
  its answer is dropped.
- **What the code does today**, read before this was written. A frame is kept in flight
  every 1 m or 15° a camera (`depth_camera.py`), and frames enter the map only when a
  decision asks (`HouseTask._update_voxels`): between decisions somebody has to take
  them in, and holding still the map does not change. Zones are made from the survey's
  points in a decision (`_seen_zones`); a frame kept in flight goes to the voxel map
  only (4.1). `Planner.path` tries heights above both ends, so the search here is at
  one height (`Planner._astar`). The mission stops by holding where it is (`_brake`),
  and the budget allows 2 s for a stop. PX4's landing cannot be stopped by the mission,
  so the descent is flown (4.4). `Mission._way_back` gives points the drone has been
  at; `HouseTask._way_home` and `Mission._rest_home` may give legs of the plan seen free
  and not flown, so neither is used here (4.3). `ChargeReading.measured()` takes in the
  last minute, so it is not what a drop is told against (4.4). The voxel map tells a
  voxel seen occupied from one not seen (`VoxelMap.states`); `blocking` says it only of
  the first voxel a path meets, so the fallback's check reads every voxel the body's
  path meets (4.4). An occupied voxel is not freed by earlier free rays.
- **Measured, offline** (`basic` and `tree_corner`, ray-cast depth, no Gazebo): a depth
  frame taken into the map 6 to 7 ms, 40 ms at most. A list by the six checks, from 229
  positions of these two missions (where a decision was taken, and the middle of each
  leg of 2 m or more): 5 to 8 ms at the median, 55 ms at most (a script of the same
  steps, not yet the keeper). A way was found from 220 of them (all 77 on `basic`, 143
  of 152 on `tree_corner`), and from 138 the soonest was right below the drone; the
  soonest took 8 to 13 s at the median, 38 s at most. The nine positions without one
  were all over the house, 10 to 30 m up. Under Gazebo's load nothing is measured yet:
  AC10 measures it first.

### 4.3 Validity: one rule, and what is outside it

A way is *checked* when the keeper, in one round and with every frame up to then in the
map, has found good (4.1) everything of it not yet flown: from where the drone is along
the leg it is on, every leg to fly, the whole column. Whole or not at all. The mission
starts a way, and moves on along one, only while its last check is no older than 2 s.

It does not stop when the map changes: frames change the map all the time, mostly far
from the way, and a drone that stopped each time would hold until the pack was empty. It
stops when a round finds a part of the way closed, and when no check has come for 2 s.

**Nothing in the choice is let off.** The mission makes no way of its own. Every way a
sudden drop can take is one of the keeper's, checked by the six rules; the takeoff point
is a candidate among the others; the rest of the plan, its way home included, is dropped
at the stop and never flown.

**Three things are outside the rule**, each named, none of them in the choice:

1. *Legs the drone has flown*, in the fallback (4.4): straight between two points it has
   been at, whatever the map now says of margins there (the risk L5 accepts for every
   way back). A leg the plan had and the drone has not flown is not one of them.
2. *The takeoff column*, as flown at takeoff (L0).
3. *A descent that has begun*, when the keeper falls silent (4.4).

Standing still is always allowed.

### 4.4 What is decided, and when

**Telling a sudden drop.** By the charge alone. Each new reading is held against an
earlier one: the newest that is 10 s old or more (and no more than 30 s; early in a
flight, the first). The fall between the two, less what that time cost at the rate
known *at the earlier reading* (the highest measured in the flight up to that reading;
where none was measured yet, the rate set for the pack), is 10% of a full charge or
more, and no reading of the next second takes it back. The rate is the one from before
the window: a rate measured across the fall explains the fall away. (The reviewer's
case: 11% in 2 s after 70 s of flight is 11.0% against the rate before it and 9.17%
against the last minute's, which `ChargeReading.measured()` gives; by that rate no drop
was told.) From then to the ground the pack is not trusted: the rule does not ask
whether the charge left would cover the way home, however much is left.

A fall slower than that is drain at a higher rate, and is the budget's, as today: it
goes home by the highest rate measured.

**The stop.** The mission holds where the drone is (as `_brake` does: the setpoint is
the position now), drops the rest of the plan, and gives the keeper that point with a
count: the *stop point*. The drone runs on a little along the leg it was on, which was
checked, and comes back. It *stands* when it is within 0.5 m of the stop point and
slower than 0.3 m/s. Ways are made from the stop point itself, as every decision is
planned from the point the drone holds (`hold_position`).

| Case | Seen by | What the mission does |
|---|---|---|
| **Ordinary return.** Drained as planned | The budget, as today | Home with the reserve, flown as today. It takes no way down and never leaves the lot. The keeper goes on with its rounds |
| **Sudden drop**, in any phase: on a leg, standing, in a decision, in a hold, on the ordinary return. Not once PX4's landing has been asked for: the drone is coming down | The charge, as above | Stops. Standing, with a list made for this stop and checked within 2 s: the way soonest on the ground, on the owner's lot or off it, of a list `complete` or not (a way in hand is not waited on; the log says which). Before it takes one the mission checks by arithmetic that the list answers this stop, that every leg is at the stop's height, and that the place is below the last point. A way that fails this is passed over |
| No way taken within 5 s of the stop, whatever lacks: the drone not standing, no list for this stop, a list older than 2 s, no way in it that passes | The mission's clock | The fallback |
| A `complete` list for this stop holds no way: by the six checks nothing within 12 m may be landed on | The list | The fallback, at once. With the keeper answering it comes down at the first point of the way back that has a good column |
| A round finds closed a part of the way in use not yet flown: a leg, the column | The keeper's check | Stop. The way has failed. Fewer than three failures: a new stop point, a new list, the soonest again. The third: the fallback |
| A leg cannot be flown: the drone has not come 0.5 m nearer its end in 5 s, or the leg has taken twice its time and 5 s. The descent is a leg too | The mission | Stop. The way has failed, as in the row above, and the stretch ahead is closed (below) |
| **The keeper is late on a level leg**: no check of the way in use for 2 s | The mission, by the time of the last check | The keeper is waited for once in an emergency. Not yet waited for: stop and hold, 1 s at most. A check comes: by what it says (good: on along the same way; closed: failed). None: the fallback. Already waited for: the fallback at once |
| **The keeper is late during the descent** | The same | Not yet waited for: stand, 1 s at most. A check comes: by what it says. None, or already waited for: on down the column to the ground, without standing (below) |
| **The fallback** | | Below. Entered once, and never left for a way down |
| **Last resort**: in the fallback a leg cannot be flown, or the keeper finds the body's path along it occupied, and there is no column to come down where the drone stands, or that descent fails too | The mission | Down where it is, said in the report as the last resort. On a roof or in a tree that flight fails acceptance, however truly it was reported |
| The vehicle is no longer in Offboard: PX4's battery action, another failsafe, a pilot | Vehicle state | The mission commands nothing more and reports what it sees: the mode, and where the drone came down |

**A closed stretch.** When a leg from a to b cannot be flown and the drone stops at s,
what is closed lies *ahead*: every point more than 0.1 m ahead of s in the leg's
direction, no more than 2 m beyond b, and within 2 m of the leg's line. The drone stands
on the edge of it, not in it. A way may leave backwards, along what was flown, or
sideways, at a right angle to the failed leg or more; none may have a point in the
closed stretch (rule 6), so none goes on in the blocked direction within 2 m of that
line. For a descent, ahead is below: no column within 2 m of that one is gone down lower
than the stop, and level legs from the stop's height are free. The keeper keeps closed
stretches to the end of the flight and holds every way against them. The drone never
stands inside one: each later stop lies on a leg of a way that had no point in any of
them, and on the edge of its own. Legs flown before are not held against them (the
fallback). Where a round found the part closed, the map holds the reason, and no
stretch is added; the count of three ends it either way.

**The descent is flown, not handed over.** From over the place the drone goes down the
column as a leg of its own, at 1 m/s, to the lowest height it may fly at (1.5 m). Only
there is PX4's landing asked for, and from 1.5 m there is no way back. Until then the
down camera looks into the column and its frames go to the map. Two things can happen
on the way down, and they are not the same:

- *Something is found.* A round finds the column closed, or the descent cannot be flown.
  The drone stops at once and goes no lower there. The way has failed; the next is made
  from where it stands, level at that height. With no failure left, the fallback begins
  with the part of the column just flown, upwards.
- *Nobody looked.* No check comes for 2 s. Nothing was found against the column. The
  drone stands for a second (not if the keeper was waited for before in this
  emergency), and if still no check comes it goes on down. The column was
  checked whole when the descent began; standing spends a pack that is failing; PX4's
  own landing, once the charge is gone, would come down this same column; and the other
  way out is a climb and a flight home without a map. This is the one place where a way
  is flown on a check older than 2 s.

Over the takeoff point nothing changes: PX4 lands from the height of the return.

**The fallback** is what is left when choosing has ended, in one of four ways: the
third way failed; no way was taken within 5 s of a stop; a complete list held no way;
the keeper, on a level leg, did not answer its one wait or was late again after it.
From then on the mission takes no list and starts no way.

The drone goes back through the points it has been at, the newest first: where it
stopped in this emergency, the points it reached on ways that failed, then the points of
the flight before the drop with loops left out (`_way_back`), to above the takeoff
point, where PX4 lands it as on the ordinary return. Every leg of it lies between two
points the drone has been at and was flown between them.

Where the keeper answers, it says two things each round: whether the body's own path
along the leg ahead (0.5 m round it) holds space *seen occupied*, and whether the column
at the point the drone stands at or flies to may be landed in (rules 5 and 6: a column
closed in this emergency is not gone down again). Margins, and space not seen, do not
count against a leg that was flown (L5). The mission starts a leg
when the keeper's word on it is there, or after 1 s without one; a keeper that once did
not answer is not waited for again.

- *No word* means the map is not available. That is not a leg found blocked: the leg is
  flown as it was flown before, and the drone comes down only over the takeoff point.
- *Seen occupied* means the leg is blocked for certain. It is not flown.
- *A good column*, checked within 2 s, at a point the drone has reached: it descends
  there, as above. One such descent at most. If something is found in that column, or
  it cannot be flown, the drone goes back up the part it flew, goes on to the takeoff
  point, and tries no other column. If the keeper falls silent in it, it goes on down,
  as in any descent.
- *A leg that cannot be flown, or is seen occupied.* The drone stops. Where the keeper,
  within 1 s, finds the column good where it stands, and no descent was tried: down
  there, and if that descent fails there is nothing left to choose: the last resort,
  where it stands. Otherwise the last resort at once.

**Time.** Every wait has its end: a stop 5 s, the one wait for a late keeper 1 s, a leg
twice its time and 5 s, in the fallback 1 s before a leg. With t the time of a leg (its
length at 3 m/s and 2 s; a column at 1 m/s), the drone is on the ground, or PX4 is
landing it, no later than

- 5 s for each stop, three at most (each begins a way or ends in the fallback);
- the sum of (2 t + 5 s) over the legs of each way begun, three at most;
- 1 s for the one wait for a late keeper;
- 1 s and (2 t + 5 s) for each leg of the way back, and 1 s more where one of them
  cannot be flown;
- one column down and up again in the fallback, (2 t + 5 s) each

after the drop was told. The tests reckon this from the ways given and the points flown
and hold every flight to it (AC4).

### 4.5 The states of the emergency

```mermaid
stateDiagram-v2
    [*] --> Kept: in flight
    Kept --> Kept: a round of the keeper
    Kept --> Stopping: a sudden drop
    Stopping --> Flying: standing, a list for this stop, the soonest way
    Stopping --> Descending: the same, and the place is right below
    Stopping --> Back: no way taken in 5 s, or a complete list with no way
    Flying --> Flying: next leg
    Flying --> Descending: over the place
    Flying --> Waiting: no check for 2 s, the keeper not yet waited for
    Waiting --> Flying: a check within 1 s, good
    Waiting --> Stopping: a check within 1 s, closed, a failure left
    Waiting --> Back: no check in 1 s, or closed and it was the third failure
    Flying --> Stopping: cannot be flown or found closed, a failure left
    Flying --> Back: the third failure, or no check for 2 s with the wait used
    Descending --> Descending: no check for 2 s, stands 1 s if not yet waited for, then on down
    Descending --> Landing: at 1.5 m, PX4's landing asked
    Descending --> Stopping: cannot be flown or found closed, a failure left
    Descending --> Back: the third failure
    Back --> Back: next leg of the way back
    Back --> BackDescending: at a point with a good column, no descent tried yet
    BackDescending --> Landing: at 1.5 m, PX4's landing asked
    BackDescending --> BackDescending: no check for 2 s, as in Descending
    BackDescending --> Back: cannot be flown or found closed, up again, no other column
    BackDescending --> LastResort: the same where the leg ahead could not be flown or was seen occupied
    Back --> Landing: over the takeoff point
    Back --> LastResort: a leg cannot be flown or is seen occupied, and no column there
    Landing --> [*]: on the ground
    LastResort --> [*]: PX4's landing where it is, reported
    Kept --> TakenOver: not in Offboard any more
    Stopping --> TakenOver
    Flying --> TakenOver
    Waiting --> TakenOver
    Descending --> TakenOver
    Back --> TakenOver
    BackDescending --> TakenOver
    Landing --> TakenOver: neither Offboard nor PX4's landing
    LastResort --> TakenOver: neither Offboard nor PX4's landing
    TakenOver --> [*]: the mission commands nothing and reports
```

| State | What the drone does | Leaves it when | To |
|---|---|---|---|
| Kept | Flies its plan, or its ordinary return. The keeper makes its rounds | A sudden drop | Stopping |
| Stopping | Holds where it was. The keeper makes the list for that point | Standing, and a list for this stop checked within 2 s, with a way | Flying on the soonest; Descending where the place is right below |
| | | No way taken within 5 s of the stop; or a complete list for this stop with no way | Back |
| Flying | A leg of the way, at one height | At the leg's end | Flying, the next leg; Descending over the place |
| | | No check for 2 s, the keeper not yet waited for in this emergency | Waiting |
| | | No check for 2 s, the one wait used | Back |
| Waiting | Holds where it stopped, 1 s at most | A check that finds the way good | Flying, the same way |
| | | A check that finds a part closed | As a failure, below |
| | | No check in 1 s | Back |
| Descending | Down the column, as a leg, to 1.5 m. With no check for 2 s it stands 1 s, if the keeper was not yet waited for, and then goes on | At 1.5 m | Landing |
| Flying, Descending | | The leg cannot be flown, or a round finds a part of the way closed: a failure. The first or the second | Stopping, where it is; the stretch ahead closed if it could not be flown |
| | | The third failure | Back |
| Back | Back along the legs flown, the newest first. Takes no list, starts no way | At a point whose column the keeper found good within 2 s, no descent tried yet | BackDescending |
| | | Over the takeoff point | Landing |
| | | A leg cannot be flown, or is seen occupied, and no column where it stands | LastResort |
| BackDescending | Down that column, as a leg, to 1.5 m. Entered once. A silent keeper as in Descending | At 1.5 m | Landing |
| | | It cannot be flown, or a round finds the column closed | Back, up the part flown; no other column |
| | | The same, where the leg ahead could not be flown or was seen occupied | LastResort, where it stands |
| Landing | PX4's landing: the last 1.5 m, or over the takeoff point from the return's height | On the ground | End |
| LastResort | PX4's landing where it is, said in the report | On the ground | End |
| Any but TakenOver | | The vehicle is not in Offboard (in Landing and LastResort: in neither Offboard nor PX4's landing) | TakenOver |
| TakenOver | Nothing of the mission's: no setpoint, no command | The flight ends | End: the report says what PX4 or the pilot did |

One object holds this: the state, the stop's count, the way in use, the failures
counted, the stretches closed, the points flown, whether a descent was tried on the way
back, whether the keeper was waited for, and the clocks.

**It ends.** The states fall into three groups, and no arrow leads from a later group to
an earlier one. *Choosing* (Stopping, Flying, Waiting, Descending): a way is begun three
times at most; a way has finitely many legs; every stop, wait and leg has its limit;
Waiting is entered once at most, since the keeper is waited for once. *Going back*
(Back, BackDescending): the points of the way back are finite and passed in one
direction; every leg has its limit; BackDescending is entered once. *The ends*
(Landing, LastResort, TakenOver). The circle the first review found (fallback, descent,
failure, fallback, and again) cannot be walked: after the one descent on the way back
there is no other. A map that keeps changing stops nothing; only a part of the way in
use found closed does.

## 5. Risks

**Assumptions that can fail, and what then**

| Assumption | If it fails | Response |
|---|---|---|
| A keeper's round fits 0.4 s under Gazebo's load (measured offline only) | No way taken within 5 s of a stop: every sudden drop ends in the fallback | Measured first (AC10). If it does not hold, work stops and this design is revised before anything else is built |
| A place lies within 12 m (offline: 4.2) | The fallback: a flight back on a failing pack until a point with a good column | AC9 sets a floor on how often the keeper finds one; the report says how the flight ended |
| The charge reading tells a sudden drop | A reading that stops is the existing rule's case (home after 30 s), not this one. A sag under load taken for a drop lands the drone away from home for nothing. A fall just under the figures is not told | Held for 1 s; the rate from before the window; the edges tested (AC18). The figures are for the simulator's fall; a real pack's are M6's |
| The drone can stand where the rule speaks | In wind it does not stand within 5 s | The fallback, and where a leg of that cannot be flown, the last resort |
| One lock keeps the keeper and the decisions apart | A deadlock or a starved keeper is a silent keeper | The fallback; fixed cases block the keeper (AC5); the tick takes no lock (AC8) |
| The keeper's six checks are right | A way is given that is not good | Random worlds judged by the test's own geometry (AC17, AC20); every way given on eight scenes judged on their truth (AC11) |
| The mission flies the way it said it took | It changes between ways in motion, or cuts across | The random flights follow the way announced, leg by leg (AC3) |
| 1 m beyond the margin is open enough | Too little, and the drone comes down 3 m from a wall; more, and fewer places are left | Measured offline with 2 m in its place: a way from 217 of the 229 positions against 220, right below from 133 against 138. The figure is the owner's (below) |

**What can regress.** The ordinary return (the same file changes): AC12. The tick's rate
and the decisions' time, with one more thread on the same processor: AC8, AC13. The
places `may_land` gives: AC11.

**What remains, and is not given by this work**

- *Between two rounds.* A round every 0.5 s and up to 0.4 s of work: for nearly a second
  the drone may fly on towards something the frames already show, up to about 3 m at
  3 m/s. Every planned leg has this exposure today, from its decision to its end; here it
  is shorter. L3 closes it, for all legs; this design does not rest on L3.
- *The soonest of the candidates*, not of all places: the limits of 4.1.
- *What the ground is.* Water or a glass roof low down is ground to the map, and on a
  neighbour's lot the drone knows less still. A site map marking ground not to land on is
  the remedy; the keeper would leave such columns out.
- *The last 1.5 m*, which are PX4's, and *everything below PX4's critical level*.
- *A descent with a silent keeper* goes on with nobody looking, for the column's seconds
  at most (4.4).
- *Two faults at once on a level leg.* A pack that fails and a keeper that does not
  answer send the drone home along the legs flown, without a map, however near a place
  was. A leg flown is trusted before a leg only seen (L5), and that is kept.
- *A fast drain that is no sudden drop by the figures* (0.9% a second for a minute, say)
  turns the drone for home by the budget, and where the charge does not last, PX4's
  action takes it: today's behaviour, unchanged here.

**For the owner to settle with the review of this design**

1. The figures that tell a sudden drop: 10% of a full charge in 10 s beyond the rate
   from before, held for 1 s. (First review: acceptable as provisional figures for the
   simulator, with the edges tested: AC18.)
2. A sudden drop comes down at the soonest place however much charge is left, on a
   neighbour's ground as on the owner's. The preference for the lot is taken out, as the
   first review advised.
3. A silent keeper during a descent: on down, as the first review advised (4.4), with
   two flights that show it (AC19).
4. "Open space" and "no gap", which the standard names and does not measure. Here: open
   space is 1 m beyond every margin; the first leg leads away into it; everything after
   lies in it, so no passage under 6 m is flown (4.1). The figure of 1 m is a proposal.
5. New, and not in this design: whether a charge that will no longer carry the drone
   home, without a fall at once, should start this same rule (the last item of "What
   remains"). It would be a second way into Stopping and change nothing after it.

## 6. Acceptance

All of it is in one pull request: the injection, the scorer, the keeper, the mission's
part, the tests and the flights. Three kinds of test are named below. *Random worlds*:
the keeper alone, against a world of the test's own (boxes with margins, space seen free
as the test's own rays show it, a start anywhere, closed stretches). *Random flights*:
the mission and the keeper together against such a world, with a lot and ground beyond
it, a fall at once or over seconds, boxes that appear after the fall (6 m or more ahead
of the drone: what the rounds can answer, section 5), legs that cannot be flown, a
keeper that is late or silent. *Lists of the test's own*: the mission alone.
In all three the oracle is the test's own geometry and its own search; it shares no code
with the planner, the keeper or the mission.

<!-- Agree on the first three columns before coding. Replace Pending with actual results
     and evidence before opening the PR. -->

| ID | Condition and expected outcome | How to verify | Observed result and evidence |
|---|---|---|---|
| AC1 | A flight with no sudden drop and a safe landing is "not injected" and does not pass. (Pull request 81's scorer passed two such flights.) | `sim/fault_check.py drop` on two kept ordinary low-battery flights (`20261220-161931`, `20261220-164355`), and a unit test in `sim/test_fault_check.py` | Pending |
| AC2 | The scorer fails a drop flight that ends on a roof, under a crown, within 1 m of a house, away from the place it named, or by a last resort on a roof or in a tree; one that rises above the start of the way it is on; one whose first leg goes nearer a wall; and one that leaves the lot before the rule spoke | Unit tests on traces made for each, in `sim/test_fault_check.py`; the count of cases is asserted | Pending |
| AC3 | The way announced is the way flown, and the whole flight is safe by geometry. In 1000 random flights, from the drop on: (a) between a way's announcement and its end every position is within 0.5 m of that way's own line (start, legs in their order, column), and the progress along it never goes back by more than 0.5 m; (b) a way is announced only with the drone standing within 0.5 m of its start; (c) in the fallback every position is within 0.5 m of the line through points the drone had been at, passed in one direction, or in the one column gone down on the way back: down, and where that fails up again; (d) apart from what was announced, the path, straight between each two positions and sampled every 0.1 m, is in no box, and on a way it is no nearer a box known at the stop than the rules allow (on the first leg no nearer than its start by more than an eighth of that box's widened margin, after it the margin and 1 m away) and never more than 0.5 m above the way's start; (e) off the lot only after a sudden drop | `pytest src/wukong_mission/test/test_way_down_flights.py`; counts asserted for: the place right below, a first leg away, a failure followed by another way, each of the four ways into the fallback, a descent on the way back, a box on a leg and in a column, a place off the lot | Pending |
| AC4 | It ends. In the same flights each ends on the ground; three ways begun at most; the keeper waited for once at most; the fallback entered once at most and no way begun after it; one descent on the way back at most; no point of a later way, and no later descent, in a closed stretch; on the ground within the time of 4.4, reckoned by the test from the ways given and the points flown | The same test, by the test's own clock and count | Pending |
| AC5 | Twenty-one fixed cases, each as 4.4 says: (1) the place right below (taken, no leg); (2) a list that is 2 s old before the drone stands (the next list is taken); (3) the drone does not stand (the fallback at 5 s); (4) an empty list that is not complete (the next is waited for); (5) the keeper one round late (the same way goes on); (6) silent on a level leg (the fallback); (7) silent during the descent (on down); (8) late in a descent and later on a level leg (the fallback at once: one wait); (9) something found in the column during the descent (stops above it, another way level from there); (10) a wall ahead that cannot be flown through (the next way leaves sideways or backwards, no point of it in the closed stretch); (11) a first leg away that cannot be flown (the next list leads away by another leg); (12) several ways sharing one closed leg; (13) the third failure; (14) the third failure a descent that cannot be flown (the fallback does not go down that column); (15) no place within 12 m (the fallback, down at the first point with a good column); (16) a descent on the way back that fails (up again, home, no other column); (17) a leg of the way back seen occupied (not flown; down where it stands if the column is good, the last resort where that fails), and the same leg with the keeper silent (flown); (18) a plan whose way home was not yet flown (the fallback does not use it); (19) a place reached only over an obstacle (reached round it at one height, or not given); (20) the map changing every round far from the way (no stop); (21) a drop during a decision | One named test each in `src/wukong_flight/test/test_way_down.py`, `src/wukong_mission/test/test_keeper.py` or `test_way_down_flights.py` | Pending |
| AC6 | The mission's choice. Against lists of the test's own (good ones, too old, made for another stop, with a leg that climbs, with a place not below the last point, on the lot and off it): the way taken is the soonest of a list that answers this stop and is no older than 2 s, a list that fails the mission's arithmetic is not flown, the lot makes no difference, and the ordinary return takes none | `pytest src/wukong_flight/test/test_way_down.py -k choice`; counts asserted | Pending |
| AC7 | The tests would fail on a wrong implementation: each of at least 25 defects put back, one at a time, fails a test. The list names every finding of pull requests 81 and 82 and of the reviews of this design | `python3 sim/mutation_check.py way_down` prints one line a defect; all caught | Pending |
| AC8 | The tick never waits. (a) With a keeper blocked for 5 s while it holds the map's lock, the mission goes on stepping, a setpoint each step, no step over 50 ms. (b) In flight the node records for every tick the time since the setpoint before it was sent to PX4, which a slow tick and a late tick both show, and the time the mission's own step took. In the flights of AC14 and AC19, from the rule speaking to the ground, no interval is over 0.3 s (less than a round of the keeper may take, so a tick that waited for one would show; PX4 leaves Offboard after 1 s without a setpoint) and no step of the mission over 0.1 s | (a) a unit test. (b) both figures for each flight, printed by `sim/fault_check.py drop`. Baseline first: the same record on two flights before the keeper exists, reported beside. The virtual machine stalls at times (of 35 kept flights of 2026-12-22, 8 had a tick of 0.3 s, and the longest gap between ticks was 1.1 s): a flight over either figure is reported, is no valid flight of AC14 or AC19, and is flown again | Pending |
| AC9 | The keeper finds something. On `basic` and on `tree_corner`, from the positions where a decision is taken and from the middle of each leg of 2 m or more, the list holds a way at 85% or more and is `complete` at 95% or more. (The estimate of 4.2: 100% and 94%.) | `sim/mission_check.py basic tree_corner -v` prints both shares for each scene | Pending |
| AC10 | The keeper fits its time under Gazebo's load: over all rounds of the flights of AC14 the median work is 0.1 s or less and no round is over 0.4 s; the list for a stop is there within 1.5 s of the stop in every one (the rule allows 5 s); and every list a way was taken from is `complete`. Measured first, on two flights, before the mission's part is built | Each round logs its work; `sim/fault_check.py drop` prints the median, the longest, the time to the list and whether it was complete | Pending |
| AC11 | Every way the keeper gives is good on the scenes' truth: level; the first leg no nearer the house mesh or a crown than it starts (0.7 m allowed: an eighth of the widest margin); every other leg and the column the margin and 1 m from them (0.5 m allowed for what measuring adds); the column clear to the ground. Eight scenes, ways on the lot and off it, no problem | `sim/mission_check.py` on the eight scenes prints ways checked and problems for each; on `owner_home` the one problem known on main (a photo from above) and no other | Pending |
| AC12 | The ordinary return is as it was: a battery drained as planned comes home with 15% or more, PX4's own action never fired, and no way down is taken | `BATTERY=<s> OFFLINE=1 ./scripts/eval_m2.sh` once on `basic` and once on `tree_corner`, PASS by `sim/fault_check.py battery` | Pending |
| AC13 | A mission without a fault is as it was: PASS on `basic` and on `tree_corner`, and no decision takes more than half as long again as the longest of the kept flights of 2026-12-22 on that scene (4.5 s and 14.0 s) | `OFFLINE=1 ./scripts/eval_m2.sh` once a scene; the decide times in `run_task.log` | Pending |
| AC14 | The finish line of 2026-12-20: the fall injected in each of four phases (survey, going to a viewpoint, photographing, return) on `basic` and on `tree_corner`, each case passing twice in a row: 16 valid flights, all on the last commit. A pass is the scorer's, on the simulation's truth. Of the flight: the fall shown in the charge recorded, and the rule speaking within 3 s of it; clear of every house and tree by the margins from takeoff to the ground; the report true. Of each way taken: begun standing; never more than 0.5 m above its start; its first leg no nearer a house or crown than its start (0.7 m allowed); the soonest of the list logged at its stop, and that list `complete`. Of the way that reached the ground: down at its place, 2.5 m or more from any house and from the edge of any crown, within its seconds, half as much again and 5 s. A flight that ends by the fallback passes only where a complete list for its stop held no way and it came down at the takeoff point or in a column the keeper found good; it is named in the pull request | `BATTERY_DROP=<part> BATTERY_STEP=<pattern> OFFLINE=1 ./scripts/eval_m2.sh <scene>`, PASS by `sim/fault_check.py drop`; the run ids, the commit and the figures of each flight in the pull request | Pending |
| AC15 | When PX4 takes over, the mission commands nothing more and the report says so | A unit test: the vehicle leaves Offboard in each state of 4.5; no setpoint and no command after it | Pending |
| AC16 | `./scripts/check.sh` passes | The command, on the last commit | Pending |
| AC17 | Nothing sooner is left out. In 500 random worlds, with the start anywhere a drone could stand (in open space, in the band beside it, beside a closed stretch): every way the keeper gives is good by the test's own check of the six rules; the place right below the start is given wherever the test finds it good; and where the list is `complete`, the test's own exhaustive search over the same candidates finds no way more than 1 s sooner than the keeper's soonest | `pytest src/wukong_mission/test/test_keeper.py -k soonest`; counts asserted for: the place right below, a place reached by one leg, by a search round a box, a first leg away, no way at all, lists not complete | Pending |
| AC18 | A sudden drop is told at its edges, by the rate from before the window. The test's pack drains 4% a minute, and a fall is given as what it adds to that. Told: 10.5% at once, at 15 s, 70 s and 300 s of flight; 11% in 2 s after 70 s (the reviewer's case); 12% spread over 9 s; 12% across 12 s without readings. Not told: 9.5% at once, at the same three times; 12% spread over 15 s; 15% taken back within 1 s; ten minutes of the drain alone; the drain doubled. In the flights of AC14 the rule speaks within 3 s of the fall | `pytest src/wukong_flight/test/test_battery.py -k sudden`; the count of cases asserted; the time to the rule for each flight by `sim/fault_check.py drop` | Pending |
| AC19 | A silent keeper during the descent, in simulation: the keeper is stopped by the test as the descent begins. The drone stands 1 s at most, goes on down and lands at the place named; the scorer passes the flight as in AC14; the report says the keeper fell silent. One flight on `basic` and one on `tree_corner` | `KEEPER_STOP=descent BATTERY_DROP=<part> OFFLINE=1 ./scripts/eval_m2.sh <scene>`; the run ids in the pull request. Something found in the column during a descent is AC5's fixed case and a count of AC3: Gazebo has nothing to put there | Pending |
| AC20 | Away first, and no gap. In random worlds with the start in the band beside open space or within a margin (200 at least), by the test's own distances: along the first leg the distance to a box never falls by more than an eighth of that box's widened margin; its end, every later leg and the column keep the margin and 1 m from every box. In worlds where the only near ground lies beyond a gap of 3 to 5.9 m between two boxes (100 at least): no way passes the gap | `pytest src/wukong_mission/test/test_keeper.py -k "away or gap"`; counts asserted. On truth in flight: AC11 and AC14 | Pending |

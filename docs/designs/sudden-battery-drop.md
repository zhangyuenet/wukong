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
and let it find the lines to them itself: lines nobody had checked, the first place on
the way home instead of the nearest (71 m, 61 s), and a scorer that passed flights with
no fall injected. What that and the reviews of this design taught, and the design rests
on: a place being safe says nothing of the way to it from where the drone is; a way is
made from where the drone stands; what was found forbids a move whoever asks for it,
and is not forgotten when the map forgets; and a rule is read against the code it rests
on before it is written. The history is in this branch's commits and in pull requests
81 and 82.

## 2. Goal

**One result.** When the charge falls at once, the drone stops, moves level away from
walls and crowns where it stands near them, and is on the ground at the safe place it
can reach soonest from where it stopped, by a way every part of which was checked from
there. By that way it does not climb and passes through no gap, and it never comes down
on a roof or in a tree. Where no such way is to be had it goes back the way it came,
which rises and falls as the flight did; and where it knows no safe way at all it holds
and asks to be taken over: it does not go down into what it has seen. The report says
what happened, where it landed and what was not inspected.

**Must keep working.** The ordinary return of a battery drained as planned, flown as it
is today, with the drop rule on. Its tests and flights keep what they test; those whose
input is a sudden drop by 4.4's figures get another input (AC12; section 6, "Inputs
that are a sudden drop"). The tick's rate: PX4 leaves Offboard when the controller's
proof of life stops (AC8). Missions without a fault: the same result, and decisions
within AC13's bound.

**Outside the scope.**
- Real-time braking on what the cameras see (L3, not built; `PLAN.md` section 10).
- What PX4 does below its critical level; set for the real drone in M6.
- What the ground is (water, glass). The map tells free space from occupied.
- A better end for the ordinary return when a leg flown before cannot be flown.
- The model choosing what to give up in a fault: M4's next item.
- The figures that tell a sudden drop on a real pack (M6).
- A pack that drains fast without falling at once: the budget's case, as today. Asking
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

G is chosen. It is the only one in which the line from the drone to the place is checked
from where the drone is, and the tick never waits for a search. It is also what the
published work found does
([reference report](../references/2026-12-22-emergency-landing-after-a-sudden-battery-drop.md),
weak evidence, said there): landing sites and the ways to them are worked out apart from
the control loop, and the part in the loop only selects.

## 4. Design

### 4.1 A way down, and the one check for every way

A *way* is the stretch from where the drone stands to a place, and the column it
descends in. The keeper makes a *list* of them for one point, the *stop point*: where
the mission holds the drone.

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
        E["Tells a sudden drop, stops, chooses by the decision table,<br/>keeps the record, checks every move against it, flies"]
    end
    X["PX4: below its critical level, or when a pilot takes over,<br/>the vehicle is no longer the mission's"]
    V --> K
    K -- "a list, a check, its word on the way back:<br/>each replaced whole" --> S
    S --> E
    E -- "the point it stopped or holds at, the way it took,<br/>the way back as it stands, the record" --> K
    E -- "setpoints and the land command" --> X
```

| Layer | Answers for | Does not |
|---|---|---|
| The map (`VoxelMap`, the zones, the limits) | What space was seen free and what is occupied | Know of batteries, of ways, or of the drone's plan |
| The keeper (a class of its own in `wukong_mission`, owned by `HouseTask`, its own thread) | Turning the map and the record into ways down from the point the mission gave, soonest first; checking the way in use again each round, whole; saying what it found; keeping what it has seen occupied since the drop | Send a command, or decide when a way is used or which |
| The mission (`Mission`, in the tick) | Telling a sudden drop; stopping; choosing; keeping the record; checking every move against it by arithmetic; flying; the time limits | Read the map, search a path, or wait for anybody |
| PX4 | What happens below its critical level and when a pilot takes over | Get contested by the mission |

- **A round of the keeper.** Take in the depth frames kept since the last round. Then
  one of three. A way in use (the mission says which): check everything of it not yet
  flown, whole. On the way back: the column at the point the drone is at. Otherwise
  make the list for the point the mission gave: in normal flight where the drone was
  when the round began (what a drop there would find, counted for AC9); at a stop the
  stop point, made again each round until a way is taken. A round a second in normal
  flight; from the drop to the ground every 0.5 s, and at once when the mission reports
  a stop or reaches a point of the way back. 0.4 s of work at most, 0.3 s of it the
  search. From the drop on every round also gives the keeper's word on the way back
  (4.4). An error in a round is caught and costs that round, not the keeper.
- **Threads.** The tick reads the newest list and the newest check, which the keeper
  replaces whole, and takes no lock that a keeper or a decision can hold. The answer to
  a slow keeper is an old list, never a late setpoint. Frames are taken into the map by
  one thread at a time, under one lock: by a decision while one runs, by the keeper
  between decisions; the keeper reads the map under the same lock. A decision still
  running when a drop is told is asked to give up, and its answer is dropped.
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
  - `Mission._way_back` gives the targets the drone reached (within 0.5 m), which
    differ in height as the flight did; `HouseTask._way_home` and `Mission._rest_home`
    may give legs of the plan seen free and not flown, so neither is used.
  - `ChargeReading.measured()` takes in the last minute and `rate()` is the highest
    rate of the flight and never falls again: neither is what a drop is told against.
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
  from round to round. Under Gazebo's load nothing is measured yet: AC10 measures it
  first.

### 4.3 What allows a move, and what forbids it

A way is *checked* when the keeper, in one round and with every frame up to then in the
map, has found good (4.1) everything of it not yet flown: from where the drone is along
the leg it is on, every leg to fly, the whole column. Whole or not at all. A check says
what it is a check of: the stop's count, the way, and the point along it that it was
made from; and where it finds the way closed, which part: a leg or the column. The
mission tells the keeper which way it took and takes a check only if it names the way
in use; a check of a way that has failed, come late, is no check of the next. A word on
the way back (4.4) says the point it was made from: a point of the way back waits only
for a word made there, and what any word says seen occupied is kept, wherever it was
made. The mission starts a way, and moves on along one, only while its last check is no
older than 2 s. The age of a list, a check or a word is counted on the link's clock
(the node's, `Mission._clock`, the charge's; the keeper stamps by it too), which does
not stop, not on the mission's own, which leaves out the time a lost vehicle state was
waited for.

It does not stop when the map changes: frames change the map all the time, mostly far
from the way. It stops when a round finds a part of the way closed, and when no check
has come for 2 s.

The mission makes no way of its own. Every way a sudden drop can take is one of the
keeper's; the takeoff point is a candidate among the others; the rest of the plan, its
way home included, is dropped at the stop and never flown.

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
  every word on the way back. This is exact, and it holds wherever something was seen,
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
  - *A place on the way back*, once the keeper's word says the body's path along a
    leg of the way back, or down the takeoff column, seen occupied (4.4). The word
    names, for each such leg, the first point of its line where that is so, and the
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
  before each of the six moves, and on a leg of the way back when a word comes:
  against the columns and stretches as above, and against the places said seen
  occupied. With the keeper answering or silent, whatever the map says by then, on a
  way, on the way back and on the last way.
- *Down a column only on a check.* A descent that is no leg flown before begins only
  in a column found good, whole, within 2 s, or over the takeoff point.
- *Where nothing allows a move, the drone holds* (4.4, no known safe way). Standing
  still is always allowed.

### 4.4 The terms of the decision table

**Telling a sudden drop.** By the charge alone, in three steps.

1. *What the charge was.* No single reading is trusted for it: of three readings in a
   row, the middle one by charge is taken, with its time. The *reference* is that of the
   three newest readings 10 s old or more. The *rate from before* is the drain from that
   of the first three readings of the flight to the reference; before 20 s lie between
   the two it is the rate set for the pack (`battery_rate`: with the simulator's drain
   the line of step 2 then lies at about 10.5%, for the first half minute of a flight).
   Readings are those taken in flight, as `ChargeReading` takes them. Nothing is told
   until three of them are 10 s old, 12 s into a flight; a fall before then is told
   then, and one in a flight's first 3 s may not be told at all.
2. *A fall.* A new reading lies at or under the *line*: what the reference leads to at
   that moment (the reference, less the time since it at the rate from before), less
   10% of a full charge.
3. *It stays.* The next reading lies at or under the same line, which is not moved.
   One above it drops the matter. Where no reading follows within 2 s, the one stands.

From the drop to the ground the pack is not trusted: the rule does not ask whether the
charge left would cover the way home.

With every reading there the reference is about 11 s old, and a steady drain is told as
a sudden drop from about 0.9% a second above the rate before. Where readings are
missing the reference is older, for 10 s after they come again too, and less is needed:
after 4% a minute, a drain of 0.9% a second in all is not told with every reading and is
told with two in a row missing as it begins; a full charge in 150 s is not told with
five missing and is told with seven. That
is meant: across a gap the readings cannot say whether the charge fell at once or
drained fast, and what may be a sudden drop is taken for one; the log says across how
long a gap. A reading that stops is the existing rule's (home after 30 s), and when
readings come back the same three steps apply. A fall slower than this is drain at a
higher rate, and is the budget's, as today. An earlier fall that was not told raises
the rate from before for the rest of the flight, and the figure with it: little late in
a flight (12% lost a hundred seconds earlier make 10% about 11%), more early in one
(after 9.9% lost at 25 s a fall at 40 s is told at once only from about 14%).

**The stop.** The mission holds where the drone is (as `_brake` does: the setpoint is
the position now), drops the rest of the plan, and gives the keeper that point with a
count: the *stop point*. The drone runs on a little along the leg it was on, which was
checked, and comes back. It *stands* when it is within 0.5 m of the stop point and
slower than 0.3 m/s. Ways are made from the stop point itself.

**A leg cannot be flown** when the drone has not come 0.5 m nearer its end in 5 s, or
the leg has taken twice its time and 5 s. The descent is a leg too, and cannot be flown
either once the drone is 0.5 m off the column's line.

**The descent is flown, not handed over.** From over the place the drone goes down the
column as a leg of its own, at 1 m/s, to the lowest height it may fly at (1.5 m). Only
there is PX4's landing asked for, as today (`Mission._land`): the command every second
and the setpoint held, until PX4 is seen in its landing. Until it is seen there the
vehicle is still the mission's, and something found stops the asking; from then on the
mission cannot stop the landing. On the way down the down camera looks into the column and
its frames go to the map. Two things can happen on the way down. They are two faults
and are never answered alike:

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

**The way back** is what is left when choosing has ended (the decision table says
when). The drone goes back through the points it has been at, the newest first: where
it stopped in this emergency, the points it reached on ways that failed (the part of a
column it went down is such a part: going back up it is a leg of the way back), then
the points of the flight before the drop with loops left out (`_way_back`), to above
the takeoff point, where PX4 lands it as on the ordinary return. Every leg lies between
two points the drone has been at and was flown between them. They rise and fall as the
flight did: the way back may climb, which a way down never does. On it the mission
takes no list and starts no way.

From the drop on the mission gives the keeper the way back as it stands: the points
still to pass, which change only when one is passed or one is added. Every round the
keeper gives its *word on the way back*. It says the point the drone was at when it was
made, and: for each leg left and for the takeoff column, whether the body's own path
(0.5 m round the leg's line; down the column to 0.5 m above the ground) holds space
*seen occupied*, and where first on that line; and, on the way back, whether the column
at that point is good. Margins and space not seen do not count against a leg flown. A
word of *seen occupied* is a finding and goes into the record at once, in whatever
state the mission is and wherever the word was made (4.3): the leg is not begun, and a
drone already on it stops. *No word* is no finding: at a point of the way back the
mission waits for a word made with the drone standing there, 1 s at most, then flies
the leg as it was flown before, and comes down only over the takeoff point. Once such a
word has failed to come, the mission does not wait at the points after it until a word
comes again.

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

AwaitTakeover is the one wait without a limit, and an exception to `CONVENTIONS.md`
section 6 ("every wait has a timeout ... after takeoff, brake first, then land"), said
here as one: the landing that rule ends in is the move that was found unsafe, and no
time passed makes it safe. It is what is left when flying by itself has failed, not a
safe end. This design cannot promise what follows when PX4 takes the drone (in the
simulator a return at the critical level, climbing and straight, and a landing where
it is at the emergency level). It can be shown in simulation; before real flight it is
looked at again, with PX4's settings (M6). A flight that ends there has failed the
rule: it passes no acceptance flight (AC14), and the scorer names it and judges where
the drone came down as for any flight.

### 4.5 The decision table and the states

One table says what the mission does. Its rows are grouped by state; "the record" is
4.3's, and every move in it is one of 4.3's six.

| Row | State | When | What the mission does | To |
|---|---|---|---|---|
| 1 | Kept: in flight, no emergency | The budget finds the charge short: drained as planned | The ordinary return, as today: home with the reserve. It takes no way down and never leaves the lot. The keeper goes on with its rounds | Kept |
| 2 | | A sudden drop is told, in any phase: on a leg, standing, in a decision, in a hold, on the ordinary return. Not once PX4's landing has been asked for | Holds where it is, drops the plan, gives the keeper the stop point | Stopping |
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
| 14 | Back: along the legs flown, newest first. At each point the column first, then the leg ahead | At a point short of the takeoff point a word made with the drone standing there, no older than 2 s, finds the column good (rules 5 and 6), and no descent was tried on the way back | Goes down there | BackDescending |
| 15 | | The leg ahead is not in the record; and a word made with the drone standing at this point has come, or 1 s has passed without one (after a word has failed to come the mission does not wait again until one comes) | Flies it | Back |
| 16 | | The leg ahead is in the record (it goes against a column or a stretch, or passes within 1 m of a place said seen occupied), also when the word comes with the drone on it; or it cannot be flown | Does not fly it, or stops on it. Where it could not be flown, the stretch ahead goes into the record | NoWay |
| 17 | | Over the takeoff point; its column is not in the record, and the word has come or 1 s has passed, as in row 15 | Asks for PX4's landing from the return's height, as in row 11; row 18 applies until PX4 is seen landing | Landing, once PX4 is seen landing |
| 18 | | Over the takeoff point; its column is in the record | Does not land there, and asks for the landing no more where it was asked for | NoWay |
| 19 | NoWay: holds, reports that it knows no safe way, gives the keeper the point | Within 5 s the drone stands, and a list for this point, checked within 2 s, holds a way that passes row 3's arithmetic | Takes the soonest: the last way | LastFlying; LastDescending where the place is right below |
| 20 | | 5 s have passed and no way was taken; or a `complete` list for this point holds no way | Nothing more of its own | AwaitTakeover |
| 21 | AwaitTakeover: holds its position, reports that the drone must be taken over | Anything but row 23 | The one setpoint. No list, no plan, no move | AwaitTakeover |
| 22 | Landing: PX4 is seen landing; with the time limits it has today | On the ground | The report | End |
| 23 | Any state | The vehicle is no longer the rule's: it left Offboard other than into the landing the mission is asking for (PX4's battery action, another failsafe, a pilot; in Landing: it is in neither Offboard nor PX4's landing) or was disarmed off the ground; PX4 is not seen landing within today's limit after it was asked; or one of the mission's own checks in flight ended the flight (below) | Commands nothing more of this rule's. An existing check does what it does today. The report says which it was, the mode, and where the drone came down | TakenOver |

```mermaid
stateDiagram-v2
    [*] --> Kept: in flight
    Kept --> Kept: the ordinary return, as today
    Kept --> Stopping: a sudden drop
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

One object holds this: the state, the stop's count, the way in use, the failures
counted, the record, the points flown, whether a descent was tried on the way back,
whether the keeper was waited for on a way, whether its word once failed to come on
the way back, and the clocks.

**The order in a tick.** Two rows of one state can hold in the same tick: the drone
reaches a leg's end, 1.5 m or a point of the way back in the very tick in which a
check or a word says something else. The mission goes by one order:

1. Row 23 first, and the mission's own checks in flight with it.
2. Then what has arrived since the tick before is taken in: the keeper's lists, checks
   and words, and what the mission finds itself (a leg or a descent that cannot be
   flown). Findings go into the record before any row is tried.
3. Then the rows of the state in the order below, and the first that holds is taken. A
   move is begun or gone on with only if 4.3 allows it on what step 2 took in.

| State | Its rows, in this order |
|---|---|
| Kept | 2, 1 |
| Stopping | 3, 4, 5 |
| Flying, LastFlying | 7, 8, 6 |
| Waiting; LastFlying in its wait | 9, 10 (from LastFlying to AwaitTakeover, as row 8 says) |
| Descending, BackDescending, LastDescending | 12; the 1 s of row 13, where it is due; 11 |
| Back, at a point short of the takeoff point | 14, 16, 15: each once the word made with the drone standing there has come, or the wait of row 15 is over |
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

after the drop was told. The tests reckon this from the ways given and the points flown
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
| A keeper's round fits 0.4 s under Gazebo's load (measured offline only; the distances to what was seen occupied took up to 0.36 s where worked out afresh) | No way taken within 5 s of a stop: every sudden drop ends in the way back | Measured first (AC10), with those distances kept from round to round. If it does not hold, work stops and this design is revised before anything else is built |
| A place lies within 12 m | The way back: a flight on a failing pack until a point with a good column. On a narrow lot this is no rare case: on `close_neighbours` 24 of 69 positions had no place | AC9 sets a floor on the two scenes the flights are flown on; the report says how the flight ended. The figure for such a lot is set with the real site |
| The charge reading tells a sudden drop | Taken for a drop, and the drone lands away from home for nothing: two low readings in a row (a sag under load); two high readings among three in a row, told some 12 s later; one low reading followed by 2 s without any. Not told: a fall just under the figures, or within the noise of them; a fall in a flight's first 3 s; a fall after an earlier one that raised the rate from before (4.4) | The reference and the rate rest on the middle of three readings, the line is fixed when a fall is first seen, and the next reading confirms; the edges are tested (AC18). The figures are for the simulator's fall; a real pack's are M6's |
| The drone can stand where the rule speaks | In wind it does not stand within 5 s | The way back, and where a leg of that cannot be flown, NoWay |
| One lock keeps the keeper and the decisions apart | A deadlock or a starved keeper is a silent keeper | The way back; the tick takes no lock (AC8) |
| The keeper's six checks are right | A way is given that is not good | Random worlds judged by the test's own geometry (AC17, AC20); every way given on eight scenes judged on their truth (AC11) |
| The mission flies the way it said it took | It changes between ways in motion, or cuts across | The random flights follow the way announced, leg by leg (AC3) |
| 1 m beyond the margin is open enough | Too little, and the drone comes down 3 m from a wall; more, and fewer places are left | Measured offline with 2 m in its place: a way from 217 of 229 positions against 220. A figure for the simulator that can be set; with wind, position error and a real camera it is set again (M6) |
| Everything the map holds occupied higher than 0.5 m above the ground is a thing to keep 3 m from; the ground is at one height | A voxel wrongly occupied, or ground that rises more than 0.5 m, closes space that is open: fewer places; on the way back a leg not flown, and NoWay. A thing lower than 0.5 m is taken for ground. A crown first seen after the drop is held at a wall's 3 m | Measured offline (4.2); on truth in eight scenes (AC11) |
| The route flights of the ordinary return can be brought to their place by a drain that is no sudden drop (reckoned offline only, not flown; section 6) | A case does not pass twice in a row in the simulator | Its plan or its steering is changed, never the rule: no switch and no looser figure. If a case cannot be made to pass, work stops and the owner is told |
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
- *What the keeper saw after its last word* before it fell silent (a round: a second
  with a keeper on time) never reaches the mission; and what it would have seen later,
  nobody sees.
- *The mission's own checks in flight* still land the drone where it is (4.5): for a
  lost vehicle state, a position reset or a landing asked for, also in NoWay, in
  AwaitTakeover and above a column found closed. They are other faults; lost link and
  lost localization are M4's later items, and this state is theirs to look at.
- *A pack that fails and a keeper that does not answer*, on a level leg, send the drone
  home along the legs flown, without a map, however near a place was.
- *The way back climbs* where the flight came down, and comes down where the flight
  went up, on no check but that it was flown (L5).
- *The first leg away* is not in open space (4.1, rule 3).
- *AwaitTakeover* is a degraded end, not a safe one (4.4): shown in simulation only,
  and looked at again before real flight.
- *A sudden drop told across a gap in the readings* may have been a fast drain.
- *A fast drain that is no sudden drop* goes home by the budget, and where the charge
  does not last PX4's action takes it: today's behaviour, and the next design's
  subject (section 2).

**For the owner to confirm with the go-ahead.** The reviews advised on the first six,
the owner decided the seventh (2026-12-23), and the design is written on that:

1. The figures that tell a sudden drop: 10% of a full charge under what the charge of
   some 11 s before leads to, at the rate from before, confirmed by the next reading.
   Provisional, for the simulator.
2. A sudden drop comes down at the soonest place however much charge is left, on a
   neighbour's ground as on the owner's, with no preference for the lot.
3. A silent keeper during a descent: on down, under the four conditions of 4.4.
4. Open space is 1 m beyond every margin, a figure for the simulator that can be set.
5. A charge that will no longer carry the drone home, without a fall at once: a design
   and a pull request of its own, right after this one.
6. With no known safe way: a hold, one last way if a list gives one within 5 s, then
   AwaitTakeover: a hold with no more decisions of the drone's own, until a pilot or
   PX4 takes it. Never a landing into what was found by this rule's own choice. The
   5 s are a figure to set; the mission's existing checks keep their landings (4.5).
7. Decided: the drop rule has no switch, and acceptance keeps every protection on. The
   tests of the ordinary return whose input is a sudden drop by item 1's figures get
   another input: `BATTERY_FAST` 150 s by default, and the route flights a drain steered
   within the figures (section 6, "Inputs that are a sudden drop").

## 6. Acceptance

All of it is in one pull request: the injection, the scorer, the keeper, the mission's
part, the tests and the flights. Three kinds of test are named below. *Random worlds*:
the keeper alone, against a world of the test's own (boxes that are zones with margins,
boxes only seen: occupied in the map and no zone; space seen free as the test's own
rays show it, a start anywhere, a record with columns and stretches). *Random flights*: the mission
and the keeper together against such a world, with a lot and ground beyond it, a fall
at once or over seconds, a trail that rises and falls, a plan whose way home was not
yet flown, boxes that appear after the fall while the keeper answers (6 m or more ahead
of the drone; on a leg of a way or of the way back, the one the drone is on too; in a
column, in the takeoff column) and boxes the map forgets
again, legs that cannot be flown, a keeper that is late, silent, or silent and back, a
command for PX4's landing lost on the way (one not lost is taken in its tick).
What is found reaches the mission at any tick, also the very tick in which the drone
reaches a leg's end, 1.5 m, a point of the way back or the takeoff point. No
box appears on the drone's path after the keeper's last word before a silence, or in
a column after its last word before a command for PX4's landing that is taken: nobody
looks there, or nobody has
said so yet (section 5). *Lists of the test's
own*: the mission alone. In all three the oracle is the test's own geometry and its own
search; it shares no code with the planner, the keeper or the mission.

**Injection.** `BATTERY_DROP=<part>` takes that part of a full charge out of the
simulated pack at 20% a second, at the moment `BATTERY_STEP=<pattern>` picks (pull
request 81's injection, taken over): the fall the figures of 4.4 are set for.

**Every protection stays on** (the owner's rule, 2026-12-23): acceptance in the
simulator switches no safety protection off, goes round none and loosens none so that a
test passes. A test may choose its input and inject a fault; what judges it does not
rest on the logic under test. The drop rule has no switch, and every test and flight
named in this section runs with it. A fault injected is an input, not a protection
switched off: the keeper the test stops in AC19 is the fault that flight is about.

**Inputs that are a sudden drop.** The tests of the ordinary return made the charge
fall fast, so that the budget turned the drone at a place of their choice. By 4.4's
figures these falls are sudden drops; with the rule on each would end in a way down and
test the budget no longer:

- `BATTERY_STEP` alone: a full charge in `BATTERY_FAST` 40 s (in the kept flight
  `20261220-164355` 10% in 4.1 s, on the line);
- the five route flights of `sim/battery_routes.py` with a fall (loop, hover, home,
  away, hold): a full charge in 10 or 20 s for 4 to 7 s, 20% to 60% of a charge as
  flown;
- in `test_mission.py`: two tests of the budget that set the charge to 5% and keep it
  there (the two that give one reading of 20% or 30% are no drop by step 3 of 4.4, and
  stay); tests on a pack that drains from takeoff faster than a full charge in about
  100 s (in a flight's first half minute the rate from before is the rate set); and the
  draws of the random tests that are one by the test's own reckoning (the pack of 90 s;
  those of 120 s and 160 s where the readings stop for some seconds early in a flight).

Each gets another input and keeps what it tests. None is dropped, no count a test
asserts today goes down, and the defect each was written against, put back, still fails
the changed test (AC7).

- `BATTERY_FAST` becomes 150 s by default (0.67% a second: 7.3% in 11 s; with readings
  missing it can be told, 4.4).
- The route flights: no figure is fixed here. On a pack that drains fast from takeoff
  the budget turns the drone at a time the curve sets, not at the place (offline, on a
  vehicle timed as the kept flights, the figures the fourth review fitted to each case
  passed 3 of 5). So a test may steer its drain by the margin the mission itself
  reckons (the `blind` case times its fault by that margin today), within 4.4's
  figures; and a plan may change (a hover to wait in before the place, a longer leg) as
  long as the case's decision is the one asked for.
- The unit tests: another input (a pack short from the start, or a drain within the
  figures) and the same decision asserted; the random tests change their draws only as
  far as it takes.
- The old inputs stay as tests of the other side: on each the drop rule speaks and the
  ordinary return is not taken (AC5, AC18).

**What judges them.** Steering by the mission's margin picks the moment of an input and
proves nothing about the budget's sum; no test takes it for that. A steered flight is
judged on what is recorded apart from that sum: the decision the log names; where the
drone was when it was taken, by the true pose at that moment; the true poses of the
flight, back at the takeoff point; the charge PX4 reported at the end and PX4's own
warnings; and the readings. For those the node writes every reading given to the
mission, with its time, to a file of the run (the drop flights of AC14 are judged on the
same file); the scorer's own reckoning of 4.4 finds no sudden drop in it, and in the
flights of AC12(c) a file that does not reach from takeoff to the landing fails the
flight. That the budget's sum is right rests on tests that steer nothing: the random
flights of the budget, held to the test's own account of the charge, and the flights on
a pack drained steadily (`BATTERY=<s>`), scored on the charge landed with. And in every
test of the budget the test's own reckoning of 4.4, which shares no code with the
mission, is put to the readings given: an input it calls a sudden drop fails the test as
a wrong input, whatever the mission did.

<!-- Agree on the first three columns before coding. Replace Pending with actual results
     and evidence before opening the PR. -->

| ID | Condition and expected outcome | How to verify | Observed result and evidence |
|---|---|---|---|
| AC1 | A flight with no sudden drop and a safe landing is "not injected" and does not pass. (Pull request 81's scorer passed two such flights.) The fast fall of the second, the ordinary return's injection, is no drop injected: the run's `battery.txt` names none | `sim/fault_check.py drop` on two kept ordinary low-battery flights (`20261220-161931`, `20261220-164355`), and a unit test in `sim/test_fault_check.py` | Pending |
| AC2 | The scorer fails a drop flight that ends on a roof, under a crown, within 1 m of a house or away from the place it named; one that goes lower in a column after the mission recorded it closed (0.5 m allowed for the stop); one that ends awaiting takeover, wherever the drone came down afterwards; one that rises above the start of the way it is on; one whose first leg goes nearer a wall it began beside; and one that leaves the lot before the rule spoke | Unit tests on traces made for each, in `sim/test_fault_check.py`; the count of cases is asserted | Pending |
| AC3 | The way announced is the way flown, and the whole flight is safe by geometry. In 1000 random flights, from the drop on: (a) between a way's announcement and its end every position is within 0.5 m of that way's own line (start, legs in their order, column), and the progress along it never goes back by more than 0.5 m; the last way is a way in this; (b) a way is announced only with the drone standing within 0.5 m of its start; (c) on the way back every position is within 0.5 m of the line through points the drone had been at, passed in one direction, or in the one column gone down on the way back: down, and where that fails up again; (d) every way announced is, by its own line and the test's own distances, as the six rules allow against the boxes known at its stop; and the path flown, straight between each two positions and sampled every 0.1 m, is in no box and never more than 0.5 m above the start of the way it is on; (e) off the lot only after a sudden drop | `pytest src/wukong_mission/test/test_way_down_flights.py`; counts asserted for: the place right below, a first leg away, a failure followed by another way, each of the four ways into the way back (rows 4 and 5, a third failure, a late keeper), a way back that climbs and one that comes down, a descent on the way back, a box on a leg and in a column, a box only seen, a last way, a place off the lot | Pending |
| AC4 | It ends. In the same flights each ends on the ground or in AwaitTakeover; three ways begun at most; the one wait for a late keeper on a way (row 8) used once at most; the way back entered once at most and no way begun on it; one descent on the way back at most; NoWay entered once at most and left within 5 s; one last way at most; NoWay only where, in the test's own world, the leg ahead of the way back or the takeoff column held a box, lay in the record or could not be flown; nothing commanded in AwaitTakeover but the one setpoint; a map that changes every round away from the way stops nothing; and each end reached within the time of 4.5, reckoned by the test from the ways given and the points flown | The same test, by the test's own clock and count; counts asserted for flights that end on the ground by a way, by the way back and by a last way, and in AwaitTakeover | Pending |
| AC5 | The decision table, row by row. For each of its 23 rows, and for each alternative a row names in its condition or its outcome, a named test puts the mission in that state and condition and checks what it does and the state it goes to; row 2 once for each phase it names, and once in each of the five situations of the route flights with the fall they had until now (a full charge in 10 or 20 s): the drop is told and the ordinary return is not taken; rows 6 to 8 and 11 to 13 once for each state they name. The ties of 4.5's order, each by a named test that makes both hold in one tick: 1.5 m with the column found closed, in each of the three descents, and once with the drone 0.5 m off its line (it stops, no landing is asked for, the column is in the record); 1.5 m as the check turns 2 s old with the keeper not yet waited for (it stands first); the column found closed after the landing was asked for and before PX4 is seen landing, the first command lost on the way (no command more), from a descent and over the takeoff point; a leg's end with the way found closed, in Flying and in LastFlying, and as the check turns 2 s old (no next leg, no descent); a point of the way back with the leg ahead in the record and the column there good (down it), and with a word of seen occupied on the leg ahead in the tick of arrival (not begun); the takeoff point with a word against its column in the tick of arrival (no landing asked for). And eight chains by name, each as earlier reviews gave it: the keeper one round late (the same way goes on); late in a descent and later on a level leg (Back at once: one wait); a first leg away that cannot be flown (the next list leads away by another leg); several ways of one list sharing a leg that cannot be flown (none of them is taken next); the third failure a descent that cannot be flown (the way back does not go down that column); a plan whose way home was not yet flown (the way back does not use it); the second review's chain (the leg ahead seen occupied, the column where the drone stands good, down it, something found in it: stops above it, never lower there, up the part flown, NoWay at the top, and a last way, where one is given, is not that column); the drone 0.6 m off the column's line with the keeper silent (stops) | `pytest src/wukong_flight/test/test_way_down.py -k "row or tie or chain"`; the tests are counted against the table and the lists | Pending |
| AC6 | The mission's choice. Against lists and checks of the test's own (good ones; too old; grown 2 s old before the drone stands; empty and not complete; made for another stop; with a leg that climbs; with a place not below the last point; that goes against the record; on the lot and off it; a check that names another way or another stop; a word made from another point than the one the drone stands at; a check that grew old while a lost vehicle state was waited for): the way taken is the soonest of a list that answers this stop and is no older than 2 s; an empty list that is not complete is waited on; a way that fails the mission's arithmetic is passed over; a check that does not name the way in use is no check of it; a word made elsewhere is not the word a point waits for, and what it says seen occupied is kept; the lot makes no difference; and the ordinary return takes none | `pytest src/wukong_flight/test/test_way_down.py -k choice`; counts asserted | Pending |
| AC7 | The tests would fail on a wrong implementation: each of at least 30 defects put back, one at a time, fails a test. The list names every finding of pull requests 81 and 82 and of the reviews of this design. And for each test of the budget whose input changes (section 6), the defect it was written against, put back, fails the changed test: the two versions of pull request 68 on which random flights landed short among them (41c76b5 and 74942ca, kept in the list as patches: their branch will be deleted) | `python3 sim/mutation_check.py way_down`, and `battery` for the budget's, print one line a defect; all caught | Pending |
| AC8 | The tick never waits. (a) With a keeper blocked for 5 s while it holds the map's lock, the mission goes on stepping, a setpoint each step, no step over 50 ms. (b) In flight the node records for every tick the time since the setpoint before it was sent to PX4, which a slow tick and a late tick both show, and the time the mission's own step took. In the flights of AC14 and AC19 no interval is over 0.3 s (PX4 leaves Offboard after 1 s without a setpoint) from the rule speaking until PX4 is seen in its landing: from then on the mission sends none, as today (`Mission._land`). And no step of the mission is over 0.1 s from the rule speaking to the ground | (a) a unit test. (b) both figures for each flight, printed by `sim/fault_check.py drop`; a unit test of it on a trace that PX4 lands: the silence after the hand-over fails nothing. Baseline first: the same record on two flights before the keeper exists, reported beside. The virtual machine stalls at times (of 35 kept flights of 2026-12-22, 8 had a tick of 0.3 s, and the longest gap between ticks was 1.1 s): a flight over either figure is reported, is no valid flight of AC14 or AC19, and is flown again | Pending |
| AC9 | The keeper finds something. On `basic` and on `tree_corner`, from the positions where a decision is taken and from the middle of each leg of 2 m or more, the list holds a way at 85% or more and is `complete` at 95% or more. (The estimate of 4.2: 100% and 94%.) | `sim/mission_check.py basic tree_corner -v` prints both shares for each scene | Pending |
| AC10 | The keeper fits its time under Gazebo's load: over all rounds of the flights of AC14 the median work is 0.1 s or less and no round is over 0.4 s; the list for a stop is there within 1.5 s of the stop in every one (the rule allows 5 s); and every list a way was taken from is `complete`. Measured first, on two flights, before the mission's part is built | Each round logs its work; `sim/fault_check.py drop` prints the median, the longest, the time to the list and whether it was complete | Pending |
| AC11 | Every way the keeper gives is good on the scenes' truth: level; the first leg no nearer the house mesh or a crown it begins beside (within the margin and 1 m of it) than it starts (0.7 m allowed: an eighth of the widest margin), and the margin and 1 m from every other; every later leg and the column the margin and 1 m from all of them (0.5 m allowed for what measuring adds), and 2.5 m from every other thing the scene's truth holds higher than 0.5 m (the car on `driveway`); the column clear to the ground. Eight scenes, `driveway` among them, ways on the lot and off it, no problem | `sim/mission_check.py` on the eight scenes prints ways checked and problems for each; on `owner_home` the one problem known on main (a photo from above) and no other | Pending |
| AC12 | The ordinary return is as it was, and the drop rule is on in every test and flight of it. (a) A battery drained steadily comes home with 15% or more, PX4's own action never fired, no sudden drop told and no way down taken; the same at a picked moment with the new default of `BATTERY_FAST`. (b) Each of the five route flights with a fall takes the decision named for it today, in its place: by the true pose at the moment of the decision, within 1 m of the leg, the hover's point or the point where the hold began. It lands at the takeoff point with 15% or more, PX4's action never fired and no sudden drop told: twice in a row. The cases without a fall (blind, early, ground) pass as today. (c) In the flights of (a) and in the five with a fall the readings written for the run (section 6) reach from takeoff to the landing and are no sudden drop by the scorer's own reckoning of 4.4; how near the readings came to the line is printed. A flight in which the rule spoke, whose readings are a sudden drop, or whose file falls short, fails, and the scorer says which. (d) The unit tests of the budget pass with the rule on, on inputs that are no sudden drop by the test's own reckoning: those of section 6 with another input and the same decision asserted, the random tests with every count they assert today, none lower; and the changed tests still fail on the defects they were written against (AC7) | (a) `BATTERY=<s> OFFLINE=1 ./scripts/eval_m2.sh` once on `basic` and once on `tree_corner`, and `BATTERY=1500 BATTERY_STEP=<pattern> OFFLINE=1 ./scripts/eval_m2.sh basic` once, each PASS by `sim/fault_check.py battery`. (b) `./scripts/eval_battery_routes.sh` twice in a row, every case passing both times. (c) unit tests of both scorers on traces made for each: the rule spoke; the readings are a sudden drop; the file ends before the landing; the decision taken on another leg. (d) `pytest src/wukong_flight/test/test_mission.py`; the counts asserted, beside those of main, in the pull request | Pending |
| AC13 | A mission without a fault is as it was: PASS on `basic` and on `tree_corner`, and no decision takes more than half as long again as the longest of the kept flights of 2026-12-22 on that scene (4.5 s and 14.0 s) | `OFFLINE=1 ./scripts/eval_m2.sh` once a scene; the decide times in `run_task.log` | Pending |
| AC14 | The finish line of 2026-12-20: the fall injected in each of four phases (survey, going to a viewpoint, photographing, return) on `basic` and on `tree_corner`, each case passing twice in a row: 16 valid flights, all on the last commit. A pass is the scorer's, on the simulation's truth. Of the flight: the fall shown in the charge recorded, and the rule speaking within 3 s of the first reading that shows it (the time from the injection is printed too); clear of every house and tree by the margins from takeoff to the ground; the report true. Of each way taken: begun standing; never more than 0.5 m above its start; its first leg no nearer a house or crown it began beside than its start (0.7 m allowed) and the margin and 1 m from every other (0.5 m allowed); the soonest of the list logged at its stop, and that list `complete`. Of the way that reached the ground: down at its place, the margin and 1 m from every house and from the edge of every crown, 0.5 m allowed (2.5 m from a house, 3.5 m from a crown in leaf, 5 m from a bare one), within its seconds, half as much again and 5 s. A flight that ends by the way back passes only where a complete list for its stop held no way and it came down at the takeoff point or in a column the keeper found good; it is named in the pull request. A flight that ends in AwaitTakeover, or taken over, does not pass | `BATTERY_DROP=<part> BATTERY_STEP=<pattern> OFFLINE=1 ./scripts/eval_m2.sh <scene>`, PASS by `sim/fault_check.py drop`; the run ids, the commit and the figures of each flight in the pull request | Pending |
| AC15 | When the vehicle is no longer the rule's, the rule commands nothing more and the report says so; and from the drop on the plan's own rules do not act | Unit tests: the vehicle leaves Offboard other than into the landing the mission is asking for, and is disarmed off the ground, in each state of 4.5; PX4 takes a command for its landing a tick after a finding stopped the asking (taken over); PX4 is not seen landing within today's limit after it was asked; in each state but Landing and TakenOver, and not while a landing is asked for, each of the mission's own checks in flight ends the flight (the vehicle's state lost, a position reset that could not be followed, a landing requested) and does what it does today; no setpoint and no command of this rule's after it. And in each state the budget, the rule for a reading that stops, the plan's time limit for a leg and the hold for a pilot change nothing | Pending |
| AC16 | `./scripts/check.sh` passes | The command, on the last commit | Pending |
| AC17 | Nothing sooner is left out. In 500 random worlds, with the start anywhere a drone could stand (in open space, in the band beside it, beside a stretch of the record or just over its edge): every way the keeper gives is good by the test's own check of the six rules; the place right below the start is given wherever the test finds it good; a place that can be reached only over an obstacle is reached round it at one height or not given; and where the list is `complete`, the test's own exhaustive search over the same candidates, from the same first leg where the keeper's ways have one, finds no way more than 1 s sooner than the keeper's soonest | `pytest src/wukong_mission/test/test_keeper.py -k soonest`; counts asserted for: the place right below, a place reached by one leg, by a search round a box, a first leg away, the column at the first leg's end, no way at all, lists not complete | Pending |
| AC18 | A sudden drop is told at its edges, as 4.4's three steps say. The test's pack drains 4% a minute, its set rate is the default (6.7% a minute), it gives a reading a second unless the case says otherwise, and a fall is given as what it adds to the drain. Told: 10.5% at once, at 70 s and at 300 s of flight; 10.2% at once at 70 s; 11% at once at 15 s (against the rate set for the pack); 11% in 2 s after 70 s; 12% spread over 9 s; 12% across 12 s without readings; a drain of 0.9% a second in all across 13 s without readings (logged as told across a gap); 10.1% inside 30 s without readings, with a reading a second after them (the third review's case B: told with the second reading after the gap); 10.5% at once 100 s after one reading 15% too low, and at 70 s of a flight whose first reading was 15% too high; 11.5% at once 100 s after 12% spread over 15 s; 30% at once at 8 s of flight (told with the readings at 12 s and 13 s, and not sooner); a fall after which no reading follows (told 2 s after its one reading); the inputs the tests of the ordinary return had until now: a full charge in 10 s, in 20 s and in 40 s, begun at 40 s of flight (told within 4 s, 5 s and 7 s of its beginning), and the charge set at once to 5% and kept there (told with the reading after); a pack that drains from takeoff in 90 s (told at 13 s to 14 s, against the rate set); begun at 70 s of flight, a full charge in 150 s with seven readings in a row missing as it begins, and 0.9% a second in all with two missing (told across the gap, and logged as that). Not told: a full charge in 150 s begun at 70 s with five readings missing as it begins; a full charge in 150 s begun at 70 s with every reading there (the new default of `BATTERY_FAST`: the budget's); a pack that drains from takeoff in 110 s; 9.5% at once, at 70 s and at 300 s; 9% and 10.2% at 15 s; 12% spread over 15 s; one reading 15% too low or too high, back to the line with the next; one reading 15% too high at 300 s with the reading after it missing (the third review's case A: neither at 310 s nor at 311 s); ten minutes of the drain alone; the drain doubled, with every reading and across 40 s without; 0.9% a second in all with every reading there (the budget's); 30% at once with the flight's second reading | `pytest src/wukong_flight/test/test_battery.py -k sudden`; the count of cases asserted; the time from the first reading that shows the fall to the rule, for each flight of AC14, by `sim/fault_check.py drop` | Pending |
| AC19 | A silent keeper during the descent, in simulation: the keeper is stopped by the test as the descent begins, after the check the descent began on. The drone stands 1 s at most, goes on down within 0.5 m of the column's line and lands at the place named; the scorer passes the flight as in AC14; the report says the keeper fell silent. One flight on `basic` and one on `tree_corner` | `KEEPER_STOP=descent BATTERY_DROP=<part> OFFLINE=1 ./scripts/eval_m2.sh <scene>`; the run ids in the pull request. Something found in the column during a descent is row 12's test and a count of AC21: Gazebo has nothing to put there | Pending |
| AC20 | Away first, and no gap. In random worlds with the start within a widened margin, or within 3 m of a box only seen (200 at least), by the test's own distances: along the first leg the distance to a box whose widened margin held the start never falls by more than an eighth of that margin; from every other box the first leg keeps the margin and 1 m; to every point of a box only seen it comes no nearer than the start was, or than 3 m where the start was farther, by more than an eighth of 3 m; its end, every later leg and the column keep the margin and 1 m (3 m) from every box. Two cases by name: a wall 2.1 m to one side and another 7.9 m to the other, and a leg of 1 m towards the far one is good; 1.6 m from one box only seen and 2.9 m from another, and a leg that passes the second at 2.1 m is not. In worlds where the start is in open space and the only near ground lies beyond a gap of 3 to 5.9 m between two boxes, both zones, both only seen, or one of each (150 at least): no way passes the gap | `pytest src/wukong_mission/test/test_keeper.py -k "away or gap"`; counts asserted, for each kind of pair too. On truth in flight: AC11 and AC14 | Pending |
| AC21 | No move without what allows it, and nothing found is forgotten (4.3). (a) In the 1000 random flights, by the test's own record of what the keeper said and when: from the drop on, every descent that is no leg of the way back begins in a column the keeper found good within 2 s before, or is PX4's landing from 1.5 m, or is PX4's landing over the takeoff point; no command for PX4's landing is sent in a tick by which a finding against that column had reached the mission, the first command or a later one; once a descent has stopped or a leg could not be flown, no later move goes against the column or stretch as the test itself reckons it by 4.3 (no setpoint in it; from a start over its edge, none deeper in it); once the keeper has said the body's path along a leg of the way back, or down the takeoff column, seen occupied, that leg is not begun, no setpoint lies farther along it where the drone is on it, and that column is not landed in; all this in every state, with the keeper silent before or after, and with the box that caused it gone from the map again; no way given comes nearer than the rules allow to a box seen since the drop, gone from the map or not; no column or stretch holds the stop point it was made at; and with no known safe way nothing is commanded but the hold and the one last way. (b) Four cases made by hand on the project's own `VoxelMap`, each with the box cleared from the map again by later frames, and each failing when the part named is taken out. The third review's: a box found in a column during a descent, the descent stopped; that column is in no later list and is not the last way's (the keeper's memory and the record's column, each by itself). The same in the takeoff column, the keeper then silent: the way back does not land there (the record's column). A box seen beside a later leg of the way in use, the way failed: no later way passes within 3 m of where it was (the keeper's memory). A box seen on a later leg of the way back and in the takeoff column while the keeper answers, the keeper then silent: that leg is not flown, that column not landed in (the record's places) | (a) the same test as AC3; counts asserted for: a column found closed in each of the three descents, a column closed after a silence, the takeoff column said seen occupied and after a failed descent in it, a leg of the way back said seen occupied before the way back began, before the drone reached it and with the drone on it, a stop over the edge of an earlier column or stretch, a finding in the tick of an arrival (a leg's end, 1.5 m in each of the three descents, a point of the way back, the takeoff point), a finding between the first command for PX4's landing and PX4 seen landing, a box the map forgot, NoWay with a last way and without. (b) `pytest src/wukong_mission/test/test_way_down_flights.py -k forgotten`; the parts taken out are defects of AC7's list | Pending |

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
first discussion of the present design (pull request 82, documents only) found four
more things, all answered below: a way made for an older map, a way that
climbs, a column not checked again, and a drone that stops at every change of the map.
The lesson of both: a place being safe says nothing of the way to it from where the
drone is, and a rule must be read against the code it rests on before it is written.

## 2. Goal

**One result.** When the charge falls at once, the drone is on the ground at the safe
place it can reach soonest, by a way every part of which was checked from where the drone
was; it never comes down on a roof or in a tree; and the report says what happened, where
it landed and what was not inspected.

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

## 3. Alternatives

| | Option | For | Against |
|---|---|---|---|
| A | Leave it: PX4's battery action | Nothing to build | A straight return crosses crowns and roofs; a landing where it is may be on the roof. Fails the standard |
| B | Land where it is, at once | The simplest; seconds | Where it is may be over the roof or beside a crown. A hold that came down where it was ended on the roof, 7.4 m up (owner's scene, 2026-12-12) |
| C | Cut the way home at its first open place (pull request 81's core) | No new leg | Not the nearest: 71 m and 61 s measured; none on the way means all the way home |
| D | Give the flight layer the places, let it find the lines (pull request 81 as it grew) | Near places | Lines nobody checked; state spread over flags; three P1s of one kind |
| E | Fixed safe spots set before the flight (a site map, PX4 rally points) | Simple; PX4 knows rally points | Fixed before the drone has seen anything; PX4 flies to them straight |
| F | Search when the drop comes | Always the newest map | The answer is late when it is needed: a decision holds the task for up to 14 s (measured), and the tick must not wait |
| **G** | **Ways down kept ready by the layer that holds the map; the mission only chooses and checks** | **The way is checked from where the drone is, and is there before it is needed** | **A thread, a lock on the map and a state object to get right; processor time on the development machine** |

G is chosen. It is the only one in which the line from the drone to the place is checked
and the answer does not have to be waited for. It is also what the published work found
does ([reference report](../references/2026-12-22-emergency-landing-after-a-sudden-battery-drop.md),
weak evidence, said there): landing sites and the ways to them are kept ready before the
failure, and the part in the control loop only selects.

## 4. Design

### 4.1 The unit is a way down

The stretch from where the drone is to a place, every part checked, and the column it
descends in. It carries what it was made for, so that the mission can refuse it by
arithmetic alone.

| Field | Meaning |
|---|---|
| `along` | The stretch the drone was on when the way was made: the point it came from and the point it was flying to (a leg of the plan, a leg flown before, or the part of a failed leg it has flown). Hovering, both are the same point |
| `join` | Which end of that stretch the way starts from. The drone reaches it along the stretch it is on. No other line leads onto a way down |
| `legs` | From the join to over the place, all at the join's height: round an obstacle or not at all, never over it. Each is checked as a leg of any plan is (the limits, every zone with its margin, the swept space seen free), except that the owner's lot does not bound it |
| `place` | Where it comes straight down, and from what height. The column keeps outside every zone and margin, and all of it within 1 m was seen free by the depth cameras, unbroken, to 0.5 m above the ground (`may_land`, from pull request 81, where every place given was checked on the scenes' truth) |
| `top` | The highest point of the way from the join on. A sudden drop takes no way whose `top` is more than the arrival tolerance (0.5 m) above the drone: level or down, no climb |
| `off_lot` | Whether any point of it lies off the owner's lot. Only a sudden drop takes such a way |
| `seconds` | From the join to the ground: a leg at 3 m/s and 2 s, the column at 1 m/s, PX4's landing of the last 1.5 m. The mission adds the time to the join |
| `checked` | When the keeper last checked the whole of it, with every depth frame up to then in the map |

The way home is one more way down, made by the mission from the legs it has flown (and
the plan's own way home where the drone is on it). It needs no map and no check. It is
worked out in one place and is the same for the ordinary return, for a sudden drop's
choice and for the fallback.

### 4.2 Who does what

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
| The map (`VoxelMap`, the zones, the limits) | What space was seen free and what is occupied | Know of batteries, of ways, or of the drone's plan |
| The keeper (`HouseTask`, its own thread) | Turning the map into ways down for the stretch the drone is on, nearest place first; checking the way in use again each round, whole; remembering the stretches that could not be flown and dropping every way through them | Send a command, or decide when a way is used or which |
| The mission (`Mission`, in the tick) | Telling a sudden drop; choosing; refusing a way that does not fit where the drone is or whose check is old; flying it; stopping; the time limits; the fallback | Read the map, search a path, or wait for anybody |
| PX4 | What happens below its critical level and when a pilot takes over | Get contested by the mission |

- **A round of the keeper.** Take in the depth frames kept since the last round. Check
  the way in use, if there is one, whole. Then make ways from both ends of the stretch
  the drone is on: to the points flown through, the points planned and a 2 m grid of
  columns within 12 m, nearest first, until six are found or its time is used. A round a
  second in normal flight, every 0.5 s once a way is chosen, and at once when the mission
  reports a new stretch or asks; 0.4 s of work at most.
- **Threads.** The tick reads the newest list, which the keeper replaces whole, and takes
  no lock that a keeper or a decision can hold. The answer to a slow keeper is an old
  list, never a late setpoint. Frames are taken into the map by one thread at a time,
  under one lock: by a decision while one runs, by the keeper between decisions; the
  keeper reads the map under that lock.
- **What the code does today**, read before this was written: a frame is kept in flight
  every 1 m or 15° a camera (`depth_camera.py`), and frames enter the map only when a
  decision asks (`HouseTask._update_voxels`). So between decisions somebody has to take
  them in, and holding still the map does not change. `Planner.path` tries heights above
  both ends, so it is not used here: the search is at one height (`Planner._astar`).
  PX4's landing cannot be stopped by the mission, so the descent is flown (4.4).
- **Measured, offline** (`basic` and `tree_corner`, ray-cast depth, no Gazebo): a depth
  frame taken into the map 6 to 7 ms, 40 ms at most; a level search to every column of
  the grid with `may_land`, twice, 12 to 16 ms, 99 ms at most. From the 99 positions
  where these two missions took a decision, a level way through space seen free to a
  column it may land in existed at 98 (the one without: 30 m up, over the house). Under
  Gazebo's load nothing is measured yet: AC10 measures it first.

### 4.3 Validity: one rule, for every state

A way is *checked* when the keeper, in one round and with every frame up to then in the
map, has found good everything of it not yet flown: the stretch joined along, every leg
to fly, the whole column. Whole or not at all. The mission starts a way, and moves on
along one (joining, flying, descending), only while its last check is no older than 2 s.

It does not stop when the map changes: frames change the map all the time, mostly far
from the way, and a drone that stopped each time would hold until the pack was empty. It
stops when a round finds a part of the way closed, and when no check has come for 2 s.

Outside the rule, both named: legs flown before, which the fallback goes back along
whatever the map says of them (the risk L5 accepts for every way back), and the column
over the takeoff point, for which the person who placed the drone answers (L0). Standing
still is always allowed.

### 4.4 What is decided, and when

A *sudden drop* is told from drain by the charge alone: against the reading 10 s before
(or the last one, up to 30 s before), it has fallen by 10% of a full charge or more
beyond what the rate measured till then explains, and the readings of the next second do
not take it back. From then to the ground the pack is not trusted: the rule does not ask
whether the charge left would cover the way home, however much is left.

| Case | Seen by | What the mission does |
|---|---|---|
| **Ordinary return.** Drained as planned | The budget, as today | Home with the reserve, flown as today. It takes no way of the keeper's and never leaves the lot. The keeper goes on renewing its list |
| **Sudden drop**, and ways in the list fit | The charge, as above | The way soonest on the ground among those that fit: checked within 2 s, the drone within 0.5 m of its `along` stretch, its `top` not above the drone. The way home is one of them where it does not climb, and is taken only where it is the soonest. Where a way on the lot is within 3 s of the soonest, that one |
| Sudden drop during the ordinary return | The charge | The same, from the leg it is on |
| **A way no longer fits** before it starts: the drone off its `along` stretch, or its check older than 2 s | The mission, by arithmetic | That way is passed over; the next that fits |
| No way in the list fits, or the list is older than 2 s | The mission | Stop and hold. The keeper is asked at once and has 1 s. A list: choose from it. None, or none in it that fits: the fallback |
| A round finds a part of the way in use closed: a leg, the stretch joined along, the column | The keeper, in the list | The way has failed, as in the next row, without waiting for the drone to be stopped by it |
| A leg cannot be flown: the drone has not come 0.5 m nearer its end in 5 s of flying it. The descent is a leg too | The mission | Stop where it is. The rest of that leg, from there to its end, is closed with the margin (2 m) round it, for every way, whatever place it leads to. The keeper makes ways for the stretch just flown, and the mission chooses again. Three failures at most |
| **The keeper is late or silent**: no check of the way in use for 2 s, no answer in 1 s, its thread dead | The mission, by the times in the list | Stop and hold, and ask: 1 s. An answer: choose from it. No answer, or the keeper late a second time in this emergency: the fallback |
| Time is up: the drone is not yet descending after twice the seconds the first way promised and 20 s | The mission's clock, from the moment it told the drop | No more choosing: the fallback |
| **The fallback** | | Back the way it came, along the legs flown, which need no keeper and no map. It comes down at a point of that way whose column the keeper checked within 2 s; with the keeper silent there is none, and it goes on to the takeoff point |
| **No way at all**: a leg of the fallback cannot be flown | The mission | Down where it is, said in the report as the last resort. On a roof or in a tree that flight fails acceptance, however truly it was reported |
| The vehicle is no longer in Offboard: PX4's battery action, another failsafe, a pilot | Vehicle state | The mission commands nothing more and reports what it sees: the mode, and where the drone came down |

**The descent is flown, not handed over.** From over the place the drone goes down the
column as a leg of its own, at 1 m/s, to the lowest height it may fly at (1.5 m). Only
there is PX4's landing asked for. Until then the down camera looks into the column, its
frames go to the map, and a round that finds the column closed stops the descent like
any leg; ways are then made from where the drone stands, level at that height. From
1.5 m there is no way back. Over the takeoff point nothing changes: PX4 lands from the
height of the return.

### 4.5 The states of a way down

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

One object holds this: the way in use, the stretches closed, the failures counted, the
clock. A descent the fallback begins is a way in use like any other.

**It ends.** Standing still is bounded: an Asking lasts 1 s, and there are five at most
(one at the start, three after failures, one for a late keeper; late a second time, the
fallback). Choosing is bounded: five ways at most, and none after the clock runs out.
Flying is bounded: a way is finite, a leg without progress fails in 5 s, and a stretch
once closed is flown towards by no later way. The fallback is bounded by the legs flown,
and its only exits are the ground. A map that keeps changing stops nothing.

## 5. Risks

**Assumptions that can fail, and what then**

| Assumption | If it fails | Response |
|---|---|---|
| A keeper's round fits 0.4 s under Gazebo's load (measured offline only) | Lists grow old; every sudden drop ends in the fallback, which is pull request 81's first place on the way home at best | Measured first (AC10). If it does not hold, work stops and this design is revised before anything else is built |
| A place it may land in lies near (98 of 99 decision positions offline; not measured between them, nor over the roof) | The way home is the only way; a long flight on a failing pack | AC9 sets a floor on how often the keeper offers one; the report says which way was taken |
| The charge reading tells a sudden drop | A reading that stops is the existing rule's case (home after 30 s), not this one. A sag under load taken for a drop lands the drone away from home for nothing | Held for 1 s before it counts. The figures are for the simulator's fall; a real pack's are M6's |
| One lock keeps the keeper and the decisions apart | A deadlock or a starved keeper is a silent keeper: the fallback | A fixed case blocks the keeper (AC5); the tick takes no lock (AC8) |
| The mission's arithmetic is enough to refuse a way | A way is flown from where it was not made for | The random flights judge the positions flown by the test's own geometry (AC3) |

**What can regress.** The ordinary return (the same file changes): AC12. The tick's rate
and the decisions' time, with one more thread on the same processor: AC8, AC13. The
places `may_land` gives: AC11.

**What remains, and is not given by this work**

- *Between two rounds.* A round every 0.5 s and up to 0.4 s of work: for nearly a second
  the drone may fly on towards something the frames already show, up to about 3 m at
  3 m/s. Every planned leg has this exposure today, from its decision to its end; here it
  is shorter. L3 closes it, for all legs; this design does not rest on L3.
- *What the ground is.* Water or a glass roof low down is ground to the map, and on a
  neighbour's lot the drone knows less still. A site map marking ground not to land on is
  the remedy; the keeper would leave such columns out.
- *The last 1.5 m*, which are PX4's, and *everything below PX4's critical level*.
- *A silent keeper during a descent* sends the drone back up and home along the legs
  flown, which costs a failing pack more than going on down a column checked seconds
  before would risk. The rule is kept whole here.

**For the owner to settle with the review of this design**

1. The figures that tell a sudden drop: 10% of a full charge in 10 s, held for 1 s.
2. A sudden drop comes down at the soonest place however much charge is left, on a
   neighbour's ground too. A way on the lot is preferred within 3 s: this design's
   addition.
3. A silent keeper during a descent: the rule as it is (back up and home), or the
   exception (on down).
4. What "no gap" in the standard asks beyond the margins. Read here as: no leg that
   climbs, and none through space not seen free.

## 6. Acceptance

All of it is in one pull request: the injection, the scorer, the keeper, the mission's
part, the tests and the flights. "Random flights" are flights of the mission against a
world of the test's own (boxes with margins, a lot with ground beyond it, a fall at once
or over seconds, boxes that appear after the fall, a keeper that is late or silent); the
oracle is the test's own geometry on the positions flown and shares no code with the
planner, the keeper or the mission.

<!-- Agree on the first three columns before coding. Replace Pending with actual results
     and evidence before opening the PR. -->

| ID | Condition and expected outcome | How to verify | Observed result and evidence |
|---|---|---|---|
| AC1 | A flight with no sudden drop and a safe landing is "not injected" and does not pass. (Pull request 81's scorer passed two such flights.) | `sim/fault_check.py drop` on two kept ordinary low-battery flights (`20261220-161931`, `20261220-164355`), and a unit test in `sim/test_fault_check.py` | Pending |
| AC2 | The scorer fails a drop flight that ends on a roof, under a crown, within 1 m of a house, away from the place it named, or by a last resort on a roof or in a tree; and one that leaves the lot before the rule spoke | Unit tests on traces made for each, in `sim/test_fault_check.py`; the count of cases is asserted | Pending |
| AC3 | No line unchecked. In 1000 random flights every position after the drop is within 0.5 m of the stretch the drone was on, of a leg of a way checked within 2 s, or of a leg flown before; inside no box's margin; and off the lot only after a sudden drop | `pytest src/wukong_flight/test/test_way_down.py -k random`; counts asserted for: a way joined at either end, a failure followed by another way, the fallback, a box on a leg, on the stretch joined along and in a column, a place off the lot | Pending |
| AC4 | It ends. In the same flights each ends on the ground; five ways chosen at most; 5 s standing in Asking at most; no closed stretch flown towards again; on the ground within the time 4.5 bounds, reckoned by the test from the ways it gave | The same test, by the test's own clock and count | Pending |
| AC5 | Ten fixed cases, each as described: the keeper late; the keeper silent; the drone off the way's stretch when the answer comes; several ways sharing one closed leg; no place reachable; the map closing a leg before the way starts and while it is flown; the map closing only the column, before the descent and during it; a place reached only by climbing over an obstacle (reached round it at one height, or not offered); the map changing every round far from the way (no stop, on the ground within the seconds promised); the clock running out | One named test each in `test_way_down.py` and `src/wukong_mission/test/test_keeper.py` | Pending |
| AC6 | The soonest that fits is taken: in random flights with lists of the test's own (ways that fit, ways too old, off their stretch, climbing, off the lot), the way taken is the soonest that fits by the test's own reckoning, a way on the lot preferred within 3 s; a way off the lot is never taken by the ordinary return | `pytest src/wukong_flight/test/test_way_down.py -k choice`; counts asserted | Pending |
| AC7 | The tests would fail on a wrong implementation: each of at least 20 defects put back, one at a time, fails a test. The list names every finding of pull requests 81 and 82 | `python3 sim/mutation_check.py way_down` prints one line a defect; all caught | Pending |
| AC8 | The tick never waits. With a keeper blocked for 5 s the mission goes on stepping, a setpoint each step. In the 16 flights of AC14, from the rule speaking to the ground, no gap between ticks over 0.3 s (the node's own warning) | A unit test; the count of "no tick for" in each flight's `run_task.log`. Baseline: eight kept flights of 2026-12-22 had 0 to 4 in a whole flight, the longest 1.1 s. A flight with such a gap is flown again once and both are reported | Pending |
| AC9 | The keeper offers something. On `basic` and `tree_corner`, at 80% or more of its rounds along the mission there is a way down that a sudden drop could take, besides the way home | `sim/mission_check.py basic tree_corner -v` prints the share for each scene | Pending |
| AC10 | The keeper fits its time under Gazebo's load: over all rounds of the 16 flights of AC14 the median work is 0.1 s or less and no round is over 0.4 s. Measured first, on two flights, before the mission's part is built | Each round logs its work; `sim/fault_check.py drop` prints the median and the longest | Pending |
| AC11 | Every way the keeper gives is good on the scenes' truth: its legs keep the margins from the house mesh and every tree, at one height, and its column is clear to the ground. Eight scenes, no problem | `sim/mission_check.py` on the eight scenes prints ways checked and problems for each; on `owner_home` the one problem known on main (a photo from above) and no other | Pending |
| AC12 | The ordinary return is as it was: a battery drained as planned comes home with 15% or more, PX4's own action never fired, and no way off the lot is taken | `BATTERY=<s> OFFLINE=1 ./scripts/eval_m2.sh` once on `basic` and once on `tree_corner`, PASS by `sim/fault_check.py battery` | Pending |
| AC13 | A mission without a fault is as it was: PASS on `basic` and on `tree_corner`, and no decision takes more than half as long again as the longest of the kept flights of 2026-12-22 on that scene (4.5 s and 14.0 s) | `OFFLINE=1 ./scripts/eval_m2.sh` once a scene; the decide times in `run_task.log` | Pending |
| AC14 | The finish line of 2026-12-20: the fall injected in each of four phases (survey, going to a viewpoint, photographing, return) on `basic` and on `tree_corner`, each case passing twice in a row: 16 valid flights, all on the last commit. A pass is the scorer's: the fall shown in the charge recorded; the whole flight clear of every house and tree by the margins; on the ground at the place it named, 1 m or more from any house, under no crown; within the seconds the way promised and half as much again; the way taken the soonest that fit in the list logged at the choice; the report true | `BATTERY_DROP=<part> BATTERY_STEP=<pattern> OFFLINE=1 ./scripts/eval_m2.sh <scene>`, PASS by `sim/fault_check.py drop`; the run ids, the commit and the figures of each flight in the pull request | Pending |
| AC15 | When PX4 takes over, the mission commands nothing more and the report says so | A unit test: the vehicle leaves Offboard in each state of 4.5; no setpoint and no command after it | Pending |
| AC16 | `./scripts/check.sh` passes | The command, on the last commit | Pending |

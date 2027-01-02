# Holding or coming home when the link is lost

**M4 simulation. Proposed on 2027-01-01; under review, no code written.** The owner
answered its questions the same day (section 7). One answer added a fault to the scope:
the connection to PX4 that breaks and comes back (section 4.4). The go-ahead to write code
is still to come.

The standard it meets is the owner's of 2026-12-20, in
[OBSTACLE_AVOIDANCE.md](../OBSTACLE_AVOIDANCE.md), "Injected faults and wind: what
passes", "Lost link".

## 1. Problem

Two links can be lost in flight: the one between PX4 and the mission's process, and the
one between the mission and the AI model. Neither ends today as it should.

**The mission's process dies: PX4 flies home, straight, instead of holding.** PX4's
parameter for this, `COM_OBL_RC_ACT`, is at its default, Position. With no remote control
heard, PX4 v1.17.0 then takes the action of `NAV_RCL_ACT`, which is Return. Return sees no
obstacle. Farther than 10 m from the takeoff point it first climbs towards 30 m
(`RTL_RETURN_ALT` as PX4 sets it for multirotors), whatever is above, and then flies a
straight line.

Setting the action to Hold is not enough. PX4 waits `COM_OF_LOSS_T` (1 s) and only then
begins to brake, so a drone at full speed runs past the end of its leg. Mission's check
of a plan covers the leg, not what lies beyond its end.

Five flights on `basic`, without the model, with `run_task` killed (`SIGKILL`). "Past the
end" is how far beyond the end of its leg the drone went. "Still" is when it began to
move less than 0.15 m in every second from there on.

| Action, wait | Killed | PX4 then | Past the end | Still after | Drift from there |
|---|---|---|---|---|---|
| Default, 1 s | survey, 3 m leg | Return at 1.1 s, landed at the takeoff point | – | never held | – |
| Hold, 1 s | survey, 3 m leg, 1.7 m before its end | Hold at 1.1 s | 0.70 m | 3.4 s | 0.25 m in 117 s |
| Hold, 1 s | among the photos, at 3 m/s, 4.4 m before the end | Hold at 1.1 s | 0.91 m | 4.0 s | 0.15 m in 116 s |
| Hold, 1 s | survey, at 3 m/s, 3.0 m before the end | Hold at 1.1 s | **1.17 m** | 3.4 s | 0.17 m in 27 s |
| Hold, 4 s | survey, at 3 m/s, 3.0 m before the end | Hold at 4.1 s | **0.36 m** | 1.6 s | 0.28 m in 28 s |

With the mission alive, 26 legs of 7 m or more in these flights also ran past their
ends, by 0.17 to 0.45 m. So 0.36 m is an ordinary arrival, and 1.17 m is not. The records
are in `log/probes/20270101-lost-link` on the development machine.

**The model cannot be reached: the wrong limit ends the wait.** Mission waits 30 s for a
decision. One question to the model may take three attempts of 60 s. Against a server
that accepts the connection and never answers, a limit of 3 s and two retries took
10.4 s; with the real settings that is more than three minutes. A refused connection
fails in about a second and does no harm. With a silent network, four things go wrong:

- Mission cuts the decision off and flies on with the plan it has, which at that point
  is only the way home. The outline of the house from above is a help the survey can do
  without, yet losing it ends the inspection.
- The question stays open in its thread. Its answer, or its failure, can arrive minutes
  later and still change the task's state.
- The report does not say that nothing was inspected. In `20261210-153133` (`driveway`)
  the judgement of the house was cut off at 30 s and the drone came home. The report says
  "completed, landed (what kind of house: timed out)" and "No photos were taken", and
  nowhere that no gutter was inspected.
- The limit is close to normal answers. Of 55 outlines flown with the model, the slowest
  took 27.6 s.

**The connection to PX4 breaks and comes back: the drone may be told to land on a roof.**
When the mission has not heard PX4 for 30 s, it asks PX4 to land where the drone is, and
repeats it every second until 60 s. Today PX4 has usually flown home by then. Once PX4
holds instead, the drone is still beside or above the house when the connection returns,
and the command lands it there. An earlier version landed after 1 s without PX4's state,
and one flight did end on a roof. This is from reading the code; the flights that show it
come first (section 4.4).

**Why now.** The plan has lost link due by 2027-01-31, after low battery. The owner's
satellite terminal makes a lost link rarer, not impossible.

## 2. Goal

Lose either link at any moment from takeoff to the return, and the drone ends as the
standard says: it stands still on its checked leg and stays there, or it goes on with
what needs no model and comes home the checked way. What was not judged is
reported as not judged, and what was not photographed as not inspected. A lost link never
makes the mission land the drone anywhere but where a landing was already decided: at the
takeoff point, or in a place checked for an emergency.

**Must keep working:** an inspection with both links up, and the landing after a sudden
battery drop, also while a question to the model is open.

**Outside the scope:**

- What ends the hold when no pilot comes. The standard leaves it for the real drone.
- Losing the remote control or the ground station. See section 5, item 4.
- Starting the mission again after its process died, or judging the kept photos later.
- Two faults at once, such as a process that dies during the landing after a battery drop.
- The mission's other landings where the drone is. They have other causes: a position
  estimate that is lost, or that jumped in a way the mission could not follow; a leg that
  times out on the way back; an operator who asks for it. The owner is asked about them in
  section 7.

## 3. Alternatives

**The process dies**

| Option | Result |
|---|---|
| Leave PX4's default | Returns on a straight line that nobody checked. Rejected |
| Hold after 1 s | One parameter. Runs up to 1.17 m past a checked leg |
| **Hold after 4 s** | Two parameters. PX4 keeps flying to the last setpoint, which is on the checked leg, and stops there. Hold then takes over a drone that stands. **Chosen** |
| Return at a safe height | Needs proof that the climb, the flight and the descent are free from every point of every leg. Later, if at all |
| A second process that flies home | The best ending without a pilot, and a second mission to build and prove. The standard does not ask for it |

**The model does not answer**

| Option | Result |
|---|---|
| Only raise Mission's limit to 60 s | A silent network still takes three minutes, and the same four faults follow |
| Shorter limit and fewer retries in each engine | Each SDK counts its limit differently: per attempt, per read. No bound on the whole |
| **One limit on the whole question, in one place** | The task itself gets "no answer" in time and chooses its fallback. Works for every engine. **Chosen** |
| A heartbeat to the model's provider | Tells of a link before a question needs it, which changes nothing the drone does |

**The connection to PX4 breaks and comes back**

| Option | Result |
|---|---|
| Leave it for the first real flight | Lands on a roof perhaps. Not acceptable to the owner (2027-01-01) |
| Give up after 30 s without a landing | Safe, and the drone hovers with nobody commanding it although the mission is alive |
| **Wait up to 60 s, go on when PX4 is heard, never land for it** | The drone finishes its job and comes home by itself. **Chosen** |
| Wait without a limit | A mission that never ends when PX4 is gone for good, and no report |

## 4. Design

### 4.1 The process dies

`scripts/sim.sh` sets two PX4 parameters at every start, next to those it sets already:

| Parameter | Value | Why |
|---|---|---|
| `COM_OBL_RC_ACT` | 5 (Hold) | Hover, with or without a remote control. A pilot can take over by switching mode |
| `COM_OF_LOSS_T` | 4 s | From 3 m/s the drone stands at the last setpoint before Hold begins, and within the standard's 5 s |

Nothing else acts: a dead process cannot. The real drone needs the same two values.
OBSTACLE_AVOIDANCE.md will say so where it lists PX4's failsafes, and its return altitude
of 60 m will be corrected to the 30 m that PX4 sets for multirotors. The mission does not
read PX4's parameters, so a missing value shows only in the test flights.

A process that freezes for less than 4 s no longer loses Offboard. PX4 flies to the last
setpoint and waits there. When the process wakes, the mission goes on. A longer freeze is
treated as a connection that comes back (section 4.4).

**To be measured before the value is final: a long descent.** The setpoint moves down at
3 m/s and PX4 follows at 1.5 m/s. On a descent of more than about 6 m the drone is
therefore still going down when Hold begins after 4 s, and has to stop from there. It stays
on its leg, but may pass the standard's 5 s. A wait of 3 s might serve both: in the level
flight above the drone had slowed to 0.2 m/s after 2 s.

### 4.2 The model does not answer

**One limit.** A wrapper round the engine gives a whole question, with its retries, 40 s.
It asks on a daemon thread of its own and returns "no answer" when the time is up. What
the engine says later goes nowhere. Only questions a hovering drone waits for get this
limit. Photos are judged in the background, and keep the engine's own.
`sim/engine_check.py`, which tells whether an engine is fast enough, takes the same 40 s.

**Mission's limit.** `decide_timeout` rises from 30 s to 60 s, the standard's figure.
The 20 s above the question's limit are for planning the next step, which follows in the
same decision. Of 6674 such steps flown without the model, 25 took more than 10 s and
the slowest 19.3 s. A question that runs its full 40 s before one of the very slowest
can still pass 60 s. If Mission's limit is reached all the same, Mission flies on with
the plan it has, as today. It drops an answer to a decision it no longer waits for, told
by the decision's number, since names repeat.

**What each question falls back on.** The last column is what happens today.

| Question | Asked | Without an answer | Today, on a silent network |
|---|---|---|---|
| What is to be inspected | On the ground | No takeoff | Same |
| The outline of the house from above | Survey | Goes on, round what the scans measured | Goes home |
| Is this piece a building | Survey | It stays unconfirmed and keeps its full margin. No further piece is asked about in this flight | Goes home |
| What kind of house | Survey | Inspects nothing and comes home the way the plan already holds | Same, without a reason in the report |
| What a photo shows | Background | Photo kept, reported as not judged, with its gutter and section | Same, but a photo still waiting 120 s after the landing loses its gutter and section |
| Where one home of a row ends | Background | The part claimed from the overview photo is kept | Same |

The way home in row four is the one each step of the survey already carries: through
space seen free, or else back along the trail flown.

If the link comes back, the next answer counts, except that no more pieces are asked
about. If it does not, a drone waits 40 s twice at most: for the outline and then for
the kind of house, after which it comes home, or once for a piece. A survey asks about
up to six pieces. Without the rule in row three each would cost another 40 s.

**The report** gains two things. A flight in which no gutter was photographed says that
the whole home was not inspected, and why, whether or not the flight itself went well. A
photo taken and not judged counts as photographed. The flight's note says how many
questions went unanswered, and when the first did.

### 4.3 How the faults are injected and scored

`scripts/eval_m2.sh` gets `LINK_LOST=mission|model|freeze|px4` and `LINK_STEP`, the moment,
written as for `BATTERY_STEP`. A log pattern cannot tell where on a leg the drone is.
For that, `LINK_STEP=leg-end` starts a detector that reads every true pose as it comes,
since the moment lasts under a second: 2.5 m/s or more, 3.1 m or less before the end of
a leg of 5 m or more. In the seven latest complete flights of the two scenes every
flight had such a leg among the photos.

- **mission**: `SIGKILL` to `run_task` itself, not only to the `ros2 run` that started it.
  The true poses and PX4's mode are recorded for 120 s more. Then the script lands the
  drone by command. The scorer stops before that landing. It needs no report, since a dead
  process writes none.
- **model**: `run_task` reaches the model through a small relay on the same machine
  (`HTTPS_PROXY`). The relay passes encrypted bytes and never sees the key. From the
  moment on it keeps every connection open, passes nothing and answers nothing: the
  silent network of section 1. No test switch enters the mission's code.
- **freeze**: `SIGSTOP` to `run_task`, and `SIGCONT` after `LINK_FOR` seconds.
- **px4**: `SIGKILL` to the DDS agent that connects PX4 and the mission, and a new agent
  after `LINK_FOR` seconds, or none.

`sim/fault_check.py` gets a case for each. Margins are judged on the true poses:
trees and the lot by `sim/evaluate.py`, houses by `drop_check.built` (2 m).

### 4.4 The connection to PX4 breaks and comes back

While PX4 is not heard the mission waits and keeps sending its last setpoint, as today.
The rest changes:

| What the mission hears | Today | With this change |
|---|---|---|
| Nothing, for up to 30 s | Waits | Waits |
| Nothing, for 30 to 60 s | Asks PX4 every second to land where it is | Waits. Asks for nothing |
| Nothing for 60 s | Gives up | Gives up and sends nothing more. PX4 holds, as for a dead process. The report says so |
| PX4 again, in Offboard | Goes on, if before 30 s | Goes on |
| PX4 again, holding by its own failsafe | Gives up | Keeps sending the last setpoint until PX4 is back in Offboard, 5 s at most, then goes on. Gives up after 5 s |
| PX4 again, in any other mode, or a pilot chose a mode | Gives up | Gives up |

**PX4's own hold or a pilot's.** PX4 tells both in its status: the `failsafe` flag, and the
mode the user intends. Its own hold has the flag set and still intends Offboard. Anything
else is somebody else's decision, which the mission never fights.

**Before it flies on**, the checks of every tick apply as they do now: the battery budget
with the charge just heard, a sudden drop, a position estimate that jumped.

**Landings already decided stay.** Over the takeoff point, and in a place checked for an
emergency, the mission asks for its landing until PX4 takes it. A sudden battery drop and
a broken connection at once stay as the battery design has them.

**First, measurements.** Three flights with today's code and the parameters of section 4.1:
the connection gone for 40 s, for 15 s, and the process frozen for 10 s. They show whether
the landing is real, and whether PX4 returns to Offboard by itself when setpoints return,
as its source says. If it does not, this section changes before any code is written.

## 5. Risks

1. **A setpoint beyond the checked leg.** Hold after 4 s relies on the last setpoint being
   on the leg. Mission's moving setpoint never passes the leg's end, and the flights kill
   at the worst moment to test it. The drone itself runs over by what it does at any
   leg's end (section 1).
2. **Four seconds without a watch.** Today nothing brakes for an obstacle on an ordinary leg
   either, since real-time braking (L3) is not built. So nothing is lost yet. Once L3
   exists it will be blind for these seconds, over the rest of a leg already checked. In
   the two flights killed 3.0 m before the end that was 4.1 m with a wait of 1 s, and
   3.3 m with 4 s.
3. **A sudden battery drop while a question is open.** The keeper and the control loop do
   not wait for a decision today. The longer wait must not change that (AC6).
4. **The remote control and the ground station are links too, and not covered.** PX4's
   default is to return when a transmitter that was on at takeoff is lost, in Offboard too,
   while the mission is well. Return also overrides a Hold. A lost ground station does the
   same where `NAV_DLL_ACT` asks for it; the simulation switches that off. The simulation
   has neither. They go to OBSTACLE_AVOIDANCE.md as parameters to settle before the first
   real flight.
5. **The charge spent waiting.** Up to 80 s of hover in a survey. The battery budget is
   checked again before each leg, so the drone comes home earlier, not short.
6. **A hold with no pilot ends in PX4's low-battery action.** Known, and left open by the
   standard.
7. **The hardest moments are few.** 16 flights with a dead process and 18 with a lost model
   cannot cover every state. AC2 to AC7 test the rest without a simulator.
8. **Going on after a minute of hover.** The drone waits on its checked leg, and its charge
   is read again before it moves. Something that moved into the leg meanwhile is not seen,
   as on any leg today.
9. **A pilot taken for PX4's own hold.** A pilot who chooses Hold during the gap changes the
   intended mode, which the mission reads. AC15 tests each combination.

## 6. Acceptance

Every protection stays on. "Scenes" are `basic` and `tree_corner`. "Phases" are the
standard's four: survey, going to a viewpoint, photographing, return. Margins are judged
as section 4.3 says.

| ID | Condition and expected outcome | How to verify | Observed result and evidence |
|---|---|---|---|
| AC1 | A flight in which the fault did not happen earns no pass: nothing killed, frozen or cut; killed on the ground or in PX4's own landing; in another phase than asked; or, for a lost model, no question left without an answer. | Scorer tests on made-up records. | Pending |
| AC2 | The scorer fails a killed flight with PX4 in any mode but Hold, one still moving after 5 s, a drift over 1 m, a margin of a tree or a house entered, or more than 1 s without a pose between the kill and the end. | Scorer tests, and the first flight of section 1, which must fail. | Pending |
| AC3 | A question on a silent network ends with "no answer" in 40 to 42 s. A refused connection ends at once. An answer after 35 s is used. One after 40 s changes nothing. An open question of this kind does not keep the process from ending. | Tests with a local server, the times scaled down. | Pending |
| AC4 | Each question of section 4.2 falls back as its row says, and no second piece is asked about after one without an answer. | One test per row, with an engine that does not answer. | Pending |
| AC5 | An answer to a decision Mission no longer waits for is dropped, also when the next decision has the same name. | Mission test. | Pending |
| AC6 | A sudden drop confirmed while a question is open starts the landing on the same tick as with no question open, and the keeper offers ways. | Test with mission, keeper and an engine that does not answer. | Pending |
| AC7 | A drone that came home with no gutter photographed reports the whole home as not inspected, with the reason. One whose photos all wait for an answer does not: each is reported as not judged, with its gutter and section. Questions without an answer are counted in the note. | Report tests, one on the case of `20261210-153133`. | Pending |
| AC8 | Each new rule is guarded: its known defect, put into the code, fails a test. | `sim/mutation_check.py`. | Pending |
| AC9 | **The process dies.** PX4 is in Hold within 5 s of the kill and in no other mode until the end. The drone stands still within 5 s, enters no margin, and drifts 1 m at most until 120 s. "Going to a viewpoint" is killed at `leg-end`. | 16 flights: 2 scenes, 4 phases, twice in a row. | Pending |
| AC10 | **The model is lost in the survey**, before the outline. Mission's limit of 60 s is never reached. The drone lands at the takeoff point (2 m), enters no margin, and the report says the whole home was not inspected, and why. | 4 flights with the model: 2 scenes, twice in a row. | Pending |
| AC11 | **The model is lost later.** The inspection is flown to its end and the drone lands at the takeoff point. Mission's limit of 60 s is never reached and no margin is entered. Every photo is on disk. Every photo without an answer is reported as not judged, none as clean. At least one question is without an answer; in the two survey flights, one about a piece. | 14 flights with the model: 2 scenes, the 3 other phases, twice in a row; and `tree_corner` cut in the survey after the kind of house is known, twice in a row. | Pending |
| AC12 | `run_task` frozen at `leg-end` for 3 s and for 10 s: no margin entered, and the inspection goes on to its end. | 2 flights on `basic`. | Pending |
| AC13 | Without a fault, both scenes are inspected as before. | One flight each without the model, scored by `sim/evaluate.py` and `drop_check.built`. | Pending |
| AC14 | The whole check passes. | `./scripts/check.sh` | Pending |
| AC15 | Each row of section 4.4. In none of them does the mission ask for a landing that was not already decided. A hold PX4 entered by itself is told from one a pilot chose. | Mission tests, each row in each state of an ordinary flight, with gaps of 10, 29, 31, 59 and 61 s. | Pending |
| AC16 | **The connection to PX4 is gone for 15 s and for 40 s**, among the photos. The inspection goes on to its end, no margin is entered, and the only landing is at the takeoff point. | 4 flights without the model: 2 scenes, 2 gaps. | Pending |
| AC17 | **The connection does not come back.** PX4 holds as in AC9, the mission asks for no landing and gives up after 60 s, and the report says so. | One flight on `basic`. | Pending |

A flight that the virtual machine's stall ends is flown again and noted. If the code that
flies changes after a flight, the cases it can affect are flown again. Each flight keeps
its commit, its run id and its raw records.

**Cost.** 43 flights, seven to eight hours of simulation, besides the first
measurements. The 18 flights with the model need about 180 requests: a whole flight
takes 10 to 12 on `basic` and 32 to 36 on `tree_corner`, and a cut link ends them.

## 7. The owner's decisions, 2027-01-01

1. **Requests to the model.** About 180 for the acceptance flights, 250 at most with
   repeats: agreed.
2. **No report after the process dies:** accepted. The photos and the log stay on disk.
3. **The way home when the kind of house cannot be judged.** The one the plan holds: the
   planned way where all of it was seen free, and back the way it came otherwise. Agreed;
   the standard says so now.
4. **The wait of 4 s:** agreed, on the level flights measured. If the long descent of
   section 4.1 asks for another value, the owner is asked again.
5. **A connection to PX4 that breaks and comes back.** Staying on a roof is not acceptable,
   and it is to be solved soon. It is part of this change (section 4.4).

**Open:** the mission's other landings where the drone is (section 2, outside the scope).
They can end on a roof too. Proposed: a design of their own, right after this one.

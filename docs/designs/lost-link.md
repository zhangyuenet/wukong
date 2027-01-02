# Holding or coming home when the link is lost

**M4 simulation. Proposed on 2027-01-01; not reviewed, not accepted, no code written.**
The standard it meets is the owner's of 2026-12-20, in
[OBSTACLE_AVOIDANCE.md](../OBSTACLE_AVOIDANCE.md), "Injected faults and wind: what
passes", "Lost link". Section 7 lists what the owner is asked to decide.

## 1. Problem

Two links can be lost in flight: the one between PX4 and the mission's process, and the
one between the mission and the AI model. Neither ends today as the standard asks.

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

**Why now.** The plan has lost link due by 2027-01-31, after low battery. The owner's
satellite terminal makes a lost link rarer, not impossible.

## 2. Goal

Lose either link at any moment from takeoff to the return, and the drone ends as the
standard says: it stands still on its checked leg and stays there, or it goes on with
what needs no model and comes home the checked way. What was not judged is
reported as not judged, and what was not photographed as not inspected.

**Must keep working:** an inspection with both links up, and the landing after a sudden
battery drop, also while a question to the model is open.

**Outside the scope:**

- What ends the hold when no pilot comes. The standard leaves it for the real drone.
- Losing the remote control or the ground station. See section 5, item 4.
- A broken connection between PX4 and a mission that lives on, such as a dead DDS agent.
  PX4 does the same as for a dead process. What the mission does then is not changed or
  tested here (section 5, item 8).
- Starting the mission again after its process died, or judging the kept photos later.
- Two faults at once, such as a process that dies during the landing after a battery drop.
- A mission process that freezes for longer than 4 s and wakes again. PX4 goes back to
  Offboard by itself when setpoints return. The mission then flies on, or finds PX4 out
  of Offboard and gives up, as it may today. PX4 holds in between where it used to return.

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
setpoint and waits there. When the process wakes, the mission goes on.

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

`scripts/eval_m2.sh` gets `LINK_LOST=mission|model|freeze` and `LINK_STEP`, the moment,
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
- **freeze**: `SIGSTOP` to `run_task`, and `SIGCONT` 3 s later.

`sim/fault_check.py` gets a case for each. Margins are judged on the true poses:
trees and the lot by `sim/evaluate.py`, houses by `drop_check.built` (2 m).

## 5. Risks

1. **A setpoint beyond the checked leg.** Hold after 4 s relies on the last setpoint being
   on the leg. Mission's moving setpoint never passes the leg's end, and the flights kill
   at the worst moment to test it. The drone itself runs over by what it does at any
   leg's end (section 1).
2. **Four seconds without a watch.** While PX4 flies to the last setpoint nobody looks for
   obstacles. That is at most the leg already checked, about 3 m of it at full speed.
   In the two flights killed 3.0 m before the end it covered 4.1 m unwatched with a wait
   of 1 s, and 3.3 m with 4 s.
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
8. **A connection to PX4 that breaks and comes back.** After 30 s without PX4's state the
   mission starts asking PX4 to land where the drone is, once a second, until it has heard
   nothing for 60 s. Today PX4 has flown home by then. With this change it still hovers
   beside the house, and if the connection returns in that time, the command lands it
   there, on a roof perhaps. This is from reading the code, not from a flight. It must be
   settled before the first real flight.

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
| AC12 | `run_task` frozen for 3 s at `leg-end`: no margin entered, and the inspection goes on to its end. | One flight on `basic`. | Pending |
| AC13 | Without a fault, both scenes are inspected as before. | One flight each without the model, scored by `sim/evaluate.py` and `drop_check.built`. | Pending |
| AC14 | The whole check passes. | `./scripts/check.sh` | Pending |

A flight that the virtual machine's stall ends is flown again and noted. If the code that
flies changes after a flight, the cases it can affect are flown again. Each flight keeps
its commit, its run id and its raw records.

**Cost.** 37 flights, six to seven hours of simulation. The 18 flights with the model need
about 180 requests: a whole flight takes 10 to 12 on `basic` and 32 to 36 on
`tree_corner`, and a cut link ends them.

## 7. Questions for the owner

1. **Requests to the model.** May the acceptance flights use about 180, and 250 at most
   with repeats? Without them the flights would need a stand-in for the provider's
   server, more code to write and a less real test.
2. **No report after the process dies.** The standard asks for a report in every case. A
   dead process writes none. Its photos and log stay on disk. Is that accepted for this
   case?
3. **The way home without an answer.** When the kind of house cannot be judged, the drone
   comes home. The standard says "back the way it came". The way home the plan holds is the
   planned one where all of it was seen free, and the trail flown otherwise, as on any
   flight that ends its survey early. Is that accepted? After an unanswered outline, or an
   unanswered question about a piece, the survey goes on.
4. **The wait of 4 s.** It keeps the drone on its checked leg, give or take the 0.4 m of any
   arrival, and a mission that freezes for up to 4 s goes on. The cost: for those 4 s nobody
   looks for obstacles, over 3.3 m in the flight measured. With 1 s it was 4.1 m, because the
   drone braked later. Is that agreed?
5. **A connection that breaks and comes back** (section 5, item 8). Leave it for the
   preparation of the first real flight, as proposed, or settle it in this change?

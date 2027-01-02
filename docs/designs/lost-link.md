# Holding or coming home when the link is lost

**M4 simulation. Proposed on 2027-01-01, reviewed four times and revised the same day; no code
written.** The owner answered its first questions (section 7), and one answer added a fault
to the scope: the connection to PX4 that breaks and comes back. Four reviews followed. After
the first, PX4 holds after 3 s instead of 4 (section 4.1). After the second, the mission
sends nothing over a gap and flies on only after its checks, and a frozen process follows
the same rule (section 4.4). After the third, that silence is kept where the messages go out,
and the checks go on until PX4 is back in Offboard. After the fourth, the mission must be able
to tell why PX4 holds, and no message it relies on may be old. Open: the owner's decisions a
to e in section 7, and then the go-ahead to write code.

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

Six flights on `basic`, without the model, with `run_task` killed (`SIGKILL`). "Past the
end" is how far beyond the end of its leg the drone went. **Standing still** means: from
then on, in every window of 1 s, any two true positions are less than 0.25 m apart, in
three dimensions. In 55 ordinary hovers with the mission alive they were 0.19 m apart at
most.

| Action, wait | Killed | PX4 then | Past the end | Still after | Drift from there |
|---|---|---|---|---|---|
| Default, 1 s | survey, 3 m leg | Return at 1.1 s, landed at the takeoff point | – | never held | – |
| Hold, 1 s | survey, 3 m leg, 1.7 m before its end | Hold at 1.1 s | 0.70 m | 1.5 s | 0.61 m in 118 s |
| Hold, 1 s | among the photos, at 3 m/s, 4.4 m before the end | Hold at 1.1 s | 0.91 m | 3.6 s | 0.27 m in 116 s |
| Hold, 1 s | survey, at 3 m/s, 3.0 m before the end | Hold at 1.1 s | **1.17 m** | 3.0 s | 0.31 m in 27 s |
| Hold, 4 s | survey, at 3 m/s, 3.0 m before the end | Hold at 4.1 s | **0.36 m** | 1.5 s | 0.24 m in 29 s |
| Hold, 4 s (the review's flight) | survey, on a long descent at 1.5 m/s | Hold at 4 s | stopped on its leg, 6.8 m lower | **4.5 s** | 0.27 m in 6 s |

With the mission alive, 26 legs of 7 m or more in these flights also ran past their
ends, by 0.17 to 0.45 m. So 0.36 m is an ordinary arrival, and 1.17 m is not.

Waiting longer is no cure either, as the last row shows. Mission's setpoint moves down at
3 m/s and PX4 follows at 1.5 m/s, so on a long descent the setpoint is far ahead. The drone
still has way to go when Hold begins, and brakes only then. The standard allows 5 s. The
first review counted 5.25 s, with the definition of this document's first version: less than
0.15 m between two positions 1 s apart.

The records are on the development machine, in `log/probes/20270101-lost-link` and, for
the last row, `log/reviews/lost-link-0675dca`.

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
and a request that gets through lands it there. An earlier version landed after 1 s without
PX4's state, and one flight did end on a roof.

In the one flight measured, with the connection gone for 40 s, none of the 16 requests took
effect before the mission heard PX4, saw it in Hold, and gave up. Nothing but that order
prevented the landing. What followed is no good ending either: the drone hovers, with a
mission that is alive and no longer commands it. A process that freezes and wakes can land
the drone in the same way, by counting the freeze against its leg (section 4.4).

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
  times out on the way back, unless a gap made it time out (section 4.4); an operator who
  asks for it. The owner is asked about them in section 7.

## 3. Alternatives

**The process dies**

| Option | Result |
|---|---|
| Leave PX4's default | Returns on a straight line that nobody checked. Rejected |
| Hold after 1 s | One parameter. Runs up to 1.17 m past a checked leg |
| Hold after 4 s | Ordinary arrivals at a leg's end, but 4.5 s to stand still on a long descent. Leaves half a second of the standard's five, or none by the stricter count |
| **Hold after 3 s** | Two parameters. PX4 keeps flying to the last setpoint, which is on the checked leg. On every other kind of leg the drone has arrived when Hold begins. On a long descent it brakes then, and stands after 3.6 s at the latest, still on its leg. **Chosen** |
| Hold after 2 s | The long descent stands after 2.5 s. But near a leg's end the drone is still arriving when Hold begins (0.4 m/s on a climb), and only half the time is left to a process that stalls and wakes |
| Hold after 4 s, and a setpoint that moves down no faster than PX4 follows | Stands after 1.5 s. Changes how every descent is flown, in flights without a fault too, to save what 3 s saves well enough |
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
| Keep sending the last setpoint, go on when PX4 is heard | PX4 may take the old setpoint up again before anything is checked. On a long descent that setpoint is metres below the drone |
| **Send nothing, check, hold where the drone is, then go on; never land for it** | The drone finishes its job and comes home by itself, and moves only after the checks. Serves a frozen process too. **Chosen** |
| Wait without a limit | A mission that never ends when PX4 is gone for good, and no report |

## 4. Design

### 4.1 The process dies

`scripts/sim.sh` sets two PX4 parameters at every start, next to those it sets already:

| Parameter | Value | Why |
|---|---|---|
| `COM_OBL_RC_ACT` | 5 (Hold) | Hover, with or without a remote control. A pilot can take over by switching mode |
| `COM_OF_LOSS_T` | 3 s | The drone arrives at the last setpoint before Hold begins, or on a long descent brakes then, and stands within the standard's 5 s |

**What 3 s gives on each kind of leg.** One simulation per row, `fly_mission` killed at the
moment named, its true pose watched for 12 s:

| Leg | Killed | At | Speed when Hold begins | Still after | Flown after the kill | Most off the leg |
|---|---|---|---|---|---|---|
| Level | midway | 3.0 m/s | 0.1 m/s | 1.8 s | 4.7 m | 0.18 m |
| Level | 3 m before the end | 2.9 m/s | 0.2 m/s | 1.5 s | 3.4 m | 0.43 m |
| Climb | midway | 3.0 m/s | 0.2 m/s | 2.2 s | 3.2 m | 0.04 m |
| Climb | 3 m before the end | 3.0 m/s | 0.2 m/s | 2.1 s | 2.9 m | 0.06 m |
| Descent | midway, twice | 1.5 m/s | **1.5 m/s** | **3.4 and 3.6 s** | 5.2 and 5.4 m | 0.11 m |
| Descent | 3 m before the end | 1.5 m/s | 0.2 m/s | 2.5 s | 2.9 m | 0.06 m |
| 18° down | midway | 2.9 m/s | 0.1 m/s | 1.7 s | 3.7 m | 0.31 m |
| 18° down | 3 m before the end | 2.9 m/s | 0.1 m/s | 1.5 s | 3.3 m | 0.39 m |
| 18° up | midway | 3.0 m/s | 0.2 m/s | 1.7 s | 3.8 m | 0.29 m |
| 18° up | 3 m before the end | 3.1 m/s | 0.1 m/s | 1.5 s | 3.2 m | 0.46 m |
| 40° up | midway | 3.0 m/s | 0.2 m/s | 1.9 s | 3.4 m | 0.53 m |
| 40° up | 3 m before the end | 2.9 m/s | 0.2 m/s | 1.7 s | 3.1 m | 0.46 m |

18° stands for the gentle slopes of a mission, which are 20° at most
(`explore.MAX_SLOPE_DEG`). Level, vertical and gently sloped legs are 99% of the 40,000
legs in the kept logs. A 40° descent was measured too. There the drone was 2.5 m off its
leg before the kill, since PX4 cannot descend as fast as the setpoint moves. That is a
limit of ordinary flight and not of this design. In the 424 flights kept since 2026-12-05
no leg over 1.5 m long descends at between 20° and 70°.

By the first version's definition the long descents stand after 4.0 and 4.2 s, and one level
leg after 6.0 s: it stood after 1.8 s, and moved back 0.35 m in Hold at up to 0.20 m/s. So
0.15 m measures how a drone hovers, not when it stopped. A slow creep is caught by the
standard's 1 m of drift in 120 s, which stays.

Nothing else acts: a dead process cannot. OBSTACLE_AVOIDANCE.md will list both parameters
with PX4's failsafes, and its return altitude of 60 m will be corrected to the 30 m that
PX4 sets for multirotors. The mission does not read PX4's parameters. The test script reads
them back before it flies (section 4.3).

**The real drone** needs Hold too. The 3 s are for the simulated drone and its speeds; they
are measured again on the real one before it flies near a house.

A process that freezes and wakes is treated as a connection that comes back (section 4.4).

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
the plan it has, as today.

**A decision given up changes nothing any more.** Mission gives a decision up when its
limit is reached or an emergency begins. The decision's thread runs on. Today it can still
change what the keeper and the report read, since the task changes its own state before it
hands the answer to Mission. From now on:

- Mission numbers its decisions, since names repeat. It takes an answer only if it still
  waits for that number. Checking and taking are one step.
- Only a taken answer is published: the limits the keeper reads, and what the report reads
  (the kind of house, why nothing was inspected, the photos planned, the sections set
  aside). Until then the decision works on a copy.
- The thread of a decision given up ends at its next check. The checks exist for a sudden
  drop (`_still_wanted`). Mission's limit uses them too, and each answer of the model is
  followed by one.
- Two things are not taken back: the map, since what a camera saw is true whatever became
  of the decision, and the files that record the model's answers.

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

**Photos.** They are judged in the background by two threads, each asking one question at a
time. On a silent network one question holds its thread for three minutes, so most photos
are never asked about. Today such a photo loses its gutter and section in the report, and
the process cannot end before the open questions do. From now on:

- When a photo is taken, and before it is queued, its time, pose, file, size, gutter and
  section are recorded. From these the part of the section that it shows is worked out at
  once. That is geometry and needs no model. Today it is worked out in the judging thread,
  so a photo that is never asked about has no such record.
- After the landing the mission waits 120 s at most for the answers, as today. It then
  writes the report and ends within 5 s, whatever is still open. Both threads are daemons.
- The report tells two cases apart: "not judged: no answer" and "not judged: never asked".

**The report** also gains two things. A flight in which no gutter was photographed says
that the whole home was not inspected, and why, whether or not the flight itself went
well. A photo taken and not judged counts as photographed. The flight's note says how many
questions had no answer, how many photos were never asked about, and when the first
question failed.

### 4.3 How the faults are injected and scored

`scripts/eval_m2.sh` gets `LINK_LOST=mission|model|freeze|px4` and `LINK_STEP`, the moment,
written as for `BATTERY_STEP`. A log pattern cannot tell where on a leg the drone is.
For that, two moments have a detector that reads every true pose as it comes:

- `LINK_STEP=leg-end`: 2.5 m/s or more, 3.1 m or less before the end of a leg of 5 m or
  more. In the seven latest complete flights of the two scenes every flight had such a leg
  among the photos.
- `LINK_STEP=descent`: 1.4 m/s or more downward, 5 m or more already descended and 8 m or
  more still to go. By then the setpoint is as far ahead as it matters. Every complete
  flight kept of the two scenes has such a descent in the survey, from the photo from
  above at 30 m down to about 3 m.

- **mission**: `SIGKILL` to `run_task` itself, not only to the `ros2 run` that started it.
  The true poses and PX4's mode are recorded for 120 s more. Then the script lands the
  drone by command. The scorer stops before that landing. A dead process writes no report,
  so the scorer writes what is known in its place (`fault.txt`): when, where and in which
  phase it was killed, how the drone stopped, and which photos are on disk.
- **model**: `run_task` reaches the model through a small relay on the same machine
  (`HTTPS_PROXY`). The relay passes encrypted bytes and never sees the key. From the
  moment on it keeps every connection open, passes nothing and answers nothing: the
  silent network of section 1. No test switch enters the mission's code.
- **freeze**: `SIGSTOP` to `run_task`, and `SIGCONT` after `LINK_FOR` seconds.
- **px4**: `SIGKILL` to the DDS agent that connects PX4 and the mission, and a new agent
  after `LINK_FOR` seconds, or none.

The script reads both PX4 parameters back before the takeoff, keeps them with the run, and
does not fly if they are not the ones asked for.

`sim/fault_check.py` gets a case for each fault. By the true poses it measures:

- **Margins.** Trees and the lot by `sim/evaluate.py`, houses by `drop_check.built` (2 m).
- **The checked leg.** After a kill the drone is never more than 0.8 m from the leg it was
  flying, from one end to the other. In 178 legs of three ordinary flights the largest
  such distance was 0.69 m. This check is a function of its own and gives the distance. On
  the tracks of the two flights of section 1 that ran past the end it must give 0.91 and
  1.17 m. Judged as whole flights, these two would fail for other reasons too.
- **The inspection**, for a lost model. What had to be photographed is told by the scene's
  truth, and what was photographed by the true pose of each photo, as `sim/plain_check.py`
  does for a flight without the model. A photo that is not on disk, does not open as a
  picture, or has no time, pose or crop on record shows nothing. Only the judgement of a
  photo without an answer is excused, and each is listed. What was judged before the cut is
  held to the truth, as in any flight.
- **The order after a gap**, of any length from 1 s. The flight's trace (`flight_trace.py`)
  gets a record for each of these: a gap begins, and why; a message goes out to PX4, written
  by the link as it sends it, with its place and its stamp; a step's messages are dropped for
  their age; the checks, with each value, the age of each message and where the drone is;
  PX4 is back in Offboard, with the time of that status; the plan goes on. The scorer wants
  this order:
  1. The gap begins. Nothing goes out to PX4 until step 4 below.
  2. All four messages are in, each newer than the gap and none too old.
  3. The checks pass.
  4. The first setpoint that goes out is the place recorded with the checks, to within 1 cm.
     So are all others until the plan goes on.
  5. A status received after that first setpoint says Offboard.
  6. Only then does the plan go on.

  After a gap of 10 s or more the true poses must agree: once it stands still, the drone
  keeps standing still (section 1) and drifts 1 m at most, until the checks have passed.

### 4.4 The connection to PX4 breaks and comes back, or the process freezes

One rule serves both: **over a gap the mission plays dead.** It sends nothing until it has
checked, on new messages, that the drone is still its own to fly. To PX4 a gap is then the
dead process of section 4.1, whose stop is measured on each kind of leg.

**What begins a gap.** Any one of these:

- PX4 has not been heard for 1 s.
- The control loop has not run for 1 s: the process was frozen.
- PX4 says that it holds by its own failsafe: Hold, with `failsafe` set and Offboard still
  the intended mode. This counts at once. PX4 has then missed the mission's setpoints for
  3 s, even if the mission heard PX4 all along. The status that says so then counts as the
  first message of step 2. Any other mode than Offboard ends the mission at once, as today.

Its time runs from the last step that heard PX4 in Offboard, in all three cases. Under 1 s
the first two change nothing. Longer waits for PX4 are rare: 10, in 7 of 649 kept flights.

| Step | What the mission does | At most |
|---|---|---|
| 1. Silence | Sends PX4 nothing: no heartbeat, no setpoint, no command. PX4 flies to the last setpoint it has, and holds after 3 s | 60 s from the start of the gap to the first message |
| 2. New messages | Still silent. Waits for PX4's status, its failsafe flags, the position and the charge, each received 1 s or more after the first message, and none too old (below). What comes sooner may have waited in a queue. What was known before the gap does not count | 10 s from the first message to the end of step 4 |
| 3. Checks | Still silent. Makes the checks below on these messages | |
| 4. Takes up again | Sends heartbeats with one setpoint: the place where the drone was at step 3, never the old one. PX4 returns to Offboard by itself; the mission does not ask for the mode. **Every step makes the checks again**, on the latest messages | |
| 5. Goes on | Once a status received after the first of these setpoints says Offboard. First what every step checks: a sudden drop, the battery budget. Then it flies home, or on with the plan from where it is | |

If PX4 is not heard for 1 s, or the loop stops for 1 s, during steps 2 to 4, step 1 begins
again. The start of the gap stays: the 60 s run on, and the next first message must come
within them. It then opens 10 s of its own. So no gap lasts longer than 70 s.

**How old a message may be.** At step 3 and at every step of 4, counted on the companion's
clock from the message's arrival. PX4's own stamps do not serve: in a slowed simulation they
jump by seconds.

| Message | PX4 sends it | At most this old |
|---|---|---|
| Position | 50 times a second | 0.5 s, as today |
| Status | At each change, and every 0.5 s | 1 s |
| Failsafe flags | At each change, and every 0.5 s | 1 s |
| Charge | Once a second | 5 s, as today; it falls slowly |

With one of them too old the mission is silent at that same step and waits for a new one,
as in step 2. The 10 s run on. So no setpoint goes out on evidence older than this.

**The checks.** All must hold, at step 3 and at every step of 4:

- The drone is armed and its position is valid. No reset of the position estimate was missed
  in the gap. The drone is within 1 m of the leg it was flying.
- The mode the user intends is Offboard. Any other is a pilot's choice.
- `failsafe_and_user_took_over` is clear.
- PX4 is in Offboard, or holds by its own failsafe as above, for want of the mission's
  setpoints and for nothing else. How that is told comes next.

**Why PX4 holds.** The status says that a failsafe acts, and not which. PX4 lists its causes
in `/fmu/out/failsafe_flags`, a topic the mission does not read today. Three rules:

1. *Nothing seen is forgotten.* From the last step that heard PX4 in Offboard on, every
   status and every flags message is judged as it comes, the queued ones too. One that shows
   a pilot, a disarm, another mode or another cause ends the mission, whatever later ones
   say. Another cause is any flag but `offboard_control_signal_lost` and those on a fixed
   list. In the simulation the list is `manual_control_signal_lost`, `gcs_connection_lost`
   and `auto_mission_missing`, which are always set there. The real drone gets its own.
   `battery_warning` is a level and not a flag: one higher than in the last message before
   the gap is another cause.
2. *The loss must be older than the mission's own silence.* Silence makes PX4 hold 3 s after
   the last heartbeat, and no sooner. If PX4 first says Hold before that, something else did
   it: a link that already failed, or another failsafe. Then a message that arrives no later than
   2.5 s after the last heartbeat must have `offboard_control_signal_lost` set. Set later, it
   may come from the silence itself and proves nothing. Without it the cause is not known,
   and the mission gives up.
3. *PX4 settles it.* Once the flags say in step 4 that PX4 hears the mission again,
   `offboard_control_signal_lost` being clear, PX4 must be in Offboard within 1 s. If it
   still holds, something else holds it, and the mission gives up.

The third rule is for a gap in which PX4 or the loop was silent for 3 s or more. The gap
then explains the Hold, but another cause may have come and gone unseen. Some of PX4's holds
outlast their cause. The one for high wind, where it is switched on, lasts until the mode is
changed, while its flag clears with the gust. (The geofence's flag stays set as long as its
hold does, so the first rule sees it.) In that case the mission sends the drone's own place
for about 1 s, and then gives up.

**Otherwise it gives up, at that step.** A limit reached or a check failed ends the mission:
it sends nothing more, from the same step on, and asks for no landing. PX4 keeps doing what
it does.

How soon a pilot is noticed in step 4 hangs on the link, which may drop messages. Waits of
2.3 s between two statuses have been seen in the simulation. That is why a status may be 1 s
old at most: if the one that tells of the pilot is lost, the mission is silent after 1 s all
the same. This matters. PX4's position controller takes a setpoint from outside in any mode:
3 s of setpoints 6 m below a drone in Hold, without a heartbeat, pulled it down by 0.17 m.
They would disturb a pilot in the same way.

The report gives PX4's last message, with its time, and apart from that what PX4 should do
by its parameters: hold. It does not say that the drone holds, since the mission cannot
know. In the simulation the scorer tells, from the true poses.

**The silence is kept where the messages go out.** A step of the loop reads PX4's state,
works out what to send, and sends it. The process can freeze in between. Today the old target
then goes out with a new stamp, and PX4 takes the heartbeat for a live one. From now on:

- What a step works out carries the time at which that step read PX4's state. Just before
  each message goes out that time is compared with the clock. If it is 1 s old or more,
  nothing more of that step goes to PX4: no heartbeat, no setpoint, no command. The next
  step then finds the gap. What the step asked of a camera or the model is still done.
- No command is lost for good by this. In flight the mission repeats each until it takes
  effect. Only the disarm that cancels a takeoff is sent once; without it PX4 disarms by
  itself after 10 s on the ground (`COM_DISARM_PRFLT`).
- Heartbeat and setpoint are stamped with that same time, never with the time of sending.
  PX4 drops a heartbeat whose stamp is 3 s old. So a freeze after the comparison does not
  bring an old target to life either.
- A command has no such stamp check in PX4. In flight the mission sends two kinds: the
  gimbal's, which move no drone, and the landing, only once it is decided.

**The clocks.** Two, kept apart as today. The mission's clock leaves the whole gap out, to
step 5, so no leg, photo, decision or wait times out for it. The battery's clock is the real
one: the drain and a sudden drop are judged on the time that really passed. A question to the
model keeps its own 40 s, and may come out of a freeze without an answer.

Today a freeze goes unnoticed by the mission's clock. If PX4's state is there at the first
step after it, all of it counts against the leg. On the way back that leg then times out, and
the mission lands the drone where it is: the review saw this after 40 s and after 61 s. A
loop that stopped by itself for 13.7 s has been seen in Gazebo.

**When it applies.** While the mission flies its plan or holds for the pilot. A landing that
was already decided goes on as today: at the takeoff point, in a place checked for an
emergency, or for a reason outside this design. So does everything before the takeoff. A
gap in the second between the decision to land at the takeoff point and PX4's landing ends
there: PX4 lands, or holds above it and the mission gives up. The rule about old messages
going out holds in every phase.

**An exception to a safety rule.** [CONVENTIONS.md](../CONVENTIONS.md), section 6, says that
when PX4's failsafe takes the mode away, the node stops at once "and never takes control
back". The first half stays. The second needs this exception, which is the owner's to grant
(section 7):

> One exception: PX4 holds because it did not receive this node's setpoints, and for no other
> reason. After the checks of docs/designs/lost-link.md, 4.4, the node may send the place
> where the drone is as its setpoint, and makes the checks again at every step until PX4 is
> back in Offboard. At the first sign of a pilot, of another failsafe or of a disarm it
> stops at once and for good. It does not begin where the reason cannot be told. It never
> asks for the mode.

**Measured first**, on `basic`, without the model, with the parameters of section 4.1:

| Fault | Code | PX4 | Mission |
|---|---|---|---|
| Process frozen for 10 s, at 2.8 m/s | Today's | Hold after 3.05 s. In Offboard again by itself when the process woke | Went on at once, with nothing checked |
| Connection gone for 15 s | Today's | Hold after 3.1 s. Hovered from then on | Heard PX4 after 21.5 s, saw it in Hold, gave up |
| Connection gone for 40 s | Today's | Hold after 3.1 s. Hovered until the watch ended, 75 s after the cut | Asked for a landing from 30 s on, heard PX4 after 46 s, gave up |
| Connection gone for 40 s, in a long descent | This rule, in a scratch wrapper round today's code | Hold after 3.1 s, about 16 m high. In Offboard again by itself 0.4 s after the new setpoint | Heard PX4 after 46.2 s, had all it needed 2.0 s later and passed its checks. The old setpoint was 7.3 m below the drone, which stood still until then. It finished the descent and went on with the survey |
| Process frozen for 40 s, in a long descent | The same | Hold after 3 s, about 16 m high. In Offboard again by itself 0.2 s after the new setpoint | Noticed the 40.0 s at its first step, and had all it needed 1.3 s after the first message. The old setpoint was 5.5 m below the drone, which stood still until then. It finished the descent and went on. Nothing timed out |

In both flights with this rule `offboard_control_signal_lost` was the only new failsafe flag.
No message was older than 0.4 s when it came, so the 1 s of step 2 is a margin and not a
need that was seen. The wrapper shows that the order works with PX4. It leaves out the
checks for a missed reset and for the distance from the leg, it does not repeat its checks
in step 4, and it compares flags by name only. AC15 tests every rule.

What PX4 in its own Hold does with a late target, 6 m below the drone, in one more flight:

| Sent to PX4 | PX4 | The drone |
|---|---|---|
| One heartbeat and the target, stamped new, as today's code does after such a freeze | Offboard for 3 s, then Hold | Did not move. In Hold PX4 sends itself a setpoint many times a second, and one of these had most likely replaced the target before the mode changed. Nothing else prevented the descent |
| 3 s of both at 20 Hz, stamped 40 s old | Stayed in Hold | Pulled down by 0.10 m |
| 3 s of targets, stamped new, no heartbeat | Stayed in Hold | Pulled down by 0.17 m |

So the stamp keeps PX4 from flying to an old target, and only silence keeps the drone still.
(A stamp from before PX4 was started counts as new. The time of a state heard from PX4 never
is one.)

How PX4 tells why it holds, in two more flights, each a hover with PX4 heard all along:

| What was done | What PX4 told | Times |
|---|---|---|
| The setpoints stopped | `offboard_control_signal_lost` 3.06 to 3.09 s after the last heartbeat, and the status with Hold within 0.02 s of it | 4 |
| The drone's place was sent again | The flag cleared after 0.03 to 0.05 s, and Offboard came after 0.03 to 0.19 s | 6 |
| A geofence was breached while the setpoints went on; silence from that Hold on | `geofence_breached` just before the Hold. `offboard_control_signal_lost` 3.0 s after the last heartbeat, from the silence alone | 2 |
| Then the drone's place was sent for 5 s | `offboard_control_signal_lost` cleared after 0.04 s at most. PX4 stayed in Hold, and the drone moved by 0.08 m at most | 2 |

So a flag that the silence sets comes no sooner than 3 s, which the second rule uses. A hold
with another cause stays when PX4 hears the mission again, which the third rule uses. The
longest waits in these hovers were 0.53 s for a status and 0.60 s for the flags. That a hold
outlasts a flag that has cleared is read from PX4's source and was not flown.

The mission hears PX4 about 6 s after the connection is back, which makes about 54 s the
longest break it survives.

## 5. Risks

1. **A setpoint beyond the checked leg.** Hold after 3 s relies on the last setpoint being
   on the leg. Mission's moving setpoint never passes the leg's end, and the flights kill
   at the worst moment to test it. The drone itself runs over by what it does at any
   leg's end (section 1).
2. **Three seconds without a watch.** Today nothing brakes for an obstacle on an ordinary
   leg either, since real-time braking (L3) is not built. So nothing is lost yet. Once L3
   exists it will be blind for these seconds, over the rest of a leg already checked: up to
   5.4 m of it, on a long descent.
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
7. **The hardest moments are few.** 16 missions with a dead process and 18 with a lost model
   cannot cover every state. AC18 stops the drone on each kind of leg, and AC2 to AC7 test
   the rest without a simulator.
8. **Going on after a minute of hover.** The drone waits on its checked leg, and its charge
   is read again before it moves. Something that moved into the leg meanwhile is not seen,
   as on any leg today.
9. **Giving up where going on was possible.** A failsafe flag that is set for another
   reason, a battery that stays silent, or a connection that stays one-sided ends the mission.
   The drone then hovers for the pilot. That is the safe side, and with a gap it is a second
   fault. A link that fails only from the mission to PX4 is survived for about 13 s: 3 s until
   PX4 holds, and the 10 s of steps 2 to 4.
10. **Silence where today's code keeps sending.** If PX4 hears the mission and the mission
   does not hear PX4, the drone holds 3 s after the silence begins. Today it flies on to the
   last setpoint and waits there. Either way it stands on its checked leg.
11. **One old setpoint may still go out.** If the process freezes in the instant between the
   last comparison and the sending, one setpoint goes out when it wakes, with its old stamp.
   Its heartbeat is too old to bring Offboard back. But PX4 takes a setpoint in any mode, and
   may follow this one until its own next setpoint, a small part of a second later. 3 s of
   such setpoints moved the drone by 0.10 to 0.17 m, so a single one moves it by less.
   Nothing within the process can close this gap.

## 6. Acceptance

Every protection stays on. "Scenes" are `basic` and `tree_corner`. "Phases" are the
standard's four: survey, going to a viewpoint, photographing, return. Margins are judged
as section 4.3 says.

| ID | Condition and expected outcome | How to verify | Observed result and evidence |
|---|---|---|---|
| AC1 | A flight in which the fault did not happen earns no pass: nothing killed, frozen or cut; killed on the ground or in PX4's own landing; in another phase than asked; or, for a lost model, no question left without an answer. A flight does not start, and is not scored, with PX4 parameters other than those asked for. | Scorer tests on made-up records, and one start with a wrong parameter. | Pending |
| AC2 | The scorer fails a killed flight with PX4 in any mode but Hold, one not standing still (section 1) within 5 s, a drift over 1 m, more than 0.8 m from its leg, a margin of a tree or a house entered, or more than 1 s without a pose between the kill and the end. It gives the reason, and each test asserts that reason. | The distance from the leg, on its own, on the two recorded tracks that ran past the end: 0.91 and 1.17 m. The recorded flight of section 1 that returned. Made-up records with a single fault each and all else right: 0.9 m off the leg; standing after 5.1 s; swinging 0.3 m to and fro once a second; and each of the rest. | Pending |
| AC3 | A question on a silent network ends with "no answer" in 40 to 42 s. A refused connection ends at once. An answer after 35 s is used. One after 40 s changes nothing. | Tests with a local server, the times scaled down. | Pending |
| AC4 | Each question of section 4.2 falls back as its row says, and no second piece is asked about after one without an answer. | One test per row, with an engine that does not answer. | Pending |
| AC5 | **A decision given up changes nothing any more.** Its answer comes after Mission's limit, after a sudden drop, and just as the limit is reached; also when the next decision has the same name. The plan, the keeper's limits and ways, and the report are those of a flight without that answer. | Tests of Mission, `HouseTask` and the keeper together, for each of the three questions asked in flight. | Pending |
| AC6 | A sudden drop confirmed while a question is open starts the landing on the same tick as with no question open, and the keeper offers ways. | Test with mission, keeper and an engine that does not answer. | Pending |
| AC7 | A drone that came home with no gutter photographed reports the whole home as not inspected, with the reason. With both judging threads blocked and more photos queued, each photo is reported with its gutter, its section and the part of it the photo shows, as "no answer" or "never asked". Both are counted, and the process ends within 5 s of the 120 s wait. | Report tests, one on the case of `20261210-153133`, and one that runs the process against a local server that never answers, the wait scaled down. | Pending |
| AC8 | Each new rule is guarded: its known defect, put into the code, fails a test. | `sim/mutation_check.py`. | Pending |
| AC9 | **The process dies.** PX4 is in Hold within 5 s of the kill and in no other mode until the end. The drone stands still within 5 s, stays within 0.8 m of its leg, enters no margin, and drifts 1 m at most until 120 s. The survey is killed at `descent`, going to a viewpoint at `leg-end`, photographing while the drone stands at a viewpoint, and the return at 2.5 m/s or more. | 16 flights: 2 scenes, 4 phases, twice in a row. | Pending |
| AC10 | **The model is lost in the survey**, before the outline. The log shows the survey going on after the outline without an answer, up to the question about the kind of house, and that this one sends the drone home. Mission's limit of 60 s is never reached. The drone lands at the takeoff point (2 m), enters no margin, and the report says the whole home was not inspected, and why. | 4 flights with the model: 2 scenes, twice in a row. | Pending |
| AC11 | **The model is lost later.** Everything that had to be photographed was, by the truth; the drone lands at the takeoff point, Mission's limit of 60 s is never reached, and no margin is entered. Every photo the report names is on disk and opens as a picture. Every photo without an answer is reported as not judged, none as clean, and a section not photographed has its reason. What was judged before is right as in any flight. At least one question is without an answer; in the two survey flights, one about a piece. | 14 flights with the model: 2 scenes, the 3 other phases, twice in a row; and `tree_corner` cut in the survey after the kind of house is known, twice in a row. | Pending |
| AC12 | **`run_task` is frozen** for 2 s at `leg-end`, for 10 s at `descent`, and for 40 s on the way back. The trace shows the order of section 4.3 each time, the true poses agree, no margin is entered, the inspection goes on to its end, and the only landing is at the takeoff point. | 3 flights on `basic`, without the model. | Pending |
| AC13 | Without a fault the inspection is as before: on both scenes without the model, and on `basic` with it. `tree_corner` with the model and without a fault is not flown; until the cut, the flights of AC11 show it. | One flight each without the model, scored by `sim/plain_check.py`. One on `basic` with it, scored by `sim/evaluate.py` and `drop_check.built`. | Pending |
| AC14 | The whole check passes. | `./scripts/check.sh` | Pending |
| AC15 | **Section 4.4, each rule.** (a) Over a gap the mission sends PX4 nothing until all checks have passed, and its first setpoint then is where the drone is. (b) It relies on no message from before the gap, and on none older than section 4.4 allows. (c) The mission asks for no landing that was not already decided. (d) It goes on only if each check holds, at every step until PX4 is back in Offboard. At the step that hears otherwise it stops sending, for good. (e) The mission's clock leaves the gap out, and the battery's does not. | Mission, link and node together, with publishers that keep what they are given. The cases are listed below the table. Then random orders of messages, freezes and takeovers, held to (a) to (e). | Pending |
| AC16 | **The connection to PX4 is gone for 40 s.** The trace shows the order of section 4.3, the true poses agree, PX4 is back in Offboard by itself, the inspection goes on to its end, no margin is entered, and the only landing is at the takeoff point. | 6 flights without the model: on `basic` one in each phase, on `tree_corner` the survey and the return. The moments are those of AC9. | Pending |
| AC17 | **The connection does not come back.** The mission asks for no landing and gives up after 60 s. Its report gives PX4's last message with its time and, apart from that, what PX4 should do by its parameters. That PX4 holds, as in AC9, is told by the scorer from the true poses. | One flight on `basic`, in the long descent. | Pending |
| AC18 | **The stop on each kind of leg**, with the parameters `scripts/sim.sh` sets: level, climb, descent, and 18° up and down. Killed midway and 3 m before the end, the drone stands still within 5 s and stays within 0.8 m of its leg. | 10 flights of `fly_mission`, of about a minute each, by a small script, `sim/stop_check.py`. | Pending; measured once for this design (section 4.1) |
| AC19 | **The scorer of photos without an answer** passes a photo that was never asked about and shows its section. It fails one that is gone from the disk, one that does not open, one that by its true pose misses its section, and one without time, pose or crop on record. | Scorer tests, each on a flight's record with that one fault put in, and each asserting the reason. | Pending |
| AC20 | **The scorer of the order after a gap** passes a right record. It fails one in which a message goes out before the checks have passed, even if it is the place where the drone is; one whose first setpoint is 0.3 m off that place; one that goes on before a new status says Offboard, or on a status from before the first setpoint; one with a value missing, from before the gap or too old; and one in which the gap has no record. The records are true to what goes out. | Scorer tests on made-up records with that one fault each, and each asserting the reason. In the tests of AC15 the records are compared with what the publishers were given. | Pending |

**The cases of AC15:**

- *Gaps* of 10, 29, 31, 59 and 61 s, as a broken connection and as a loop that did not run,
  the latter also with PX4's state there at the first step: while flying out, on the way back,
  holding, and with a decision open.
- *A freeze within a step*, for 2 s and for 40 s: after the state was read, after the setpoint
  was worked out, and just before it goes out, each with a heartbeat, a setpoint and a
  command due. Nothing of that step goes out. In a freeze after the last comparison what goes
  out has the old stamp.
- *One direction only, from beginning to end.* PX4 does not hear the mission while the mission
  hears PX4: the gap begins at the status that says Hold, and not 1 s later. Heard again
  after 6 s the mission goes on, and after 20 s or never it has given up. The mission does not
  hear PX4 while PX4 hears the mission: heard again after 20 s it goes on, and never, it gives
  up.
- *What comes back first*: the position first and the rest later; an old status left over; the
  charge after 3 s and never.
- *Messages that stop again*: the flags come once and no more; the status stops and the
  position goes on; the same in step 4, where the mission must be silent once the last one is
  1 s old. A recovery that would take longer than 10 s from an early first message. The
  connection breaks again in each of the steps 2 to 4. The first message exactly at 60 s and
  just after; all done exactly at 10 s and just after.
- *Another hand or another cause*: a pilot who chose Hold or Position, a disarm, a low
  battery, a geofence, a lost position, a reset missed, the drone 1.2 m off its leg. Each in
  the gap, and each again just after the first setpoint of step 4.
- *A cause that goes away*, with PX4 heard all along: another failsafe makes PX4 hold, its flag
  clears after 1 s, and 3 s after the last heartbeat `offboard_control_signal_lost` is set by
  the mission's own silence. All four messages then look right, and the mission must give up.
  Also with the message lost that had the other flag; with the flag clearing before the four
  messages are in; with a pilot who takes over and gives back; and after a gap in which the
  cause came and went unseen, with PX4 holding on in step 4.
- *The levels of `battery_warning`*: a rise from low to critical ends the mission, also if it
  falls again; the same level as before the gap does not.
- *The charge*: an ordinary drain over the gap, and a sudden drop in it. A break in a long
  descent, where the old setpoint is far below.

A flight that the virtual machine's stall ends is flown again and noted. If the code that
flies changes after a flight, the cases it can affect are flown again. Each flight keeps
its commit, its run id and its raw records.

**Which flights a broken connection gets.** The standard wants each fault in four phases, on
two scenes, twice in a row. The two kinds of lost link it names keep that (AC9 to AC11). For
a connection that breaks and comes back, and for a frozen process, this design proposes the
10 flights of AC12, AC16 and AC17. To PX4 each of them begins as the dead process does, which
AC9 flies 16 times. What is new comes after the gap, hangs on the order of messages and not
on the scene, and is tested without a simulator in AC15. The long descent and the way back,
where a wrong step costs most, are flown on both scenes.

**Cost.** 47 flights of a mission, about eight and a half hours of simulation, and the 10
short ones of AC18. Of the 47, 19 use the model and ask it about 190 questions: 4 for AC10,
174 for AC11 and 12 for AC13. A whole flight asks 10 to 12 on `basic` and 32 to 36 on
`tree_corner`, and a cut link ends them. An SDK's repeats after the cut stop at the relay and
reach nobody. Repeats that do reach the model, and flights flown again, count towards the
maximum of 250. Everything the design changes is tested against a local server first (AC3 to
AC7); the flights with the model come last.

## 7. The owner's decisions

**Made on 2027-01-01:**

1. **Requests to the model.** About 180 for the acceptance flights, 250 at most with
   repeats: agreed.
2. **No report after the process dies:** accepted. The photos and the log stay on disk, and
   in the simulation the scorer writes a summary of the fault (section 4.3).
3. **The way home when the kind of house cannot be judged.** The one the plan holds: the
   planned way where all of it was seen free, and back the way it came otherwise. Agreed;
   the standard says so now.
4. **The wait before Hold:** 4 s, on the level flights measured by then. Asked again below.
5. **A connection to PX4 that breaks and comes back.** Staying on a roof is not acceptable,
   and it is to be solved soon. It is part of this change (section 4.4).

**Still to be made.** The fourth review agrees with a, b, d and e, and with c on conditions
that section 4.4 now takes up.

- **a. The wait is 3 s** instead of 4, and standing still is defined as in section 1. For
  the simulation only.
- **b. About 190 requests** instead of 180, with the same maximum of 250. Repeats and
  flights flown again count towards it.
- **c. The exception to the safety rule** of CONVENTIONS.md, section 6 (section 4.4). It is
  written into that document together with the code.
- **d. The 10 flights for a broken connection and a frozen process**, where the standard's
  rule would ask for 32 or more (section 6). The standard will say so.
- **e. The mission's other landings where the drone is** (section 2, outside the scope). They
  can end on a roof too. Proposed: a design of their own, right after this one.

# Keep a checked way down ready, and let the control loop only choose

Research report, 2026-12-22. Question: when a multirotor's battery fails suddenly near a
house and trees, how do autopilots, products and published planners choose where to come
down and how to get there, how do they keep that choice fast, and what do they do when the
chosen way cannot be flown? Context: the project's first attempt (pull request 81, closed)
chose among the points of the way home and of the leg being flown, and failed review three
times on the same class of defect: a place was safe, the line to it from where the drone
was had been checked by nobody.

The search was brief and its evidence is weak: of six sources opened, two PX4 pages were
read through a summary of the page and four could not be opened at all. What it supports is
a pattern, not a method to copy. Systems that plan an emergency landing keep the landing
sites and the ways to them ready before the failure, and the part that acts in the failure
only selects among ways already checked. Autopilots and consumer drones do less: they land
where they are, or return to a point fixed beforehand, and leave the obstacle question to
the pilot. Nothing was found on a small drone choosing a landing column from its own depth
map within seconds, and nothing on what to do when several ways share one blocked stretch.

A note on evidence. "Summary" means the page was fetched and a model's summary of it was
read, not the page text. "Snippet only" means known from a search result's summary alone.
Sentences that begin "The reading here" are this report's inferences.

## Autopilots land in place or return to a fixed point

PX4's battery failsafe has three levels (warning, critical, emergency) and an action
parameter, `COM_LOW_BAT_ACT`: warn, land, or return at the critical level and land or
terminate at the emergency level. "Land at the current position" is the landing meant.
The distance-aware options start the return when the estimated remaining flight time falls
to the time the return needs, with `RTL_TIME_FACTOR` and `RTL_TIME_MARGIN` as margins; the
page warns that without a flight-time estimate that return never triggers. With
`RTL_TYPE` 6 the return compares home with the closest eligible rally point
([PX4 safety configuration](https://docs.px4.io/main/en/config/safety.html), summary; the
last part of the page was not read). Rally points are fixed before the flight; no option
found chooses a spot from what the vehicle has seen.

Skydio's support pages describe a critically low battery as ending in an automatic landing
where the drone is, with the pilot able to nudge it sideways; one notice reports battery
estimation errors that caused landings before the return was complete
([Skydio support, snippet only](https://support.skydio.com/hc/en-us/articles/4407883144603-Understanding-Skydio-2-2-Enterprise-emergency-behaviors);
the page refused the fetch). For DJI only forum posts were found.

The reading here: below its own critical level the autopilot will do one of two things the
project's mission would not choose beside a house (a straight return, or a landing where it
is). The mission's rule has to act above that level, and what PX4 does under it on the real
drone is a parameter decision of its own (already an item of M6 in the plan).

## The control link must not wait for a planner

PX4 leaves Offboard mode when the external controller's proof of life stops: it "requires
that the external controller provides a continuous 2Hz 'proof of life' signal", and after
`COM_OF_LOSS_T` it will "switch out of Offboard mode and attempt to land or perform some
other failsafe action". For ROS 2 the proof is the stream of `OffboardControlMode`
messages ([PX4 Offboard mode](https://docs.px4.io/main/en/flight_modes/offboard.html),
summary; defaults not given there).

The reading here: nothing that searches may run in the loop that sends setpoints. The
project's node sends them from a 20 Hz timer and already runs decisions in a thread of
their own; an emergency search has to live there too, and has to be finished before it is
needed.

## Planners that do choose keep sites and backups ready beforehand

All of this section is from search summaries; none of the papers could be opened, and each
is to be re-read before it is relied on.

- A landing-site database built ahead of time, and an onboard planner that takes the risk
  of the path into the choice as well as the risk of the site
  ([NSF-hosted paper, snippet only](https://par.nsf.gov/servlets/purl/10110451)).
- Sites pre-processed, reachability estimated from the remaining range, paths by A*; low
  battery named as one of the most common failures
  ([emergency landing planner, snippet only](https://users.cs.utah.edu/~tch/notes/refs/ella4.pdf); 404 when fetched).
- Map-based fail-safe protocols for multicopters that need a near-term landing: the
  nearest feasible rooftop, or checking candidate sites on the way to a known one
  ([Michigan, AIAA 2017-0222, snippet only](https://deepblue.lib.umich.edu/bitstream/2027.42/143045/1/6.2017-0222.pdf); 403 when fetched).
- "When unmapped obstacles are detected, the planner must be able to switch to another
  safe plan instantaneously. This requires the maintenance of back up or alternative plans"
  ([CMU, Autonomous Emergency Landing of a Helicopter, snippet only](https://www.ri.cmu.edu/pub_files/2013/5/Autonomous_Emergency_Landing_of_a_Helicopter.pdf); the file did not extract).
- An executive that "ensures safety by maintaining emergency maneuvers and selects plans
  from a planner ensemble"
  ([CMU, planner ensemble and trajectory executive, snippet only](https://www.ri.cmu.edu/pub_files/2014/5/The_Planner%20Ensemble_and_Trajectory_Executive_small.pdf)).
- A patent that lists the reachable sites, checks each for a path meeting its constraints,
  and falls back to a preplanned operation when none qualifies
  ([US 8798922, patent, snippet only](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/8798922)).

The reading here: three things recur. The unit that is chosen is a site together with its
path, and the path's risk counts. The candidates exist before the failure. And the part in
the control loop is a small executive that selects and checks, with a fixed fallback when
nothing qualifies.

## What was not found

- A small multirotor choosing a landing column from its own short-range depth map, between
  walls and crowns, within seconds. The published work read about is at the scale of
  fields, roofs and airspace.
- What to do when the chosen way is blocked and the other candidates share the blocked
  stretch. The CMU sentence above says backups are kept; how a failed stretch is taken out
  of all of them was not found.
- How long to distrust a battery after a sudden fall. Skydio's notice is the only trace of
  the problem, and it is a snippet.
- Measured figures for any of this on PX4 with ROS 2.

"Not found" here is weak evidence: about six searches and six fetches.

## What the project takes from it

1. The unit of choice is a whole way down: checked legs from where the drone is, and the
   column it descends in.
2. Ways down are kept ready during normal flight by the layer that holds the map; in the
   failure the flight layer selects and checks, and never waits.
3. A fixed fallback exists for "nothing qualifies", and it needs no planner.
4. What PX4 does below its critical level stays PX4's, and is set for the real drone in M6.

The design that follows from these is
[After a sudden battery drop, land at the soonest safe place by a checked way](../designs/sudden-battery-drop.md).

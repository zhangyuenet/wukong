# Hover when the commander is gone, and keep the fallback on board

Research report, 2027-01-01. Question: what do autopilots, drone makers and published
systems have a drone do when the onboard computer that commands it stops, or when a
model it reaches over a network does not answer?

The search was brief: four web searches and four pages. Its evidence is weak. What it
supports: the autopilot, not the onboard computer, must hold the answer to a dead
computer, and the answer is chosen beforehand from a short list (hover, land, return).
Nothing was found that measures how far a drone travels between the last command and the
hover, and nothing on what a drone guided by a remote model should do when the model
cannot be reached. Both had to be measured or decided here.

"Summary" means a model's summary of the page was read, not the page text. "Snippet
only" means known from a search result alone. Sentences that begin "The reading here"
are this report's inferences.

## The onboard computer stops

PX4 wants a sign of life from the computer at 2 Hz or more. Without it PX4 leaves
Offboard mode after `COM_OF_LOSS_T` and takes the action `COM_OBL_RC_ACT` names:
Position, Altitude, Manual, Return, Land or Hold
([PX4 v1.17 Offboard mode](https://docs.px4.io/v1.17/en/flight_modes/offboard),
[PX4 v1.17 safety configuration](https://docs.px4.io/v1.17/en/config/safety); summaries).
Neither page says what the drone flies during that timeout.

The pages of two versions differ where it matters. The main branch's page says that when
the action is Position and no remote control is heard, the vehicle switches to Hold
instead ([PX4 main, safety configuration](https://docs.px4.io/main/en/config/safety.html),
summary). The v1.17 page does not say so. The v1.17.0 source
(`src/modules/commander/failsafe/failsafe.cpp`, `checkModeFallback`) takes the action of
`NAV_RCL_ACT` in that case, which is Return by default, and a flight in simulation did
return (the design [lost-link](../designs/lost-link.md), section 1). The reading here:
the action has to be set explicitly, and checked against the version flown.

DJI's Onboard SDK asks the developer to choose between hovering, landing and returning
for a lost onboard computer, and has a setting for it. The page recommends none of them
([DJI Onboard SDK](https://developer.dji.com/onboard-sdk/documentation/quickstart/attention.html),
dated 2020-05-08, read in full except its figures).

## The model does not answer

No source was found that covers it directly. One paper is described as letting a drone
fall back on a geometric memory kept on board when its language model is switched off
([aggregator page, snippet only](https://synapsesocial.com/papers/69d895be6c1944d70ce06de0);
the paper itself was not found). A patent describes a hover while the quality of a control
link recovers
([US 11423789, snippet only](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/11423789)).

The reading here: both keep what the drone falls back on aboard the drone, and wait for a
limited time. That agrees with the standard the owner set on 2026-12-20 (a decision waits
60 s at most, then back the way it came).

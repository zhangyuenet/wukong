---
id: 2026-12-05-a-window-through-the-gutters-back
date: 2026-12-05
kind: fix
topic: what-a-view-shows
skills: []
conditions:
  data: simulation
  platform: X500 quadcopter with PX4's three-axis gimbal, PX4 SITL, Gazebo
  sensor: the gimbal photo camera, 70 to 78 deg down, 1 m out from the gutter
  scene: two_storey and two_storey_below_lip, a second-floor window just below the eave
  phase: photographing gutter sections from above
sources:
  commits: []
  runs: [log/eval_m2/20261205-010926/two_storey, log/eval_m2/20261205-010926/two_storey_below_lip]
  cases: []
---

# A window through the gutter's back

## What happened

In both two-storey scenes the same clean section of the south gutter was judged to need
cleaning from above: "a flat blue strip of material lies along the back of the gutter
channel, just below the roof". The photo shows a thin blue band where the channel meets
the roof, the colour of the windows on the wall below.

## Why

The simulated gutter was a bottom and an outer lip; it had no back. The roof's edge
stood 0.04 m above the bottom, so between the two there was an open slot along the whole
eave. Seen from the side, a level camera looks at the lip's outer face and never into
the slot. From above, 70 deg down, a line of sight through the slot carries on under the
overhang and meets the wall about 1.4 m lower, where the second floor's windows are. A
real gutter's back stands against the fascia board, and nothing behind it shows.

The model of the scene had been checked only from the viewpoints the drone used. When the
viewpoint changed, an opening that no camera had looked through came into view.

## What changed

Every simulated gutter has a back, 0.02 m thick, from the bottom to 0.04 m above the
roof's edge (`sim/buildings.py`, `sim/scenario.py`).

## Evidence

- `log/eval_m2/20261205-010926`, south gutter segment 2 of the main roof in two_storey
  and in two_storey_below_lip: judged yes for "a flat blue strip" or "a flat blue object"
  in the channel, with no debris there; the photo `photo_21_upper_south_gutter_segment_2_of_5`
  shows the window through the slot.

## Lesson

A simulated object is only as complete as the views it was checked from. When a sensor
starts to look from a new direction, check that the model is closed from there too, or
the simulator shows the sensor things that a real one could never see, and the method is
tuned to them.

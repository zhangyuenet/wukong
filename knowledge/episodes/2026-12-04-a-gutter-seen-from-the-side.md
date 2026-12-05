---
id: 2026-12-04-a-gutter-seen-from-the-side
date: 2026-12-04
kind: fix
topic: what-a-view-shows
skills: [channel-bottom-in-view]
conditions:
  data: simulation (the scene generator and the viewpoint code read again; no flight)
  platform: X500 quadcopter, PX4 SITL
  sensor: photo camera fixed level, 69 deg wide, about 21 deg half height; viewpoints 0.9
    to 2.0 m above the gutter lip and 4.5 to 8 m out, the gutter at most 16 deg below the
    centre (`pathplan.ViewConfig`)
  scene: every scene; simulated gutters a bottom 0.16 m wide with an outer lip 0.13 m
    above it, debris as boxes 0.18 to 0.36 m tall standing on the bottom
  phase: photographing and judging gutter sections
sources:
  commits: []
  runs: []
  cases: []
---

# A gutter seen from the side

## What happened

An external review of the project asked what the photos could show. From the
viewpoints the code plans, the photo camera looks at a gutter from at most 16 deg above.
From M2 on, every scene had passed with Claude judging those photos right, and the
debris in them had always been visible.

## Why

The debris had been made to be visible. When the gutters were first modelled (M2), the
comment on the debris generator said it: viewed from about 15 deg above, the lip hides
the bottom, so debris must stand above the lip to be seen at all (`sim/scenario.py`).
The simulation was fitted to the camera, and the scores measured that fit. What gutters
are cleaned for (wet leaves lying flat, silt, standing water) lies below the lip. Over
the simulated lip the bottom shows from about 39 deg above for the strip along the
house, 58 deg for half of it, and nearly straight down for most of it. A level camera
never gets there; a gimbal had been planned for M4 (decision 10 of the obstacle
avoidance design) and kept being put behind the work on trees.

## What changed

The owner's decision (PLAN.md, M4, revised 2026-12-04): the photo camera goes on a tilt
gimbal, and photos from above become level 0 of the viewpoint ladder; simulated debris
may lie below the lip; a level view becomes a fallback whose report says the section was
only partly inspected. No code has changed yet; the next step measures the current code
against debris below the lip.

## Evidence

- `pathplan.ViewConfig`: `aboves` 0.9 to 2.0 m, `standoffs` 4.5 to 8.0 m, `max_down_deg`
  16.
- `sim/scenario.py`, `_debris`: "Viewed from ~15 degrees above, it hides the bottom, so
  debris must stand above it to be visible at all"; the boxes are 0.18 to 0.36 m tall,
  the lip 0.13 m above the bottom.
- The angles: atan(0.13 / 0.16) = 39 deg, atan(0.13 / 0.08) = 58 deg.

## Lesson

Write down what the task must observe before shaping the simulation, and do not change
the simulated world so that the chosen sensor can see it: a test fitted to its solution
passes and proves nothing. When a limitation of the sensor is found, record it as a
problem with the design, not as a property of the scene.

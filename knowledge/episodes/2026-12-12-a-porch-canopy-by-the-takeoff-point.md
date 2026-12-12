---
id: 2026-12-12-a-porch-canopy-by-the-takeoff-point
date: 2026-12-12
kind: fix
topic: eave-measurement
skills: []
conditions:
  data: simulation (Gazebo flights' recorded decisions, replayed; then flown), and
    offline (sim/mission_check.py) on the public scenes
  platform: X500 quadcopter, a forward and a down-looking depth camera and a gimbal camera
    (class A+D), PX4 SITL, Gazebo
  sensor: depth scans, 10 m range, no noise; PX4's heading about 6 deg off right after
    takeoff; a site prior from the town's open airborne lidar
  scene: the owner's house (private); a shed canopy over the front door, 5.5 m by 0.8 m,
    its gutter 2.65 m up and 2.8 m from the takeoff point, below the house's gable end;
    trees in the front yard
  phase: discovery (the looks round over the takeoff point), measuring the eaves, and
    planning the photos
sources:
  commits: []
  runs: [log/eval_m2/20261211-230842/owner_home, log/eval_m2/20261211-231655/owner_home,
    log/eval_m2/20261212-090945/owner_home, log/eval_m2/20261212-092302/owner_home,
    log/eval_m2/20261212-094127/owner_home, log/eval_m2/20261212-120757/owner_home,
    log/eval_m2/20261212-130113/owner_home, log/eval_m2/20261212-131744/owner_home]
  cases: []
---

# A porch canopy by the takeoff point

## What happened

In every flight of the owner's scene, the canopy over the front door was missing from
the report. Its gutter has leaves in half of it, three piles that the scene expects
photographed from above, and they were missed each time.

## Why

No survey scan saw the canopy:
- The ring stations stood 11 m up. A level camera with 29 deg below its axis would
  have to be about 15 m away to see something 2.7 m up, past its 10 m range.
- The low ring, 4.5 m up and 7 m out, could not stand in front of the house: the
  front yard's trees closed every station there, and none could be moved clear.
- The edge ring goes above the roof where nothing past its edge was seen. Past the
  gable end over the canopy, the voxel map had the air seen free from the roof's
  height down to the canopy's, more than a metre: that counted as seen.

The down camera had seen it. Discovery climbs to 6 m over the takeoff point and looks
round at eight headings; the down camera, looking straight down, saw 2.3 m of the
canopy in five of those looks, within 5 cm of where it is. Those scans carry the label
of the discovery's looks round, and since M3 the looks round are left out of measuring:
the forward camera's look far away and coarsely. The down camera's had been left out
with them, though they look at what stands a few metres below, as near as a roof
station's.

Once the canopy was measured, the first flight still skipped it: "no safe path to its
viewpoint". The planner tries three altitudes: the goal's, the start's, and over the top
of everything on the straight line. On that line from the previous photo's viewpoint,
9.9 m up at the back of the house, to the canopy's, 6.5 m up by the takeoff point, stood
a crown of the site prior's 18.4 m high, above the 18 m ceiling; there was no going over
the top. At both viewpoints' heights, and at 10.9 m, margins closed the way round it. At
11.9 m it was clear.

## What changed

- The down camera's looks round measure the house with the survey's scans
  (`HouseTask._survey_clouds`). They are not lined up with them: looking down at the
  ground and a canopy, they have little that fixes a turn. PX4's heading was 6 deg off
  then in all three flights checked, alike at every heading, which moves what stands
  3 m away by 0.3 m round the column. The canopy's eave came out squared to the house,
  0.14 m past its end.
- `Planner.path` tries a metre at a time above both ends, up to the ceiling, after the
  three altitudes before.

## Evidence

- Replayed decision by decision, three earlier flights (`20261212-090945`, `-092302`,
  `-094127`) decide as flown until the eaves are measured; then the canopy is measured
  in all three, 2.0 m of it. Its eave lay 0.15 m from the scene's gutter line,
  as close as the house's other eaves (0.07 to 0.26 m).
- Lined up with the survey too, the looks round changed the alignment of the other
  scans, and with it short eaves on the main roof; left as they are, they do not.
- Offline (`sim/mission_check.py`), 13 of the 15 public scenes plan as on main. On
  tree_front and tree_front_prior an edge ring station moves 1° and the eaves after it
  by up to 0.2 m; both pass. On tree_corner a segment skipped with no safe path on
  main is photographed, and its debris found.
- New tests: the canopy seen only by the down camera's look round is measured and is
  the house's, not by the forward camera's, and neither is lined up
  (`test_house_task.py`); a path round a crown taller than the ceiling, a metre above
  both ends (`test_pathplan.py`).
- In Gazebo, three flights, no margin broken in any:
  - `20261212-120757`, before the planner's change: 15 of 22 reported segments right,
    18 problems (20 to 24 in the three flights before); the canopy reported but
    skipped, no path.
  - `-130113`: 16 of 22 right, 15 problems; the canopy photographed, judged in need of
    cleaning, all three piles found.
  - `-131744`: 15 of 22 right, 17 problems; the canopy judged right, two of the three
    piles found, the third past the part seen. Two survey stations were skipped; on
    main's code it decides the same until the eaves are measured.
- What it costs: with the ground in front of the house in view, the front gable's rake,
  where the grid's cells step at 45°, now gives a short eave about 7.2 m up in all
  three flights (one of three before), photographed and scored wrong. Telling an eave
  from a gable is among the frozen rules (decision 18).

## Lesson

Which scans may measure was decided for one camera; when a second camera came, it
inherited the rule by sharing the label. A rule about scans is about a camera's view:
how near, how coarse, how its error moves what it sees. Ask it again for each camera.
And a planner that tries only a few altitudes fails without saying where it looked: a
way that exists one metre higher reads as no way at all.

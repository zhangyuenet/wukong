# Development Setup

This document covers the M0 stage of [PLAN.md](PLAN.md): setting up PX4 simulation,
Gazebo and ROS 2 in an Ubuntu virtual machine and getting the three connected. If this is
your first time, read the [bilingual getting-started guide](GETTING_STARTED.md) first.

For installation, your first flight, and current test results, start with the
[bilingual getting-started guide](GETTING_STARTED.md#english).

## 1. Versions

| Component | Version | Notes |
|---|---|---|
| Ubuntu | 24.04 LTS (ARM64) | VMware Fusion virtual machine on an Apple Silicon Mac |
| ROS 2 | Jazzy | The LTS release that goes with Ubuntu 24.04 |
| Gazebo | Harmonic | The version supported by both PX4 and ROS 2 Jazzy |
| PX4 | v1.17.0 | Version pinned by this project |
| px4_msgs | `release/1.17` | Must match the PX4 version |
| Micro XRCE-DDS Agent | v2.4.3 | PX4 v1.17 is not compatible with v3.x |

All version numbers are kept in [scripts/versions.env](../scripts/versions.env) and
[wukong.repos](../wukong.repos); to upgrade, change only these two files.

## 2. Directory layout

```
~/wip/
├── wukong/                     this repository, also the colcon workspace
│   ├── src/                    Wukong's own ROS 2 packages
│   │   └── third_party/        px4_msgs etc., imported by wukong.repos (not committed)
│   ├── build/ install/ log/    colcon output (not committed)
│   └── scripts/
└── wukong_deps/                third-party sources, kept outside the repository
    ├── PX4-Autopilot/
    └── Micro-XRCE-DDS-Agent/
```

## 3. Preparing the virtual machine

Before you start, check these in the VMware Fusion virtual machine settings:

- **Display → Accelerate 3D Graphics**: on. Gazebo needs OpenGL 3.3 or later.
- **Processors**: give the VM most of the host's cores (6 of 8, for example); builds
  are a good deal faster than with 4.
- **Memory**: about 12GB is enough.
- **Disk**: leave at least 30GB free. The PX4 source plus build output is about 10GB.

## 4. Installation steps

Every step can be run again. If one fails partway, fix the problem and rerun that step.

```bash
cd ~/wip/wukong

# 1. ROS 2 Jazzy, ros_gz and dev tools (about 15 minutes)
./scripts/setup/01_ros2.sh

# 2. PX4 source, PX4 dependencies (including Gazebo Harmonic), build SITL (about 30–60 minutes)
./scripts/setup/02_px4.sh
#    When it finishes, log out and log back in once

# 3. Micro XRCE-DDS Agent (about 10 minutes)
./scripts/setup/03_xrce_agent.sh

# 4. Import px4_msgs / px4_ros_com, build the workspace, and add env.sh to ~/.bashrc
./scripts/setup/04_workspace.sh

# 5. Python packages for the task layer (the AI engines' SDKs, lidar tiles), installed in ~/.local
./scripts/setup/05_python_deps.sh

# Self-check after opening a new terminal
./scripts/check_env.sh
```

`04_workspace.sh` adds a line `source .../scripts/env.sh` to `~/.bashrc`.
That file loads ROS 2 and this repository's workspace, limits ROS 2 node discovery to
this machine, and makes the Gazebo GUI go through XWayland.

## 5. Connectivity test

Open two terminals.

**Terminal 1: start the simulation with one command**

```bash
./scripts/sim.sh                   # x500 with camera + house world, with the Gazebo GUI
HEADLESS=1 ./scripts/sim.sh        # no GUI, saves CPU
./scripts/sim.sh gz_x500           # model without a camera
WORLD=default ./scripts/sim.sh     # PX4's own empty world
```

`sim.sh` starts the XRCE-DDS Agent, then PX4 SITL + Gazebo, and, when the model has a
camera, the camera bridge, which publishes the images to the ROS 2 topic
`/camera/image_raw`. Once the `pxh>` prompt appears, you can type PX4 commands there.
Press Ctrl+C or type `shutdown` to stop all the processes. Logs are in `log/sim/`.

The simulation world `wukong_house` is in [sim/worlds/](../sim/worlds/): there is a house
15 metres north of the takeoff point, the south gutter has leaves in it, and the north
gutter is clean. PX4 loads world files only from its own directory, so `sim.sh` links this
repository's world files there.

**The camera needs a display**: the ogre1 render engine used in VMware can render only
through an X display (GLX), even with `HEADLESS=1`. Running from a terminal on the desktop
is fine; when run over SSH or anywhere without `DISPLAY`, Gazebo reports
`Unable to open display` and crashes. In that case first set `export DISPLAY=:0` (the
desktop must be logged in), or use the camera-less `gz_x500` instead. When the desktop is
GNOME Wayland, `:0` is Xwayland and you also have to give its authorization file, otherwise
it still reports `Unable to open display`:
`export XAUTHORITY=$(ls /run/user/$(id -u)/.mutter-Xwaylandauth.* | head -1)`.

**Shadows are drawn at 2048 texels, by a plugin of ours**: ogre1 draws the sun's shadows
from three shadow maps split by distance from the camera, the nearest 1024 texels a side
by default, and no setting in the world file or in Gazebo changes that. At 1024 the
shadow of a gutter's lip on a clean white bottom came out with steps and rows of grey
specks, which the model judged silt (in 14 of the 18 photos from above of a clean
gutter judged to need cleaning, up to 2026-12-15). So every world loads the system
`WukongShadowTextureSize` ([sim/plugins/](../sim/plugins/)), which sets the size to
2048 once the render engine is loaded; `sim.sh` builds it into `sim/generated/plugins/`
when it is missing or older than its source, and prints the error log's path if the
build fails. Gazebo's output (in an evaluation, the run's `sim.log`) then shows
`[wukong] shadow texture size 2048`. Larger is not better: 4096 slowed the simulation
(0.90 of real time in flight against 0.98) and drew a tree's shadow so sharp that the
model took it for debris; 8192 makes Gazebo abort in this virtual machine.

**Terminal 2: ROS 2**

```bash
ros2 topic list | grep fmu                          # should list about 65 /fmu/in/... and /fmu/out/... topics
ros2 topic echo /fmu/out/vehicle_status_v1 --once
ros2 run px4_ros_com offboard_control               # arm, take off and hover at 5 m
```

The `pxh>` prompt is printed only once, when startup finishes, and is soon pushed up by
later log output, but the shell is still waiting for input. Press Enter to see a new
prompt. You can also send PX4 commands from any terminal with
`./scripts/px4cmd.sh <command>`, for example
`./scripts/px4cmd.sh commander land`, which has the same effect as typing it at `pxh>`.

If the drone takes off and hovers (`z` of `/fmu/out/vehicle_local_position_v1` is about -5;
in the NED frame a negative value means up), PX4, Gazebo and ROS 2 are connected. You can
then type `commander land` at `pxh>` to land it.

## 6. A flight with Wukong's own node

The `fly_mission` node of the `wukong_flight` package takes off, flies through waypoints,
lands, and exits when done. After the simulation has started, in Terminal 2:

```bash
colcon build --symlink-install --packages-select wukong_flight   # the first time, or after changing setup.py

ros2 run wukong_flight fly_mission                    # take off to 5 m, fly 5 m north, land
ros2 run wukong_flight fly_mission --ros-args \
    --params-file install/wukong_flight/share/wukong_flight/config/square.yaml   # fly a 10 m square
ros2 run wukong_flight fly_mission --ros-args -p waypoints:="[20.0, 0.0, 8.0]"   # custom waypoints
```

Waypoints are groups of three numbers, "north, east, altitude", in metres, relative to the
takeoff point. On a normal finish the exit code is 0.

- **Ctrl+C** during flight: the node first brakes and hovers, then lands automatically and
  exits after touchdown. Press it again to exit at once; PX4's failsafe takes over.
- Switching mode at `pxh>` during flight (for example `commander mode auto:loiter`) makes
  the node assume someone has taken over: it stops sending commands at once and exits. The
  same holds during landing: if PX4 has entered land mode and is then switched away, the
  node does not switch it back; if PX4 has not entered land mode within 10 seconds, the node
  stops requesting it and leaves it to PX4's failsafe.

You can run it several times in a row without restarting the simulation. Each run uses the
current position as the takeoff point.

> **About `NAV_DLL_ACT`**: PX4 v1.17's `gz_x500` model sets `NAV_DLL_ACT` (the action on
> data link loss) to 2 (return home). As a result, with no MAVLink ground station (such as
> QGroundControl), PX4 reports `Preflight Fail: No connection to the GCS` and refuses to
> arm. In simulation the flight is controlled by ROS 2 nodes, so `sim.sh` changes it to 0
> after PX4 starts. This parameter must be set after startup: setting it at startup with the
> `PX4_PARAM_NAV_DLL_ACT=0` environment variable does not take effect.
> **This setting is for simulation only; a real drone must keep its data link loss protection.**

## 7. Completing a task from one sentence (M1, historical entry point)

This section records the M1 fixed-house demo. For a first flight, use the
[current `basic` scenario procedure](GETTING_STARTED.md#check-the-setup-with-a-first-run) instead.

`run_task` in the `wukong_mission` package hands a sentence to Claude to plan as a
sequence of skills, and after the flight it collects the photo verdicts into a summary.
First put the Claude API key in `.env` at the repository root (see `.env.example`; `.env`
is not committed; another AI engine: section 11):

```bash
ANTHROPIC_API_KEY=sk-ant-...
```

After the simulation has started, in Terminal 2:

```bash
colcon build --symlink-install            # wukong_mission needs building the first time

ros2 run wukong_mission run_task "Check the gutters on the house in front of me and send me photos of the places that need cleaning"
ros2 run wukong_mission run_task --offline "any sentence"   # no network: fixed plan + photos not judged
```

How a task runs:

1. Read the drone's current position.
2. **Plan on the ground**: Claude turns the sentence into a sequence of skills using the map
   ([sim_house.yaml](../src/wukong_mission/config/sim_house.yaml)). The plan must pass the
   preflight check (altitude, distance, staying at least 2 metres from the house); if it
   fails, the errors are fed back to Claude for one retry, and if it still fails the drone
   **does not take off**.
3. **Fly**: execute the plan. Each photo taken is handed to Claude for judging on a
   background thread; the flight does not wait for the result.
4. After landing, wait for the verdicts and write the report.

Photos and the report are in `log/missions/<timestamp>/` (`report.md` for people,
`report.json` for programs). `log/` is not committed.

The skills are: take off, fly to a point (optionally facing a given point), hover, take a
photo, return home and land, land in place. Flight speed is limited to 3 m/s. On network or
API errors: an error in the planning stage means no takeoff; an error in the judging stage
marks that photo as "not judged" in the report and does not affect the flight.

## 8. Inspecting the gutters of different houses (M2)

In M2 the drone knows only the approximate position of the house. It finds the house near
there, scans depth around it, works out the house outline and eave lines, then photographs
along the eaves section by section, and the photos of each section are judged by Claude
separately. Since 2026-11-25 the M2 scenarios use the same procedure as M3 (section 9),
only with the approximate position in place of "the nearest building"; the original M2
procedure, which laid out the whole scan route around the house before takeoff, is no
longer used.

**Simulation scenarios** are in [sim/scenarios/](../sim/scenarios/). Each YAML file
describes one house: position, size, orientation, roof pitch, and the state of each gutter
section (`clean`; `leaves`, with fallen leaves; `blocked`). At startup `sim.sh` generates
three things in `sim/generated/<scenario>/` (not committed):

- the simulation world file;
- `truth.json`: the ground truth, used to score the report;
- `map.yaml`: a rough map for the drone, with only the approximate position of the house
  (with an error) and a radius that is sure to contain the house.

```bash
SCENARIO=basic ./scripts/sim.sh          # Terminal 1; default model x500_wukong (class A+D)

ros2 run wukong_mission run_task --scenario basic "Check the gutters on this house and tell me which sections need cleaning"
python3 sim/evaluate.py log/missions/<timestamp>/report.json sim/generated/basic/truth.json
```

**Sensor class A+D** (2026-12-04, docs/OBSTACLE_AVOIDANCE.md section 3): `x500_wukong`, a
forward and a down-looking depth camera and a photo camera on PX4's three-axis gimbal,
generated from PX4's own models by `sim/vehicle.py` (nothing of PX4's is copied into the
repository). It flies with PX4's gimbal airframe (4019). The down-looking camera publishes
`/depth_down/image`, the gimbal camera `/gimbal/image_raw`; a `TakePhoto` with
`gimbal_pitch` turns the gimbal and waits until PX4 measures it there. Since 2026-12-05 the
mission photographs each gutter section from above with the gimbal camera where a
viewpoint above is free (`pathplan.above_viewpoint`; since 2026-12-19 also from beside it
and higher, `pathplan.beside_viewpoints`), and from the side otherwise; it
scans with both depth cameras once the down camera's camera info has come
(`GutterTask.has_down_camera`), maps both cameras' frames in flight, comes straight down
where the down camera has seen the column free, and surveys from above the roof's edge
where the high ring cannot stand (the roof ring) and, after the low ring, where nothing past
the roof's edge was seen yet (the edge ring, since 2026-12-09). With
`SIM_MODEL=gz_x500_depth` it flies
as class A. `sensor_check` flies a route computed from the scene's truth to a
piece of debris below the lip and checks both cameras, from 1 m out and 3 m above the
lip unless told otherwise (`--view-out`, `--view-above`); start it in a freshly started
simulation, since the truth is relative to the spawn point. A scene generated elsewhere,
such as the owner's private one, is flown as it is when no public scenario has its name:

```bash
SIM_MODEL=gz_x500_wukong SCENARIO=basic_below_lip ./scripts/sim.sh            # Terminal 1
python3 sim/truth_pose.py /tmp/poses.jsonl &                                    # Terminal 2
ros2 run wukong_mission sensor_check --scenario basic_below_lip --poses /tmp/poses.jsonl --judge
SIM_MODEL=gz_x500_wukong ./scripts/eval_m2.sh basic                              # any scene
```

Before a scene drawn after a real site is flown, check it against the site's prior (its
lidar from above): every building block and tree of the scene must stand where the lidar
sees something standing, and what the lidar sees standing that the scene leaves out is
listed, nearest the target first, for the modeller to judge (cars and bushes need not be
drawn). It exits 1 when something of the scene is not the site's, and 2 when it cannot
check (a scene with no building to place the prior by):

```bash
python3 sim/scene_check.py sim/generated/NAME                     # the prior beside its map
python3 sim/scene_check.py sim/generated/NAME --prior DIR/prior.npz
```

How a task runs:

1. Claude only works out which house to inspect and the gutters on which sides; it does not
   deal with coordinates.
2. A look-around scan above the takeoff point; it takes the building that reaches into the
   circle around the approximate position and is closest to its centre (the circle is sure
   to contain the house, and neighbours may reach into it too). If nothing is seen within
   the effective depth range, it moves toward the approximate position and looks again, but
   does not enter that circle or the safety distance outside it: until the house has been
   seen, the whole cylinder is a no-fly zone.
3. From there on it is the same as M3: a photo for Claude to judge the house type, a
   station-by-station scan in a high and a low ring, the eaves found from the height map,
   and viewpoints planned for photographing section by section (first trying 4.5 metres
   from the eave and 0.9 metres above the gutter; if that is blocked or in a no-fly zone,
   further away and higher). The parts of the house that were not seen are a no-fly zone up
   to the maximum height the map gives.
4. New waypoints issued in flight are executed only if they pass the preflight check; if
   the check fails, the drone returns home along the route already checked.
5. Each photo is cropped, using the pose at the time it was taken, to the section it is for
   (with a strip of the adjacent sections either side, 8% of the section's width, darkened),
   then handed to Claude for judging.
   The top of the crop box is 0.6 metres above the gutter and the bottom 0.9 metres below,
   leaving room for error in the height estimate; the top cannot go any higher, or it would
   also take in a more distant gutter round a corner. When the pose shows that the section
   is not in the frame, the result is "not inspected", rather than using the whole photo
   instead.
6. The report lists the results by section, and `report.json` carries, for each section,
   the coordinates of the stretch actually judged. `evaluate.py` matches these to the ground
   truth by position and scores each section.

The output directory also holds `survey_points.npy` (the aligned scan point cloud),
`scans.npz` (each scan saved separately, before alignment, with the pose used for the
transform), `registration.json` (the heading correction of each scan), `eaves.json` (the
eaves found) and `flight_frames.npz` (the depth frames added to the voxel map in flight:
the pose at exposure time and part of each frame's hit points), for troubleshooting.
`python3 sim/scan_replay.py log/eval_m2/<timestamp>/<scenario>` uses `scans.npz` to measure
the eaves again and compare them with the ground truth; `--align none,heading,truth` means,
respectively, no alignment, alignment the way the task does it, and alignment to the true
geometry (the best that alignment can do); `--errors` lists the true pose error of each
scan. The `depth frames in flight` line in the log says how many frames were taken, how many
were not used because no pose at exposure time could be found, and how many scans could only
use the pose at the time of the request (such scans are used only for the house shape, not
as evidence that space is empty).

Every run also records the inputs of its decisions, to make them again offline:
`decisions.json` (for each decision its label, the pose, how many scans had come in and the
note it gave; the house-type answer; the map and the settings) and `depth_record.npz` (the
depth pixels behind every scan and every frame in flight, and which frames the voxel map
took at each decision; 3.8 MB for a row_middle flight in Gazebo). `python3 sim/decision_replay.py
log/eval_m2/<timestamp>/<scenario>` makes the same decisions again with the code as it is
now, and lists each one as `same` or with both notes; `-v` also prints the task's log, and
`--until N` stops after decision N. With the code the run was made with, every decision
comes out the same (offline, and all 32 of a row_middle flight in Gazebo); after a change, the first decision that differs is where
the change acts. A decision met only in Gazebo can so be looked into offline, as often as
needed. `mission_check.py --record DIR` records an offline flight the same way
(`sim/test_decision_replay.py` replays one). When a survey station or a photo is skipped
because no slope fits, the line before it in the log (`[house] no slope from ... to ...`)
lists each way of climbing or descending that was tried and what stopped it.

Which clock the depth image timestamps use is stated with `run_task --depth-clock`, not
guessed from the timestamps: Gazebo uses the simulation clock, which in SITL is PX4's clock
(`px4`, the default); a real camera's driver uses the companion computer's clock
(`companion`), and this must be changed for the real drone. When it is set wrong, nearly
every frame in the log says "its stamp is seconds from every pose sample".

**About altitude**: PX4's altitude estimate drifts with the barometer. In simulation it can
differ from the truth by up to about 0.45 metres, and now and then it jumps off within a few
seconds (once the aircraft actually sank 0.9 metres without noticing). Flight and fitting
use the same altitude frame, but measuring the eaves and taking the photos happen at
different times, and the drift in between can move the gutter away from its predicted place
in the photo, so the crop box has a margin above and below. `ground_level` in `eaves.json`
is the ground height measured from the point cloud; subtract it when comparing with reality.
When the point cloud has no ground (no clear peak in the height histogram; for example, with
the camera level and the aircraft 6 metres up, the ground cannot be seen within 10 metres),
the ground at the takeoff point, that is 0, is used. How the ground peak is recognised, and
its pitfalls: [knowledge/skills/ground-height-from-histogram](../knowledge/skills/ground-height-from-histogram/SKILL.md).

## 9. Complex houses (M3)

M3 scenarios do not tell the drone where the house is or what type it is; the map holds
only the safety limits and a search radius. Claude judges the house type (detached house or
townhouse row, how many storeys, the boundaries of the target unit) from a photo. `run_task`
picks the map automatically from the simulation world that is running, so no scenario needs
to be given, and the command is the same as in M2:

```bash
SCENARIO=two_storey ./scripts/sim.sh      # two-storey detached house with garage and porch
SCENARIO=row_middle ./scripts/sim.sh      # five-unit townhouse row, the target is the middle unit
SCENARIO=row_end ./scripts/sim.sh         # four-unit townhouse row, the target is the end unit (gutters on three sides)
SCENARIO=tree_corner ./scripts/sim.sh     # two_storey with a spruce and a narrow conifer at a corner, a neighbour 3.5 m away
SCENARIO=tree_front ./scripts/sim.sh      # two_storey with a bare deciduous tree and a street light in front

ros2 run wukong_mission run_task "Check all the gutters on the house next to me and tell me which sections need cleaning"
./scripts/eval_m2.sh two_storey row_end row_middle    # batch scoring
```

`evaluate.py` checks three things for acceptance: whether each section's verdict is correct
(any debris caught in the photo counts, including the neighbour's); whether any stretch of
the target house's gutters longer than 0.5 metres was not photographed; and whether more
than 0.5 metres of someone else's gutter was photographed and judged. `eval_m2.sh` also runs
`sim/truth_pose.py` to record the aircraft's true pose; when scoring, the true pose is used
to check which gutter section actually lies in the judged region of each photo, so position
drift shows up as a missed stretch or as reaching past the target. When running
`evaluate.py` on its own, give the pose file with `--poses`; without it, scoring uses the
extents the report declares. In the tree scenes (`trees:` in the scenario,
`sim/trees.py`), each target segment is marked when the scene is generated as one that
can be photographed or one that cannot (and why): no viewpoint 2 m from the buildings
and 3 m from the trees, or every such viewpoint has it hidden. One that cannot need not
be photographed, but the report must say it was not inspected (`UNEXPLAINED`
otherwise); and with true poses, coming within 3 m of a branch (`TOO CLOSE`) or under a
crown (`UNDER A CROWN`) is a failure. In the open column above the takeoff point, while
the drone is at least 1.0 m inside its edge (`evaluate.COLUMN_BODY`), only the branches
reaching into the column count, with the whole 3 m: the operator confirms the column clear,
and what stands wholly outside it is past its edge. `mission_check.py` checks every leg the
same way.
Trees are drawn by `sim/raycast.py` as boxes (`load_boxes`), the houses as triangles. When a scenario skipped a survey station, `eval_m2.sh` prints
the log's lines about it (each skip, and what stopped every slope tried), notes it in the
summary, and keeps the run: its `KEEP` file names the scenario and the command that replays
its decisions. Such skips are rare (2 of 160 scenario runs by 2026-12-01), and the one on
row_middle's far low ring could not be reproduced offline; the run is kept so that it can be
replayed when it happens again, instead of flying until it does. Stations a scene's trees
stand in the way of every run are not counted: the scenario names how many
(`skipped_stations`). None does since 2026-12-09: the two `driveway` named were the narrow
open column's, not its trees'.

With `--offline` (no network) there is no Claude to judge the house type, so the ground
truth generated by the simulation (`sim/generated/<scenario>/truth.json`) is used instead.
It plays the same role as the fake photo verdicts offline, and is for simulation only.
The truth also marks the target on the photo from above, as a faultless model would
(`wukong_mission/truth_outline.py`): an offline flight climbs for that photo, lays its
survey out by the outline and reports what of it no eave was measured along, as a
flight with a model does. The outline is drawn by the pose the drone believes, so it
carries no pose error, which a real photo's does.

How a task runs:

1. A look-around scan 6 metres above the takeoff point finds the nearest building. If there
   is no building within the effective depth range (`geometry.DEPTH_RANGE`), the drone moves
   3 metres at a time along the heading of the nose before takeoff and scans again (the last
   step can be shorter), until it sees a building or the scanned area reaches the search
   radius. The space each step sweeps through must be confirmed empty in the voxel map (the
   open column above the takeoff point counts as empty, confirmed by the operator: radius
   3.5 metres, or the scenario's `open_column_radius`, which goes into the map's `takeoff:`
   section, for a spot with less room such as a driveway), and the drone also stops moving
   forward if anything is seen in the corridor
   ahead. So before takeoff, set the aircraft down facing the house; in simulation this is
   given by the scenario's `takeoff_facing_deg` (default due north), and `sim.sh` places the
   aircraft accordingly.
2. The drone lines up on the point of the house front nearest the takeoff point (at least
   3 metres from either end), and once settled takes a photo, draws on it a scale with one
   mark per metre and a centre line, and has Claude judge whether it is a detached house or
   a townhouse row; for a row Claude must also read off the boundaries of the unit the centre
   line falls on. For an end unit, the outer end is simply the end of the whole row. Depth
   checks "middle unit": if rays have crossed low (under 2.5 m) just past one end of the row
   as seen, the row ends there, and a unit read to end within 3 m of it is the end unit,
   whatever the photo was judged; the report says so (in Gazebo an end unit's side wall, in
   shadow, was once taken for another home). If the judgement fails, the unit boundaries cannot be read, or the unit read off is not the one
   on the centre line, nothing is inspected: the drone returns home directly and the report
   states why; otherwise it would inspect the neighbours' gutters. When Claude is not
   confident, the drone still inspects according to its judgement, and the report's
   "Understood as" line notes "Unsure what kind of house this is" and asks the user to check
   (in Gazebo, a gable with no doors or windows was judged correctly but without confidence,
   and so nothing used to be inspected).
   When the house is lower than the aircraft, it first descends in the open column above
   the takeoff point until the bottom edge of the frame falls on the ground 1 metre in front
   of the house, and then takes the photo, so that the whole front from the ground up is in
   the frame: looking down from 6 metres at a single-storey house, only about 0.5 metres of
   wall shows, Claude was not confident, and so nothing was inspected; with the bottom edge
   only 0.5 metres up the wall, a plain wall was cut off by the frame and was once also judged
   without confidence.
   (The photo arrives a few hundred milliseconds after the photo request, and while the
   aircraft is still turning the scale would be drawn in the wrong place, so, as with the
   depth scans, this photo waits until the heading error is within 1 degree and the aircraft
   has been still for 1 second.)
3. Station-by-station scanning: after each scan the building outline is estimated again,
   and only the next station is decided. The rings go round the outline the model marked
   from above, where there is one, together with what was measured. First a ring high up,
   then a lower ring, then above what of the roof was not seen. For a
   townhouse row only the area near the target unit is scanned, crossing over the roof when
   needed. By default the drone flies only through space that the voxel map has confirmed
   empty (M4 class A, `SurveyConfig.seen_free_only`); `run_task --fly-unseen` plans the M3
   way (unseen space outside the house counts as empty), for comparison only. Class A climbs
   and descends vertically only above the takeoff point; anywhere else climbs and descents
   are no steeper than 20° (the camera sees 29° up and down, so in flight it can see where it
   is going), and the route home is the same; when the horizontal distance a gentle slope
   needs is not available nearby (a 6.7 metre climb or descent needs 18 metres), the drone
   goes back above the takeoff point to climb or descend and then flies over, taking
   whichever of the two is shorter.
4. The survey scans are first aligned with each other (`wukong_perception/register.py`):
   in Gazebo, PX4's heading estimate is off by a few degrees on every scan (about -6 degrees
   just after takeoff), while the position is accurate to about 0.1 metres, so each scan is
   rotated about the aircraft's position at that time, with only a very small translation
   allowed, to line it up with the walls, roofs and ground of the other scans; the
   `scan(s) lined up` line in the log gives the range of the corrections. Then the eaves of
   all storeys are found from the height map, the route for photographing section by section
   is planned (going around everything seen), and the drone takes the photos, has them
   judged and writes the report. Before a photo the aircraft must be within 0.2 metres of the
   viewpoint, with its speed below 0.15 m/s for 0.5 seconds in a row: which part of the photo
   is judged is worked out from the pose at the time of the photo, and the gutter is only
   about 6° above the bottom edge of the frame, so if the aircraft is still descending or
   braking, one end of the gutter goes out of the frame. Each eave is photographed 0.3 metres
   past both ends; where one end of the eave of a lower roof is right against a taller part
   of the building (a garage against the wall of the main house), 1.2 metres past it,
   because when the scans are not aligned, the tall wall covers the lower roof in the height
   map and the measured eave comes out about 1 metre short (after scan alignment, and even
   when aligned by the true pose, it is still 1.1–1.4 metres short, so this rule stays). For
   a townhouse row, the gutters along the long axis are photographed 1.5 metres past the
   party wall: Claude is first asked where the boundary between the two units is in the
   photo, and only the target unit's side is judged; when no boundary can be seen, only the
   part that belongs to the target unit according to the reading is judged. The picture
   judged is then cut to that side, with the same 8% strip of context past it: the rest
   of the section is the neighbour's and is not shown at all. (Darkening it was not enough:
   on a shaded north side in Gazebo, a crop that was 84% the neighbour's, darkened, was
   judged on their debris.) A boundary seen in one photo also constrains the other photos
   of the same gutter, and sections entirely past the boundary are marked "neighbour's
   home, not inspected".

The logic can also be checked without Gazebo:

```bash
python3 sim/perception_check.py two_storey     # eave detection only
python3 sim/mission_check.py two_storey row_end                    # the whole task
python3 sim/mission_check.py --heading-drift 4 two_storey           # with heading estimate error
python3 sim/mission_check.py --fly-unseen row_end   # plan the M3 way, for comparison only
python3 sim/mission_check.py --steep-seen-free row_middle   # measure the cost of the slope rule
python3 sim/mission_check.py --depth-range 18.5 basic two_storey   # the range before 11-30
python3 sim/mission_check.py --ceiling 30 driveway   # high enough to mark the target from above
```

Where the map allows 30 m, the flight begins with the photo from above, and a stand-in
marks the target on it without fault, from the scene's truth, placed by the pose the drone
believes (`outline_check.perfect_answer`). Most scenes' maps allow 18 m; `--ceiling 30`
raises that for the check.

`mission_check.py` uses ray casting in place of the depth camera and, as in flight, adds a
depth frame to the voxel map every 1 metre along each leg (simulating mapping while flying);
on the development VM a scenario takes half a minute to 6 minutes, and all 17, 3 at a time,
about 10 minutes. A frame's rays are tried only on the parts of the scene some of them can
reach (`raycast.in_view`), the image the same as with every part: before that (2026-12-15)
a scenario took 1.5 to 47 minutes, nearly all of it in ray casting. Several scenarios are
checked at once, each in a process of its own (`--jobs`, by default one a core, as many as the free
memory holds; `--jobs 1` checks them one after another in one process), and each process
does its linear algebra on one thread: numpy's OpenBLAS otherwise starts a thread per
core, which here only wait (`OPENBLAS_NUM_THREADS` set in the environment wins).
`--heading-drift 4` starts the heading estimate 4
degrees off, after which it random-walks within plus or minus 4 degrees from scan to scan
(measured in Gazebo: about plus or minus 2.5 degrees, and -6 degrees just after takeoff);
`--drift` is a random walk of the position (metres); `--no-register` does not align the
scans. In Gazebo the counterparts are `run_task --fly-unseen` and
`FLY_UNSEEN=1 ./scripts/eval_m2.sh`. Each scenario's result line gives the number of scans
(and how many of them were way checks), the flight distance, and the number of climbing or
descending legs steeper than 20° outside the open column (this should be 0; `-v` lists each
one). `--steep-seen-free` is for measurement only: when the space swept through has already
been confirmed empty in the voxel map, climbs and descents are not limited by the slope
(vertical ones included), even though the camera cannot see there in flight; comparing the
flight distance of the two runs gives the cost of the slope rule
(`ExploreConfig.steep_seen_free`, with no corresponding switch in Gazebo).
Depth readings beyond 10 metres are discarded (`geometry.DEPTH_RANGE`, the default since
2026-11-30; every scenario has passed with it offline and in Gazebo, townhouse rows not
yet every time: OBSTACLE_AVOIDANCE.md section 8, item 1). `--depth-range 18.5` runs the range used
before, as does the environment variable `WUKONG_DEPTH_RANGE`; the Gazebo counterpart is
`DEPTH_RANGE=18.5 ./scripts/eval_m2.sh`.
To fly again with a house-type judgement met before, give the recorded answer instead of
asking Claude: `run_task --house-answer sim/answers/row_end_judged_middle.json`, or
`HOUSE_ANSWER=sim/answers/row_end_judged_middle.json ./scripts/eval_m2.sh row_end` (that
file is the one row_end photo judged a middle unit, `log/eval_m2/20261130-230746`). The
ruler readings are placed with the ruler of the new flight.

## 10. Troubleshooting

**The Gazebo 3D view is all grey, with no ground and no drone**

This happens when the VMware 3D driver runs Gazebo's default render engine, ogre2: it draws
only the background colour and no objects at all. Measured comparison:

| Rendering | Result | GUI CPU usage |
|---|---|---|
| ogre2 + VMware hardware acceleration | All grey | — |
| ogre2 + software rendering (`LIBGL_ALWAYS_SOFTWARE=1`) | Normal | About 145% |
| ogre1 + hardware acceleration | Normal | About 10% |

So `sim.sh` sets `PX4_GZ_SIM_RENDER_ENGINE=ogre` by default. On a machine with a discrete
graphics card, you can switch back to ogre2 with
`PX4_GZ_SIM_RENDER_ENGINE=ogre2 ./scripts/sim.sh`.
When the camera sensor is added in M2, it still has to be checked that the camera images
are correct under ogre1.

**The Gazebo window is black, crashes, or reports OpenGL / ogre2 errors**

1. Run `glxinfo -B` and check that the OpenGL version is 3.3 or later and the renderer is
   not `llvmpipe`.
2. Check whether `~/.profile` still has `SVGA_VGPU10=0`. PX4's install script adds this line
   in VMware, and it lowers OpenGL to 2.1. `02_px4.sh` removes it automatically; after it is
   removed you need to log in again for the change to take effect.
3. Check that VMware's "Accelerate 3D Graphics" is on.
4. If nothing else works, choose "Ubuntu on Xorg" at the bottom right of the login screen
   and try again.

**No `/fmu/...` topics in `ros2 topic list`**

- Check that the Agent is running, on port 8888.
- Check that the current terminal has loaded `env.sh`: `echo $WUKONG_ROOT` prints something.
- Check that the `px4_msgs` branch matches the PX4 version (see section 1). If they do not
  match, you need to run PX4's message translation node; see *ROS 2 Message Translation
  Node* in the PX4 documentation.

**setuptools warnings or errors when colcon builds Python packages**

PX4's install script uses pip to install a set of Python packages into `~/.local`, which may
include a newer setuptools that conflicts with the version ROS 2 installed with apt. Check
with `pip list --user | grep -i setuptools`; if needed, run
`pip uninstall --break-system-packages setuptools` to remove the copy in the user directory.

**PX4 reports `gz_bridge: Task already running` or `failed to start and spawn model`**

The Gazebo server of the previous simulation is still running. Look for it with
`pgrep -af '^gz sim'`, end it with `pkill -f '^gz sim'`, then start again.

**`run_task` reports "no vehicle position from PX4", but the PX4 topics are all there**

PX4's position estimate has not accepted GPS: the heading has not been aligned, because the
magnetic field is judged "disturbed". Check with
`./scripts/px4cmd.sh listener estimator_status_flags`: if `cs_yaw_align` is
False and `cs_mag_field_disturbed` is True, this is the problem.

The cause is that PX4 learns the magnetometer bias in flight and saves it on disarm. After a
few dozen simulated flights on the same PX4, the bias had drifted to 0.25 gauss, about half
of the Earth's field, so the corrected field strength was clearly too small. `sim.sh` now
zeroes `CAL_MAG0_*OFF` at every startup and turns off `SENS_MAG_AUTOCAL`.
This is for simulation only; a real drone must use a real magnetometer calibration.

**Arming refused, PX4 reports `Preflight Fail: Battery unhealthy`**

This is a PX4 SITL problem. It has happened twice, both times after the simulation with the
depth camera had been running for about 10 minutes and had flown a few times. All of PX4's
timer-driven modules stop at the same time, and neither the simulated battery nor `load_mon`
publishes any more; data-driven modules (sensors, position estimate) keep running. When the
battery status has not been updated for more than 5 seconds, PX4 decides the battery has
failed and refuses to arm.

Check with `./scripts/px4cmd.sh uorb top -1 battery_status cpuload`: if the RATE of both is
0, this is the problem. Restarting the simulation fixes it.

When it armed all the same (2026-12-20), the mission no longer
hears the charge: it takes a reading older than 5 s for unknown, and after 30 s without
one in flight it goes home the way it came (`no battery reading for 30 s`).
`eval_m2.sh` notes such a run as `PX4's simulated battery stopped: environment`, and
before each flight starts the simulation again, once, when `battery_status` does not
move (from 2026-12-20, after 4 of 46 flights that day were lost to it).

The trigger has not been found: idling for more than 10 minutes and flying 4 times in a row
both failed to reproduce it. Finding the cause needs gdb attached to the PX4 process, and
this virtual machine restricts ptrace, so it needs sudo.
`scripts/eval_m2.sh` restarts the simulation for each scenario, so it is not affected.

**The task reports `-> land (lost vehicle state)` partway through, but PX4 is fine**

If `run_task` receives no position message from PX4 for more than 0.5 seconds, or no status
message for more than 2 seconds of PX4's own time (since 2026-12-07; see below), it
considers the contact lost. This happened once in M3: PX4's log shows the aircraft hovering
normally in offboard mode the whole time; it was the `run_task` side that briefly received
no messages, and the cause has not been found yet. Current handling (since 2026-12-14):

- No messages for up to 30 seconds (`MissionConfig.lost_wait`): hold the last setpoint,
  and continue the flight once messages are back, if PX4 is still armed and in offboard
  (`vehicle state back after ... s` in the log). The wait does not count against any of
  the mission's timers (a leg, a photo, a decision). Until then it landed after 1 second:
  27 of the flights kept by 2026-12-13 were cut short so, every one by a stall of a few
  seconds, and one came down on a roof.
- Over 30 seconds: ask PX4 to land in place, and keep resending the land command until
  messages arrive again and landing and disarm are confirmed. PX4 has 10 seconds to
  switch to landing from when it is heard again (a paused PX4 cannot act on the commands
  sent meanwhile; once it was given up on 0.1 s after it ran again). If there are still
  no messages after 60 seconds, end the task and leave it to PX4's failsafe. The report
  states that the flight was not completed, and the sections not photographed are marked
  "not inspected".
- Messages that come but say PX4 has no valid position: land in place after 1 second.
- The log line `no fresh vehicle state: status ... position ... old` records which messages
  stopped and for how long; if this happens again, use it to find the cause.
- To fly through such a stall on purpose: `PAUSE_AT="150 400" ./scripts/eval_m2.sh
  owner_home` pauses Gazebo (and PX4 with it) 150 and 400 s after takeoff, for
  `PAUSE_FOR` seconds each (default 15); the pauses are logged in `pauses.txt`.

**The simulated battery, and flying with one too small**

PX4's simulated battery by default drains to 50% in the first 30 s armed and stays
there. `scripts/sim.sh` makes it drain all the way, a full charge in `SIM_BAT_DRAIN`
seconds of flight (default 3600: no ordinary flight comes near the budget). The mission
log shows the charge every 2 s (`battery=61%`) and, at the end, the charge it landed
with and PX4's worst battery warning.

- `BATTERY=600 OFFLINE=1 ./scripts/eval_m2.sh basic`: a battery that lasts 600 s. The
  drone must come home early by its own budget (docs/OBSTACLE_AVOIDANCE.md, L5); the
  flight is scored by `sim/fault_check.py battery <run>/<scene>` (written to
  `fault.txt`), not as a whole inspection.
- `BATTERY=1500 BATTERY_STEP='survey done>>skill [0-9]+/[0-9]+: go to'` picks the
  moment: once the log has shown the patterns in order, the charge falls fast (a full
  charge in `BATTERY_FAST` s, default 150) until the drone turns for home, then at the
  flight's rate again. The times are in `battery.txt`. Much faster is no drain any more:
  the mission takes it for a sudden drop, and does right.
- `BATTERY_DROP=0.4 BATTERY_STEP='survey done>>skill [0-9]+/[0-9]+: go to' OFFLINE=1
  ./scripts/eval_m2.sh basic`: 40% of a full charge gone within 2 s at that moment. The
  drone must stop and come down by the soonest way that is good
  (docs/OBSTACLE_AVOIDANCE.md, L5). The flight is scored on the simulation's truth by
  `sim/fault_check.py drop <run>/<scene>` (written to `fault.txt`).
- `BATTERY=1500 BATTERY_DROP=0.4 BATTERY_STEP=turnabout` on `basic`: the drop comes as
  the drone flies away on a long leg among the photos, so that it is turning about for
  home when the drop is confirmed (`sim/turnabout.py`). The default battery is too full
  for its first low reading to turn the drone. A flight that missed the turn is flown again.
- `KEEPER_STOP=descent` with it: the thread that checks the ways falls silent as the
  descent begins. The drone stands a second and goes on down the column it had checked.
  Scored with `sim/fault_check.py drop --keeper-stop`, which the script passes on.
- `python3 sim/plain_check.py <run>/<scene>` judges a flight with no fault and no model
  (`OFFLINE=1`): every gutter photographed, the margins, no drop told, and the time of the
  survey and the decisions against flights from before.
- `python3 sim/mutation_check.py way_down` (and `battery`): puts some fifty known
  defects into a copy of the code, one at a time, and says which the tests do not find.
- `./scripts/eval_battery_routes.sh` flies the ways home an inspection is rarely at when
  the charge runs short (a leg closing a loop, a hover before the plan's return, the
  plan's last leg home, a last leg leading away, a hold for the pilot, the reading
  stopped just before the budget's line, short legs that turn about), each with a plan of
  a few legs south of the takeoff point on `basic`, and scores them
  (`sim/battery_routes.py`). About two minutes a case; results in `log/eval_battery/`.

What is known (2026-12-01): every run logs that line about once a minute, many of them on
the wall clock's minute, with position 0.5 s and status up to 2 s old. The truth-pose
recorder (`sim/truth_pose.py`), a separate process, stops for as long at the same
moments: the whole simulation stalls, not the task. The stalls come and go in spells:
on the evening of 2026-12-01 they ended 9 of 15 flights, on that of 2026-11-28 five of
ten, and on most days none. A sample across one minute, with no simulation running,
found no process inside the VM busy on the minute.

What was found (2026-12-07), when the stops ended 4 of 15 flights in one day:

- **The simulation ran slowly.** PX4 sends its status every 0.5 s of its own time, and
  its log shows no gap; but its time sync with the node shows the simulation at 0.24
  to 0.37 of real time for seconds at a stretch. A status then came every 2 s of wall
  time while positions (50 Hz) still came every 0.1 s, so the status alone went stale.
  On the ground, with nothing else running, the simulation kept 0.82 of real time: the
  front OAK-D's colour camera rendered 1920 x 1080 at 30 frames a second and the image
  bridge converted every one, for photos only. At 5 frames a second (`sim/vehicle.py`)
  it keeps 1.00, and the bridge uses 14% of a core instead of 32%.
- **The status is judged by PX4's time now** (`px4_link.Px4Time`): the time the
  positions tell, each step between them counted at most 0.1 s. A slowed simulation
  slows it too; statuses that really stop while positions come are still caught after
  2 s. Not the stamps themselves: the DDS client turns them into the companion's time
  with an offset it measures again about once a second, which jumps by seconds when
  the simulation is slow.
- **The disk at times stops for 30 s.** The VM's virtual NVMe disk loses an interrupt,
  and the kernel waits its whole I/O timeout before it looks: `nvme nvme0: I/O tag ...
  timeout, completion polled` in `journalctl -k`, some 30 times since 2026-12-01. All
  that waits on the disk stops meanwhile: once the node, writing its log, for 30 s, and
  PX4 left offboard. `scripts/eval_m2.sh` now notes such a stall in its summary. Only
  the VM can be changed: its disk on SATA instead of NVMe (VMware's settings, with the
  VM shut down), or a shorter timeout (`nvme_core.io_timeout=2` on the kernel's command
  line), both needing sudo; neither is made yet.
- After each flight `run_task` logs how the messages came (`PX4's messages:` the
  longest wait for each, the PX4 time over it, and how fast PX4's time ran); while each
  scenario flies, `sim/system_sampler.py` records the machine's stalls (Linux pressure
  information) in `system.jsonl`, with the worst half second in `system.log`.

With the two changes, 6 flights of 2026-12-07 had no stop: the longest wait for a
status was 0.85 s, and the simulation ran at 0.79 of real time at its slowest.
Of the 12 flights after, one stopped (`log/eval_m2/20261207-192639/rotated`), for
another reason: for 9 s the whole machine had up to 67 threads waiting to run, the
sampler itself woke 2.7 s late, and the node got no tick for 2.2 s; the position went
stale by the wall clock, the status was 0.34 s old in PX4's time. What started that
many threads is not known: `system.jsonl` shows when, not which process. It happened
again at 21:41 (`log/eval_m2/20261207-210725/close_neighbours_prior`, 45 tasks); since
then, whenever 12 or more tasks are running at once, the sampler notes which processes
and threads they are (`busy` in `system.jsonl`, and the busiest moment in `system.log`).

**The task reports `-> hold (skill N timed out)`**

A skill took 30 s longer than flying its leg at 3 m/s (plus its hover or decision)
(`MissionConfig.leg_timeout`): something keeps the drone from getting there. It hovers
where it is for the safety pilot for 60 s (`MissionConfig.handover_wait`), then flies
back through the points it has flown, along the unfinished leg first, and lands at the
takeoff point (`back the way it came` in the log). A leg of the way back that times out
lands where it is. Until 2026-12-14 every timeout landed where it was; once (`row_middle`,
2026-11-21) the drone had flown into a townhouse roof and sat on it, and was landed
there. To fly this on purpose: `TIMEOUT_AT=20 OFFLINE=1 ./scripts/eval_m2.sh owner_home`
times the 20th leg of 2 m or more out once the drone is halfway along it.

**The disk filled up with PX4 logs**

PX4 SITL's startup script sets `SDLOG_MODE=1` by default, which means logging from startup
until the first arm. If the simulation is started and never takes off, the log keeps
growing, at about 1 GB per hour. The simulation once idled for two days and wrote a 44 GB
`.ulg` file.

Now `sim.sh` changes `SDLOG_MODE` to 0 after PX4 starts and restarts the logger, so it logs
only while armed, about 10 MB per flight. The logs are in
`$PX4_DIR/build/px4_sitl_default/rootfs/log/`; when they exceed 5 GB, `sim.sh` warns at
startup. They can be deleted entirely at any time.

Remember to shut the simulation down when you are not using it; `pgrep -af 'px4|gz sim'`
checks for leftover processes.

**Running PX4 without a terminal (scripts, CI)**

`make px4_sitl` starts the interactive `pxh>` shell. Without a terminal it spins on EOF, and
the log can grow to several hundred MB within a few minutes. When `sim.sh` detects that there
is no terminal, it automatically uses `px4 -d` (daemon mode) instead.

**QGroundControl**

In M0 the drone is controlled by ROS 2 nodes, so QGroundControl is not needed for now. When
it is needed, it is best installed on the Mac host and connected over UDP to the PX4 SITL
in the virtual machine.

## 11. Switching the AI engine

Wukong asks a model four things: what kind of house it is looking at, whether a gutter
photo shows something that needs cleaning, where one home of a row ends, and what the
homeowner asked for. Every question goes through one engine
([llm.py](../src/wukong_mission/wukong_mission/llm.py)); only the modules in
`wukong_mission/engines/` talk to a provider's SDK. The engines are `claude` (the
default, `claude-opus-5-5`) and `gemini` (`gemini-3.8-flash`).

```bash
# In .env (or the environment): run_task, eval_m2.sh and sensor_check all use it
WUKONG_ENGINE=gemini          # or gemini:<model>, claude:<model>
GEMINI_API_KEY=...

# Or for one run
ros2 run wukong_mission run_task --engine gemini "Check the gutters on this house"
```

`run_task` logs `[run_task] AI engine: gemini:gemini-3.8-flash`, and `report.md` and
`report.json` say which engine judged the photos.

Before flying with another engine, or another model of the same one, check it in three
steps, in order:

1. **The contract, offline** (seconds, no key): every engine, through a fake of its
   provider's client. The question goes out whole, the answer comes back as the schema,
   every failure (no key, no network, rate limit, refusal, an answer cut off or
   malformed) is an error the mission handles, and no module outside `engines/` imports
   an SDK.

   ```bash
   cd src/wukong_mission && python3 -m pytest test/test_engines.py
   ```

2. **The cases, live** (one to three minutes, about 39 requests a round): the questions
   Wukong asks in flight, through the same code, with pictures from flights in the
   simulation and answers from the scenario's truth
   ([cases.yaml](../sim/engine_cases/cases.yaml)): 17 gutter photos (from above and level,
   with debris and clean), 6 houses (detached or a row; for a row also the end unit and
   where the unit begins and ends on the ruler), 4 walls of a row (where one home ends),
   5 requests (sides asked for, one in Chinese, one not about gutters), one M1 plan, and
   6 looks (what a piece the depth cameras measured is, outlined on a photo: a
   neighbour's wall, eave or gable, a bare tree, a narrow conifer by a wall).
   It exits 0 only if every answer is right, and in time where the flight waits for it:
   the drone hovers while it asks what kind of house it is, or what it has just
   photographed, and goes on without the answer after `MissionConfig.decide_timeout`
   (30 s), so an answer later is `TOO SLOW`. `MISSED DEBRIS` marks a dirty gutter
   answered clean, the worst failure; `NARROWED A MARGIN`, something that is not a
   building said to be one with medium or high confidence, which would let a margin
   narrow where the site prior agrees.
   Answers and their times vary from one ask to the next: use `--repeat 3`. Results go to
   `log/engine_check/`.

   ```bash
   python3 sim/engine_check.py --engine gemini --repeat 3
   ```

3. **A few scenes in Gazebo**, end to end, scored as any run:

   ```bash
   WUKONG_ENGINE=gemini ./scripts/eval_m2.sh driveway row_end
   ```

**The outline from above** is measured apart, by `sim/outline_check.py`: for each scene
Gazebo renders photos looking straight down from over the target (a fixed camera with the
photo camera's lens; no drone flies, about a minute a scene, and it needs the display as
a flight does), the model marks the target's roofs on each, and the mark is compared
with the scene's truth: the distance between the two outlines in metres, their overlap,
and the share of the mark lying on another building's roof. `--photos` reuses an earlier
run's photos, so asking another model needs no Gazebo. Results, the pictures sent and
the answers drawn over the truth go to `log/outline_check/`
([OBSTACLE_AVOIDANCE.md](OBSTACLE_AVOIDANCE.md), L0, has the first measure).

```bash
python3 sim/outline_check.py --repeat 2                       # render, ask, score
python3 sim/outline_check.py --engine gemini --photos log/outline_check/<run>
```

A flight asks the same question of the photo its own drone takes from above the target
(`outline.json` in the mission's directory). `eval_m2.sh` scores it after each flight
into `outline_score.txt`: the mark in the picture by the pose the drone believed it
took the photo at and by the vehicle's true pose (the model's mark alone), and the
outline as saved on the drone's map, in plan against the true roofs: all on one level,
and with each corner at the height the survey measured there. To score a flight again:

```bash
python3 sim/outline_check.py tree_corner --flight log/eval_m2/<run>/tree_corner/mission
```

Measured on 2026-12-10, three rounds of the cases:

| Engine | Right and in time | The house (the drone waits 30 s) | Other failures |
|---|---|---|---|
| `claude-opus-5-5` | 99 of 99: passes | 6 s median, 16 s slowest | none |
| `gemini-3.8-flash` | 93 of 99: fails | 16 s median, 38 s slowest; 5 right but too late | a clean gutter "unclear" once |
| `gemini-robotics-er-2-preview` | 90 of 99: fails | 6 s median, 13 s slowest; 3 wrong | a clean gutter "unclear" 6 times |

On 2026-12-13, with the six looks added, `claude-opus-5-5` answered 117 of 117 right and
in time (the looks 2 s median, 5 s slowest; the house 6 s median, 15 s slowest). The
Gemini models have not been asked the looks yet.

`gemini-3.8-flash` answered every house right, but at its MEDIUM thinking level a row
of houses took it 35 to 43 s, some 3800 tokens of thinking; at LOW it was fast enough,
but took close_neighbours (detached houses close together) for a row. So did Claude at
low effort, which is why the house is asked at medium. In Gazebo the same happened: on
driveway Gemini's answer took more than 30 s, the decision timed out and the drone came
home with no photos; row_end, answered in 14.5 s, scored 11 of 11 segments right.

`gemini-robotics-er-2-preview` (Gemini's model for robots, built on Gemini 3.5 Flash) is
fast enough, but once took driveway (a two-storey house with a one-storey wing) for a
row of two, and twice read row_end's end 1.7 m short on the ruler. At HIGH thinking it
did no better (88 of 99). Its strength, pointing at things and boxing them in a picture,
is not asked yet: M5 asks for targets in the photos.

Neither Gemini model misses debris. To fly with one, its failures must be gone (a
faster or better model, or a longer wait while hovering) and the check run again.
Preview models are served only on the API's v1beta, which the engine asks.

To add an engine: a module in `wukong_mission/engines/` (a class with `name`,
`DEFAULT_MODEL`, `KEYS` and `ask()`, as `llm.Engine` describes), one line in
`llm.ENGINES`, a fake of its client in `test_engines.FAKES`, and its SDK pinned in
`scripts/versions.env` and installed by `scripts/setup/05_python_deps.sh`.

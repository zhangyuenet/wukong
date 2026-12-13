# Getting started · 上手指南

[English](#english) · [中文](#中文)

## English

### Install once

Use Ubuntu 24.04 LTS with Bash. The documented development machine is an
ARM64 Ubuntu VM on an Apple Silicon Mac with VMware Fusion. Budget at least
30 GB of free disk space for setup. The pinned stack is ROS 2 Jazzy, Gazebo
Harmonic, PX4 v1.17.0 and Micro XRCE-DDS Agent v2.4.3. The setup scripts install
system packages, build third-party software, and add the workspace environment
to `~/.bashrc`. If you already have a clone, start at the first setup script
from its root.

```bash
git clone https://github.com/zhangyuenet/wukong.git
cd wukong
./scripts/setup/01_ros2.sh
./scripts/setup/02_px4.sh
# Log out and back in, then return to the repository root.
./scripts/setup/03_xrce_agent.sh
./scripts/setup/04_workspace.sh
./scripts/setup/05_python_deps.sh
source scripts/env.sh
./scripts/check_env.sh
```

If the OpenGL check fails in an SSH session, check it from the Ubuntu desktop
for GUI use. Headless mode still needs a working renderer for the simulated
cameras.

### Check the setup with a first run

This run only checks that the simulator and the mission start and that the
configuration is right; it needs no Claude API key. From the repository root,
open two terminals.

**Terminal 1 · Start PX4, Gazebo and the ROS 2 bridge**

```bash
SCENARIO=basic ./scripts/sim.sh
```

**Terminal 2 · Run a mission after Terminal 1 prints `PX4 logger restarted`**

```bash
source scripts/env.sh
ros2 run wukong_mission run_task --offline --scenario basic "Check all the gutters"
```

After landing, open the `report.md` path printed by the task. Offline mode
uses a scripted request and simulation truth for house classification, and
leaves photo verdicts unjudged. Set `HEADLESS=1` alongside `SCENARIO=basic` if
you only need reports and images. Keep the simulator running until the mission
has landed and printed the report path, then stop it with Ctrl+C in Terminal 1.
If cancelling an active mission, press Ctrl+C once in Terminal 2 and wait for
landing before stopping the simulator.

### Try the full inspection and score it

The setup installs the Python dependencies for both modes. Create `.env` in
the repository root using `.env.example` as a template, and set
`ANTHROPIC_API_KEY`. Keep the key local. The cloud mode sends task text and
simulation images to Claude, or to Gemini with `WUKONG_ENGINE=gemini` and
`GEMINI_API_KEY` (see [DEV_SETUP.md](DEV_SETUP.md) section 11). With the `basic`
simulator running, use:

```bash
source scripts/env.sh
ros2 run wukong_mission run_task --scenario basic "Check all the gutters and tell me which sections need cleaning"
```

The terminal prints the exact report path. Run the following score command
with that run's `report.json` path in place of `RUN_DIR/report.json`:

```bash
python3 sim/evaluate.py RUN_DIR/report.json sim/generated/basic/truth.json
```

Read `report.md` first for the flight outcome, gutter verdicts and images.
The JSON report carries the segment geometry used for comparison against
scenario truth. The offline smoke test intentionally leaves images unjudged,
so its report should not be used as a scored inspection result.

With any manually started simulator stopped, run an automated cloud-backed
regression with `./scripts/eval_m2.sh basic`. Omit `basic` to run all ten
scenarios. The script starts a fresh simulation for each scenario and writes
the report, scores and logs under `log/eval_m2/<timestamp>/<scenario>/`.
Use `two_storey` for a detached house with garage and porch roofs,
`row_middle` for a middle unit, `row_end` for an end unit, and `tree_corner`
and `tree_front` for trees against the house. `basic_below_lip` and
`two_storey_below_lip` are the same scenes with the same debris lying flat on
the gutter's bottom, below its outer lip, as wet leaves and silt do.

### Project status

Snapshot of 2026-12-03, with 10 m as the default depth cutoff. Where the project stands now is in the [roadmap](PLAN.md) section 8; the
detailed history up to 2026-12-12 is in the [plan log](PLAN_LOG.md) and the
[obstacle-avoidance log](OBSTACLE_AVOIDANCE_LOG.md).

| Stage | What the evidence shows |
|---|---|
| M0–M2 | PX4, Gazebo and ROS 2 integration, a plain-language inspection loop, and multi-segment gutter reports demonstrated in simulation. |
| M3 at the earlier 18.5 m cutoff | Six scenes passed in the retained Gazebo batch `20261130-191016`, as in `20261128-155419` and `20261128-163629`. Individual attempts have failed on a simulator startup, a garage-corner viewpoint and townhouse boundary errors. |
| M4 at 10 m, the default | Every scene with debris above the gutter's lip has passed in Gazebo: five in `20261130-175102`, `two_storey` twice in `20261130-184737` and `20261130-185856`. Townhouse rows are not yet reliable: each passed 4 of its last 6 runs; both passed in `20261201-093232` and `20261201-121700`. Those failures have been fixed since, but for one simulator flake: the way home (`20261130-202300`), an end unit judged a middle unit from the photo (`20261130-230746`), and a close-up judged on the neighbour's debris (`20261201-114002`). row_middle also skipped its far low ring for the slopes once in 8 runs (`20261130-202300`), still open. The offline raycast checker passes all six; it uses an idealized vehicle, synthetic depth and scenario truth in place of the cloud house classifier. |
| M4 tree scenes | `tree_corner` (a spruce twice the ridge's height in front of a 3.5 m gap to the neighbour, a narrow conifer against the wall) and `tree_front` (a bare deciduous tree 9 m in front, a street light 12 m in front), added on 2026-12-01 with checks for keeping 3 m from every branch and for reporting what cannot be photographed. The baseline in `20261201-142710` took no photo in either. Since a tree's crown is no longer taken for part of the house, and plans start outside a margin the drone finds itself in, both fly through in `20261201-231247`: tree_corner 23 of 25 right, the corner behind the trees missed; tree_front 23 of 28 and, flown again in `20261202-002615`, 25 of 26, but it flew under the bare tree's crown and within 1.5 m of its branches. Since everything seen that is not a building keeps 3 m and a crown counts down to the ground, both keep 3 m from every branch and never go under a crown in `20261202-120732`: tree_corner 23 of 27; tree_front finds no room for survey stations in front of the house and misses most of its front gutter. Stations that fall in a margin now move aside: in `20261202-152746` tree_front finds most of its front gutter (22 of 22 right, 5 m behind the tree missed), tree_corner 22 of 27. An eave behind a crown now runs on to its corner, and a segment with no viewpoint in front is photographed from further along the eave: tree_front misses nothing in `20261203-003824` (25 of 25), tree_corner photographs its whole south eave in `20261203-030739` (23 of 26; the gutter facing the neighbour across the gap is left). In one tree_front flight (`20261202-235457`) a survey station came 2.7 m from twigs not yet seen. Since a bare crown keeps 4.5 m during the survey, tree_front passes for the first time in `20261203-110350` (25 of 25, never nearer than 4.4 m to the tree); flown again in `20261203-113051`, 25 of 25 but the garage's front gutter unexplained. A bare crown seen only by the frames taken on the way between stations now keeps that margin too (offline a way check had come 2.5 m from such a side): tree_front passes in `20261203-173747` (26 of 26); in `20261203-175001` the crown's high branches seen in flight close the way to a low station 7 m from the tree, and 4.3 m of the front gutter goes unmeasured; in `20261203-172647` it lands early, as main's code would, its way home along its trail too near the crown seen since. What those frames see of a neighbour now keeps 2 m too (main came 1.6 and 1.7 m from tree_corner's neighbour's roof): in `20261203-220943`, `20261203-230117`, `20261203-235016` and `20261204-000232` tree_corner never comes within 2.27 m of the neighbour, judges 21 of 21, 26 of 26, 23 of 24 and 21 of 22 right and photographs the north end of the gutter facing the neighbour; its south end has no view that keeps the neighbour's gutter out of the photo, and the east gutter above the garage roof was measured short in three of the four. tree_front passes in `20261203-230117` (26 of 26). tree_corner does not pass yet. |
| M4 debris below the lip | `basic_below_lip` and `two_storey_below_lip` (added 2026-12-04) lay the same debris flat on the gutter's bottom, below its lip, as wet leaves and silt lie. Today's level photos look 7–15° down and cannot show it: in `20261204-202804` and `20261204-210533` every one of the 9 sections with debris was judged clean (6 of 8 and 19 of 26 right), where the same scenes with the debris above the lip scored 8 of 8 and 26 of 26. Photos from above with a gimbal camera come next. |
| M4 gimbal and down camera | Sensor class A+D in Gazebo (2026-12-04): `SIM_MODEL=gz_x500_wukong` adds a down-looking depth camera and a photo camera on a gimbal. Flown 1 m out from debris below the lip and 3 m above it (`sensor_check`), the photo at 72° down shows the debris and Claude judged it right; from the true pose the down camera's points lie 0.5 cm from the true surfaces (`log/sensor_check/20261204-215536`). The inspection does not use them yet: on the new vehicle basic and two_storey still score 8 of 8 and 26 of 26. |
| M4 photos from above | Since 2026-12-05 the inspection photographs each gutter section from above with the gimbal camera where it can, and from the side otherwise; a section seen only from the side is reported as partly inspected, never as clean. In `20261205-025820`: basic_below_lip, clean, rotated, row_end and row_middle pass; the debris below the lip was found in 8 of 9 sections (the ninth can only be seen from the side); 148 of 151 judgements right. Open: a shadow in a shaded gutter taken for silt, eaves measured short, and tree_corner's gutter facing the neighbour. |
| M4 surveying from above the roof | `close_neighbours` (2026-12-06): a two-storey house with a steep gable roof between neighbours 3 m away, woods behind, and the owner's lot given. Where no ring fits round a house, class A+D surveys from above the roof's edge with both depth cameras, climbs or descends straight only where they have seen the way free, keeps every planned leg over the lot, and takes the owner's answer on whether the house stands alone over the photo's. close_neighbours passes in `20261206-005248` (12 of 12, over the lot, 3 m from every branch). The first full evaluation, `20261206-010242`, found gimbal photos lost under the added depth stream (now subscribed reliably) and tree_corner judged a townhouse middle unit (the scene now gives the owner's answer); with two_storey, rotated, tree_corner and tree_front flown again after those fixes in `20261206-030808`: basic_below_lip, clean, close_neighbours, rotated, row_end, row_middle and two_storey pass, 166 of 171 judgements right; after the fix no photo was asked twice (0 of 89). Open: the south half of tree_corner's gutter facing the neighbour, the end of tree_front's front gutter by the garage, the shadow in basic's shaded gutter. |
| M4 site prior | Since 2026-12-06 a map may carry a site prior: heights of buildings and trees over 0.5 m cells, the date of the data, how far off it may be, and the weather (`wukong_mission/prior.py`; in simulation `sim/prior.py` makes it from the scene with errors). Snow reported means no takeoff (`basic_snow`). In flight the prior is placed by the buildings measured, keeps the survey clear of the neighbours and trees it shows, and where it and the measurement agree that something is a building, that thing keeps a building's margin, not a crown's. `close_neighbours_prior` (the prior 2 m off, trees 2 m lower, the addition and a spruce missing) passes 12 of 12 in `20261206-225721`, all photographed from above; `tree_front_prior` passes 26 of 26 there. Five flights on the way ended for other reasons (the whole simulation paused, PX4 started without ekf2's data, a photo judged a townhouse, a photo-planning decision over 30 s) and were flown again. Offline, `python3 sim/mission_check.py <scene> --prior '{}'` flies any scene with an exact prior; with one, the scenes without trees fly exactly as without; tree_front and tree_corner fly otherwise, with their open problems (the garage's south gutter in tree_front, the west gutter's south end in tree_corner). Open: a prior from real lidar (next). The photo-planning decision on big houses, 10 to 30 s against Mission's 30 s, takes 7 to 11 s in Gazebo since 2026-12-07 (lining the scans up in linear time, route checks only against voxels not seen free; PLAN.md). Since 2026-12-07 the plan check measures a margin instead of rounding it to whole cells (a way home 0.7 m outside the trees' margin had been refused): tree_front_prior, which had landed where it was when its prior was placed again (`20261207-160712`), flies to the end twice in `20261207-210725`, 25 of 25 right; its report left out 3.2 m of the garage's south gutter that no viewpoint shows. Since 2026-12-08 each end of an eave is followed along its line. Where the roof runs on at the eave's height past where the eave was measured, the gutter is carried on that far before the photos are planned, and is photographed like the rest or set aside segment by segment with the reason (`inspection.lengthened`): 2.4 to 2.6 m of that gutter, behind the tree, and, replayed, the 2.7 m of the house's front gutter that one tree_front flight measured short of its corner. A segment set aside gives its gutter's height in the report, as a photo does. tree_front_prior passes offline; in Gazebo it passes in `20261208-112333` (26 of 26) and, rescored with that height, in `20261208-153131` (25 of 25). With this, tree_front passes in all three Gazebo rounds (`20261208-153131`, `-161138`, `-164020`), the last with that gutter carried on 2.6 m. Of tree_front_prior's other two flights, one missed 1.05 m of the garage's north gutter, its eave measured 14.6° askew (open); the other stopped during the survey on a leg 4.5 m from a bare crown. |
| M4 steady flights and the overview photos | Since 2026-12-07 PX4's status is judged by PX4's own time, as its positions tell it: a slowed simulation had made it seem 2 s old while PX4 sent it every 0.5 s of its time, and stopped 4 of 15 flights on 2026-12-07 with `lost vehicle state`. The front colour camera renders 5 frames a second, as photos need, and the simulation keeps real time on the ground (0.82 before). The house is photographed above the takeoff point, three times, straight at it and turned 59° left and right, the ruler on each; the model is told that from one spot a gap between houses can hide behind a corner. In `20261207-180531`, `-192639` and `-195928` (12 flights): one stopped, when the whole machine stalled for 9 s; the model judged the house right in 10, close_neighbours was taken for a townhouse twice (once before that sentence) and the owner's answer stood. basic, two_storey, row_end, row_middle, tree_front, rotated (flown again after the stall) and close_neighbours (2 of 3; once 5 m of a gutter went unmeasured) pass; two_storey_below_lip and tree_corner fail on their open problems. |
| Remaining work | Validate real-time stopping and degraded-mode behavior, localization and longer inspection routes, plus real sensor performance. General exterior inspection and physical flight trials are later milestones. |

**Townhouse geometry and unit selection.** A short depth range can hide the
ridge on both sides. The survey now joins pieces separated only by unseen
cells up a roof's slope, where a hidden ridge is, into one building, and looks
across the roof before crossing it. Down from an eave is the gap to the
neighbour, and a tree's crown against the house is not taken as part of it.
Separately, a window or siding pattern can mislead the photo-based
unit-boundary estimate; a pass in one scene or a retry does not resolve it.
Whether the target is an end unit is checked against depth: if the drone has
looked past the end of the row right beside the unit, the unit is an end unit,
whatever the photo was judged.

**Pose and available space.** Depth frames are placed using the pose at
exposure time. Heading and altitude errors still affect how scans line up
and where a gutter falls in the photo. The fixed forward depth sensor has
vertical blind spots. Routing through observed free space and respecting the
slope limit can add detours. The 18.5 m and 10 m settings are software cutoffs.
Real stereo cameras can return invalid depth on glare or blank surfaces;
those readings do not establish free space.

### Read the implementation

- [`wukong_mission`](../src/wukong_mission/) finds the target, plans the survey and photo stops, and writes the report.
- [`wukong_perception`](../src/wukong_perception/) projects depth frames, builds height and voxel maps, and extracts roof edges.
- [`wukong_flight`](../src/wukong_flight/) validates plans and executes flight skills through PX4.
- [`sim/`](../sim/) generates scenarios and measures the resulting reports against ground truth.

### Reproduce and diagnose

From the repository root with `scripts/env.sh` sourced:

```bash
./scripts/check.sh
for scene in basic two_storey row_middle row_end; do
    python3 sim/scenario.py "sim/scenarios/$scene.yaml"
done
python3 sim/mission_check.py basic two_storey
python3 sim/mission_check.py row_middle row_end
```

The first command runs the repository checks without a simulator. The loop
generates the local world, map and ground truth for each scene. The last two
fly the missions offline at the default 10 m cutoff, without Gazebo or a
Claude key; all four scenes should pass. Add `--depth-range 18.5` for the
earlier cutoff. For a Gazebo run, use `./scripts/eval_m2.sh basic` with a
Claude key (`DEPTH_RANGE=18.5` for the earlier cutoff).

For a failed mission, start with `run_task.log` and `score.txt` in the
evaluation directory. In its `mission/` subdirectory, compare `eaves.json`
with the scenario truth to inspect the detected roof edges. If saved,
`scans.npz`, `registration.json`, and `flight_frames.npz` help distinguish
gutter extraction problems from pose and depth alignment. Replay a retained
run with `python3 sim/scan_replay.py RUN_SCENARIO_DIR --errors`, replacing
`RUN_SCENARIO_DIR` with the directory containing `mission/`.

If ROS 2 cannot find the vehicle, check that `scripts/env.sh` is sourced,
the simulator is still running, and `ros2 topic list` shows `/fmu/…`
topics. If the GUI is blank, try headless mode and consult the
[development troubleshooting notes](DEV_SETUP.md#10-troubleshooting). A repeat
PX4 SITL battery-health error can indicate a stalled simulator; restart
the simulation before retrying. Keep noteworthy runs with a `KEEP` file
in the run directory. Logs are local and unprotected old runs are rotated.

## 中文

### 安装环境

使用 Ubuntu 24.04 LTS 和 Bash。项目记录的开发环境是 Apple Silicon Mac 上通过
VMware Fusion 运行的 ARM64 Ubuntu 虚拟机。安装前至少留出 30 GB 磁盘空间。
版本固定为 ROS 2 Jazzy、Gazebo Harmonic、PX4 v1.17.0、Micro XRCE-DDS Agent
v2.4.3。脚本会安装系统依赖、编译第三方软件，并在 `~/.bashrc` 中加载工作空间
环境。如果已经克隆仓库，在仓库根目录从第一条安装脚本开始。

```bash
git clone https://github.com/zhangyuenet/wukong.git
cd wukong
./scripts/setup/01_ros2.sh
./scripts/setup/02_px4.sh
# 注销并重新登录，然后回到仓库根目录。
./scripts/setup/03_xrce_agent.sh
./scripts/setup/04_workspace.sh
./scripts/setup/05_python_deps.sh
source scripts/env.sh
./scripts/check_env.sh
```

若通过 SSH 运行时 OpenGL 检查失败，使用图形界面前请在 Ubuntu 桌面终端复查。
无界面模式下，仿真相机仍需要可用的渲染环境。

### 第一次运行：检查环境

这次运行只用来确认仿真和任务程序都能启动、配置无误，不需要 Claude API 密钥。在仓库
根目录打开两个终端。

**终端 1 · 启动 PX4、Gazebo 和 ROS 2 桥接**

```bash
SCENARIO=basic ./scripts/sim.sh
```

**终端 2 · 终端 1 出现 `PX4 logger restarted` 后运行任务**

```bash
source scripts/env.sh
ros2 run wukong_mission run_task --offline --scenario basic "检查这栋房子的所有水槽"
```

降落后打开任务打印的 `report.md` 路径。离线模式的任务请求由本地脚本生成，房屋类型
使用仿真真值，照片保留为未判断。只需要报告和照片时，可在启动命令中同时设置
`HEADLESS=1` 和 `SCENARIO=basic`。等任务降落并打印报告路径后，在终端 1 按 Ctrl+C
停止仿真。若要取消飞行中的任务，先在终端 2 按一次 Ctrl+C，等飞机降落再停止仿真。

### 跑完整巡检并评分

安装步骤已准备好两种模式的 Python 依赖。以 `.env.example` 为
模板在仓库根目录创建 `.env`，填写 `ANTHROPIC_API_KEY`，密钥只保留在本地。
联网模式会把任务文字和仿真照片发给 Claude。启动 `basic` 场景后执行：

```bash
source scripts/env.sh
ros2 run wukong_mission run_task --scenario basic "检查这栋房子的所有水槽，告诉我哪些段需要清理"
```

终端会打印报告的准确路径。把下方命令的 `RUN_DIR/report.json` 替换成这次任务的
JSON 报告路径：

```bash
python3 sim/evaluate.py RUN_DIR/report.json sim/generated/basic/truth.json
```

先看 `report.md` 里的飞行结果、水槽结论和照片。JSON 报告含各段的空间位置，用于
和仿真真值比较。离线试飞会保留照片为未判断，因此不适合用来验证水槽判断得分。

停止手动启动的仿真后，可运行 `./scripts/eval_m2.sh basic` 自动执行联网回归；
省略 `basic` 会运行全部十个场景。脚本为每个场景重新启动一次仿真，报告、得分和
日志位于 `log/eval_m2/<时间>/<场景>/`。
`two_storey` 是带车库和门廊屋顶的独立屋，`row_middle` 和 `row_end` 分别检查
联排的中间户和端户，`tree_corner` 和 `tree_front` 是树木贴近房屋的场景。
`basic_below_lip` 和 `two_storey_below_lip` 是同样的场景，同样的杂物像湿叶和泥沙
那样平躺在槽底，低于水槽外沿。

### 项目进度

以下为 2026-12-03 的进度，默认深度截断值为 10 米。当前进展见[路线图](PLAN.md)第 8 节；到 2026-12-12 为止的详细记录见
[计划日志](PLAN_LOG.md)与[避障记录](OBSTACLE_AVOIDANCE_LOG.md)。

| 阶段 | 现有验证结果 |
|---|---|
| M0–M2 | 仿真中已验证 PX4、Gazebo 和 ROS 2 连通，用户可以从一句话开始巡检并获得逐段报告。 |
| M3 与之前的 18.5 米截断 | 保留的 Gazebo 结果 `20261130-191016` 六个场景通过，与 `20261128-155419`、`20261128-163629` 一致。单次运行出现过仿真启动失败、车库转角视点失败和联排户界误判。 |
| M4 的 10 米（默认） | 杂物高出水槽外沿的每个场景都在 Gazebo 中通过过：五个在 `20261130-175102`，`two_storey` 在 `20261130-184737` 和 `20261130-185856` 各通过一次。联排还不稳定：最近 6 次中各通过 4 次，`20261201-093232` 和 `20261201-121700` 中两个都通过。这些失败除一次仿真偶发故障外都已修复：回家路线（`20261130-202300`）、照片把端户判成中间户（`20261130-230746`）、近照按邻居家的杂物做了判断（`20261201-114002`）。row_middle 另有 8 次中 1 次因坡度跳过远侧低圈（`20261130-202300`），仍未解决。离线射线检查六个场景全部通过；它使用理想化飞机、合成深度，并用场景真值代替云端房屋分类器。 |
| M4 树木场景 | `tree_corner`（一棵约两倍屋脊高的云杉立在与邻居相隔 3.5 米的缝前，一棵窄柏贴墙）和 `tree_front`（前方 9 米一棵落叶树，12 米一根路灯杆），2026-12-01 新增，同时加了"离每根枝条至少 3 米"和"拍不到的段要在报告中说明"的检查。`20261201-142710` 的基线中都一张照片没拍。树冠不再被当作房子的一部分、且飞机发现自己在余量以内时从退出点开始规划之后，两个场景在 `20261201-231247` 中都飞完了：tree_corner 25 段中判对 23 段，树后的角漏掉了；tree_front 28 段中判对 23 段，在 `20261202-002615` 中重飞为 26 段中判对 25 段，但飞进了光枝落叶树的树冠下方，离枝条不到 1.5 米。看到的非建筑物一律保持 3 米、树冠一直算到地面之后，两个场景在 `20261202-120732` 中都离每根枝条 3 米以外、不进树冠下方：tree_corner 27 段中判对 23 段；tree_front 房前没有地方设测绘站点，正面水槽大部分漏掉。落在余量内的站点改为挪到旁边的空位之后，`20261202-152746` 中 tree_front 找到了正面水槽的大部分（22 段全对，树后 5 米漏掉），tree_corner 27 段中判对 22 段。树冠后面的屋檐现在会延伸到转角，正前方没有视点的段改为沿屋檐挪到旁边去拍：`20261203-003824` 中 tree_front 一段都没漏（25 段全对），`20261203-030739` 中 tree_corner 拍全了南檐（26 段中判对 23 段，隔着缝隙朝向邻居的那条水槽还没解决）。有一次 tree_front 飞行（`20261202-235457`）中，一个测绘站点离还没看到的细枝 2.7 米。测绘时离光枝树冠改为保持 4.5 米之后，tree_front 在 `20261203-110350` 中第一次通过（25 段全对，离树始终在 4.4 米以外）；在 `20261203-113051` 中重飞，25 段全对，但没有说明车库正面那条水槽拍不到。只在站点之间飞行时的深度帧看到的光枝树冠部分现在也保持这个余量（离线时曾有一次沿途查看离这样的一侧 2.5 米）：tree_front 在 `20261203-173747` 中通过（26 段全对）；在 `20261203-175001` 中，飞行时看到的高处枝条挡住了去一个离树 7 米的低处站点的路，正面水槽有 4.3 米没量到；在 `20261203-172647` 中提前降落，main 的代码也会这样：沿来路回家离之后才看到的树冠太近。这些深度帧看到的邻居部分现在也保持 2 米（main 离 tree_corner 邻居的屋面曾只有 1.6 米和 1.7 米）：在 `20261203-220943`、`20261203-230117`、`20261203-235016` 和 `20261204-000232` 中，tree_corner 离邻居都在 2.27 米以上，分别判对 21/21、26/26、23/24、21/22 段，并拍到了朝向邻居那条水槽的北端；南端找不到能让邻居的水槽不进照片的视点，车库屋顶上方的东檐四次中有三次量短。tree_front 在 `20261203-230117` 中通过（26 段全对）。tree_corner 还不能通过。 |
| M4 杂物低于外沿 | `basic_below_lip` 和 `two_storey_below_lip`（2026-12-04 新增）把同样的杂物像湿叶和泥沙那样平放在槽底、低于外沿。现在的水平照片只向下 7–15°，拍不到这些杂物：在 `20261204-202804` 和 `20261204-210533` 中，9 段有杂物的水槽全部被判成干净（8 段对 6 段，26 段对 19 段），而杂物高出外沿的同样场景是 8/8 和 26/26。下一步是用云台相机从上方俯拍。 |
| M4 云台与下视相机 | Gazebo 中的 A+D 类传感器（2026-12-04）：`SIM_MODEL=gz_x500_wukong` 增加了下视深度相机和云台照相机。飞到低于外沿的杂物外 1 米、外沿上方 3 米处（`sensor_check`），72° 俯拍的照片能看到杂物，Claude 判断正确；按真实位姿换算，下视相机的点离真实表面 0.5 厘米（`log/sensor_check/20261204-215536`）。巡检任务还没有用上它们：在新机型上 basic 和 two_storey 仍是 8/8 和 26/26。 |
| M4 从上方拍照 | 2026-12-05 起，巡检尽量用云台相机从上方逐段拍水槽，不行再从侧面拍；只从侧面拍过的段报告为“部分检查”，不报“干净”。`20261205-025820` 中 basic_below_lip、clean、rotated、row_end 和 row_middle 通过；低于外沿的杂物 9 段找到 8 段（第 9 段只能从侧面拍）；151 个判断对 148 个。未解决：背阴处槽里的阴影被当成泥沙、屋檐量短、tree_corner 朝向邻居的那条水槽。 |
| M4 从屋顶上方测绘 | `close_neighbours`（2026-12-06）：陡峭双坡屋顶的两层住宅，两侧邻居只隔 3 米，后面是树林，并给出业主的地块。房子周围没有地方绕圈时，A+D 级用两个深度相机在屋檐内侧的屋顶上方测绘，只在相机确认为空的地方直上直下，规划的每一段航线都在地块上方，业主回答的“是否独立屋”优先于照片的判断。close_neighbours 在 `20261206-005248` 中通过（12 段全对，始终在地块上方，离每根树枝 3 米以外）。第一次全量评测 `20261206-010242` 发现：加上下视深度数据流后云台照片的画面在传输中丢失（现在改为可靠订阅）；tree_corner 被判成联排中间户（场景现在给出业主的回答）。修复后在 `20261206-030808` 中重飞 two_storey、rotated、tree_corner 和 tree_front：basic_below_lip、clean、close_neighbours、rotated、row_end、row_middle 和 two_storey 通过，171 个判断对 166 个；修复后没有一张照片需要再要一次（89 张中 0 张）。未解决：tree_corner 朝向邻居那条水槽的南半段、tree_front 正面水槽靠车库的一端、basic 背阴处槽里的阴影。 |
| M4 场地先验 | 2026-12-06 起地图可以带一份场地先验：0.5 米网格上建筑和树木的高度、数据日期、可能的位置误差和天气（`wukong_mission/prior.py`；仿真中由 `sim/prior.py` 从场景加误差生成）。报告有积雪就不起飞（`basic_snow`）。飞行中用实测到的建筑把先验对齐，测绘避开先验显示的邻居和树木；先验和实测一致认为是建筑的东西，按建筑的余量处理，不再当成树冠。`close_neighbours_prior`（先验偏 2 米、树矮 2 米、缺加建部分和一棵云杉）在 `20261206-225721` 中 12 段全对，全部从上方拍到；`tree_front_prior` 在同一次评估中 26 段全对。过程中有五次飞行因其他原因中止（整个仿真暂停、PX4 启动时 ekf2 缺数据、照片被判成联排、拍照规划决策超过 30 秒），都已重飞。离线可用 `python3 sim/mission_check.py <场景> --prior '{}'` 给任意场景配上准确的先验；配先验后，没有树的场景飞行与不配时完全相同；tree_front 和 tree_corner 的航线会变，仍是原有的未解决问题（tree_front 车库南侧水槽、tree_corner 西侧水槽南端）。未解决：用真实激光雷达生成先验（下一步）。大房子的拍照规划决策原来要 10 到 30 秒，而任务只等 30 秒；2026-12-07 起在 Gazebo 中为 7 到 11 秒（扫描对齐改为线性耗时，航线检查只看未确认为空的体素；见 PLAN.md）。 2026-12-07 起飞行检查按实际距离判断余量，不再按整格取整（离树的余量外 0.7 米的回家路线曾被拒绝）：tree_front_prior 原来在先验重新对齐后原地降落（`20261207-160712`），在 `20261207-210725` 中两次都飞完全程，25 段全对；报告漏掉了车库南侧水槽上任何视点都拍不到的 3.2 米。2026-12-08 起沿屋檐线从两端往外查：屋面在檐高处越过屋檐测量的尽头继续延伸的地方，规划拍照前把水槽延续到那里，和其余部分一样拍照，拍不到的逐段放弃并写明原因（`inspection.lengthened`）：树后这条水槽的 2.4 到 2.6 米；重放时，还有一次 tree_front 飞行中主屋正面水槽量短、没到转角的 2.7 米。放弃的段在报告中写明水槽的高度，和照片一样。tree_front_prior 离线通过；Gazebo 中在 `20261208-112333` 中通过（26 段全对），在 `20261208-153131` 中按这个高度重新打分后也通过（25 段全对）。加上这一改动，tree_front 在三轮 Gazebo 评估中都通过（`20261208-153131`、`-161138`、`-164020`），最后一次把这条水槽延续了 2.6 米。tree_front_prior 的另外两次中，一次车库北侧水槽的屋檐量斜了 14.6°，漏拍 1.05 米（未解决）；另一次在测绘中停下，一段航线离光枝树冠只有 4.5 米。 |
| M4 飞行稳定与概览照 | 2026-12-07 起，PX4 的状态按 PX4 自己的时间（由位置消息推算）判断：仿真变慢时，PX4 每隔自己的 0.5 秒发一次状态，在节点看来却已过了 2 秒，2026-12-07 的 15 次飞行中有 4 次因此以 `lost vehicle state` 中止。前视彩色相机改为每秒渲染 5 帧，够拍照用，仿真在地面上能跟上真实时间（原来 0.82）。房子改为在起飞点上方拍三张：正对一张，左右各转 59° 一张，每张都画刻度尺；提示词告诉模型，从一个位置看，房子之间的缝隙可能藏在墙角后面。在 `20261207-180531`、`-192639` 和 `-195928`（12 次飞行）中：一次中止，原因是整台机器卡住 9 秒；模型 10 次判对了房子类型，close_neighbours 两次被判成联排（其中一次在加这句话之前），以业主的回答为准。basic、two_storey、row_end、row_middle、tree_front、rotated（卡住后重飞）和 close_neighbours（3 次中 2 次；有一次一条水槽 5 米没量到）通过；two_storey_below_lip 和 tree_corner 因原有的未解决问题不通过。 |
| 后续工作 | 验证实时刹停、故障降级、定位、较长巡检航线和真实传感器表现。通用外立面巡检与真机飞行属于后续阶段。 |

**联排几何与户界。** 短量程下，从两侧都可能看不到屋脊。现在测绘把只隔着未观测格子、
且沿屋面上坡方向（藏着屋脊的地方）的几块合并为一栋建筑，并在越过屋顶之前先从屋面
上方看一眼。屋檐往下是与邻居之间的缝隙；贴着房子的树冠不算房子的一部分。另外，照片
里的窗户或墙面材料变化还可能干扰户界判断；单次通过或重试成功都不足以说明这个问题
已经解决。是否端户会用深度核对：无人机若已看过紧挨着这一户的整排尽头外面，就按端户
处理，不论照片怎么判断。

**位姿与可飞空间。** 深度帧按成像时刻的位姿投影，但航向和高度误差仍会影响扫描对齐
与照片中的水槽位置。固定前视传感器有上下盲区，已观测空间和坡度限制会使航线绕行。
18.5 米和 10 米都是软件截断值。真实双目相机在强光和无纹理表面可能给出无效深度，
此时无法据此确认空间为空。

### 阅读代码

- [`wukong_mission`](../src/wukong_mission/) 确定巡检目标、规划测绘和拍摄站点，并生成报告。
- [`wukong_perception`](../src/wukong_perception/) 投影深度帧、生成高度图和体素地图，并提取屋檐。
- [`wukong_flight`](../src/wukong_flight/) 检查飞行计划，并通过 PX4 执行飞行技能。
- [`sim/`](../sim/) 生成仿真场景，将巡检报告与真值对比。

### 复现和排查

在仓库根目录加载 `scripts/env.sh` 后运行：

```bash
./scripts/check.sh
for scene in basic two_storey row_middle row_end; do
    python3 sim/scenario.py "sim/scenarios/$scene.yaml"
done
python3 sim/mission_check.py basic two_storey
python3 sim/mission_check.py row_middle row_end
```

第一条运行无需仿真的仓库检查。循环为每个场景生成本地仿真世界、地图和真值。后两条无需
Gazebo 或 Claude 密钥，在默认的 10 米截断下离线飞完任务，四个场景都应通过；加
`--depth-range 18.5` 可用之前的截断值。若有 Claude 密钥，可用
`./scripts/eval_m2.sh basic` 在 Gazebo 中运行（`DEPTH_RANGE=18.5` 为之前的截断值）。

任务失败时，先看评测目录的 `run_task.log` 和 `score.txt`。在该目录的
`mission/` 子目录中，将 `eaves.json` 和场景真值比较可排查屋檐识别。若运行保存了
`scans.npz`、`registration.json`、`flight_frames.npz`，也可以用于排查位姿与深度
对齐。用 `python3 sim/scan_replay.py RUN_SCENARIO_DIR --errors` 回放，参数换成
含 `mission/` 的场景评测目录。

找不到飞机时，确认当前终端已加载 `scripts/env.sh`、仿真仍在运行，以及
`ros2 topic list` 有 `/fmu/…` 话题。Gazebo 画面异常可先试无界面模式，也可查看
[开发环境常见问题](DEV_SETUP.md#10-troubleshooting)。PX4 SITL 若反复报告电池不健康，
可能是仿真停滞，重启后再试。需留存的运行可在运行目录放置 `KEEP` 文件。日志在本地，
未保护的旧运行会轮换清理。

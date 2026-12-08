# Wukong 悟空

**An open-source drone autonomy project, starting with gutter inspection.**
**一个从屋檐水槽巡检起步的开源无人机自主工作项目。**

[English](#english) · [中文](#中文)

## English

Wukong explores how a drone can take a plain-language request, find a house,
survey its roofline, photograph each gutter section, and return with a local
report. PX4 flies the vehicle, ROS 2 runs perception and mission logic, and
Gazebo provides the test environment. Claude interprets requests, classifies
houses from photos, and judges gutter images. Onboard geometry and flight
checks govern where the vehicle can go.

### Get started

Install the toolchain and check it with a first offline run by following the
[getting-started guide](docs/GETTING_STARTED.md#english). The same guide shows
how to run a full inspection with Claude and score its report.

### See what it can do today

This is the hardest scene Wukong takes on as of **2026-12-06**: `close_neighbours`, a
two-storey house with a steep gable roof between two neighbours 3 m away wall to wall,
too close for the drone to fly between the houses with its margins, tall woods behind
the back yards where a survey ring would go, and a one-storey addition at the back. The
owner's lot is given, from the street to the woods and to the middle of each gap, and
every planned leg stays over it. It needs the guide completed and a Claude API key in
`.env`.

**Terminal 1 · Start the scene in Gazebo**

```bash
SCENARIO=close_neighbours ./scripts/sim.sh
```

**Terminal 2 · Run the mission after Terminal 1 prints `PX4 logger restarted`**

```bash
source scripts/env.sh
ros2 run wukong_mission run_task "Check all the gutters on the house next to me and tell me which sections need cleaning"
```

The drone takes off and, seeing only the gable end from the street, climbs over it to
find the house. Above the takeoff point it photographs the house three times, turning
left to right, and judges from the photos whether it stands alone; the owner has said so
before takeoff too, and that answer stands should the photos seem to show a row. With no room for a ring round the
house, it surveys from above the roof's edge, mapping the eaves with a forward and a
down-looking depth camera, and climbs or descends straight only where its cameras have
seen the way free. It keeps 3 m from the trees, never flies under a crown, and
photographs each gutter section from above with a gimbal camera, so that the gutter's
bottom, where wet leaves and silt lie, is in view; then it lands and writes a report:
which sections need cleaning and which could not be inspected, and why. To watch it in
Gazebo, drag with Shift held (or the middle button) to rotate, drag to pan and scroll to
zoom; right-click `x500_wukong_0` in the entity tree and choose Follow to keep the drone
in view. Score the report with the path the task prints in place of `RUN_DIR`:

```bash
python3 sim/evaluate.py RUN_DIR/report.json sim/generated/close_neighbours/truth.json
```

In the last evaluation (2026-12-06) it surveyed from 12 stations, 7 of them above the
roof's edge, photographed all 12 gutter sections from above and judged all 12 right,
the debris in the 4 sections that have it among them; the true flight stayed over the
lot and 3 m from every branch. Flown again on 2026-12-07 with the three overview photos:
12 of 12. `tree_corner` (a neighbour 3.5 m away, a spruce in front
of the gap) does not pass yet: the south half of the gutter facing the neighbour has no
viewpoint. This section follows the hardest scene Wukong can take on as that changes.

### Where the project stands

As of **2026-12-04**, the simulation can run the inspection loop on detached
houses and townhouse rows. M4 obstacle avoidance is in progress. The default
simulation uses a **10 m depth cutoff**, about what a real stereo camera gives
on leaves, and limits survey and photo travel to space observed free. Every
scenario with debris above the gutter's lip has passed in Gazebo at that cutoff,
but townhouse rows are not yet
reliable there: each passed 4 of its last 6 runs. Those failures have been fixed
since (the way home, an end unit judged a middle unit from the photo, a close-up
judged on the neighbour's debris), but for one simulator flake; `row_middle` also
skipped its far low ring for the slopes once in 8 runs, still open. At the
earlier 18.5 m cutoff all six scenarios pass. Two tree scenes were added on
2026-12-01 to measure where the flight logic fails with trees against the house.
Both tree scenes now fly through in Gazebo, never under a crown, and an eave
behind a crown is now photographed from further along it. Since a bare tree's
crown, whose twigs the depth camera does not see, keeps 4.5 m during the survey,
also where only the camera's frames on the way between stations saw it, they
keep 3 m from every branch in Gazebo and offline. `tree_front` passes in about
half its flights: in the others part of the front gutter behind the tree goes
unmeasured, or the drone lands early when its way home comes too near the tree
seen since. What the camera sees of a neighbour on the way between stations now
keeps 2 m too: on `tree_corner` the drone came 1.6 m from the neighbour's roof
before, at least 2.27 m since.
`tree_corner` does not pass yet: the south end of the gutter facing the
neighbour across the gap is not inspected, and the east gutter above the garage
roof is often measured short.
Individual failures are documented in the roadmap. Reading the correct unit boundary from a photo is a
separate open problem.

On 2026-12-04, after an external review, the direction changed (roadmap, M4). The gutter
will be photographed from above with a gimbal camera: a level camera cannot see the
bottom, where wet leaves and silt lie. The real drone gets a forward and a down-looking
stereo camera. A site prior from open map data, fetched before takeoff, may only add
caution, and from takeoff to landing nobody intervenes. No new rules that tell a roof from
a tree are written. Simulated debris can now lie below the gutter's lip: there today's
level photos called all 9 sections with debris clean. Since 2026-12-05 the drone, now with
a gimbal camera and a down-looking depth camera, photographs each gutter section from above
where it can: in Gazebo it found the debris below the lip in 8 of those 9 sections (the
ninth can only be photographed from the side), and a section seen only from the side is
reported as partly inspected, never as clean. Five of the ten scenes pass; in shade, a
shadow in the gutter was sometimes taken for silt.

Since 2026-12-06 a house between close neighbours, with no room for a ring round it, is
surveyed from above its roof's edge; every planned leg stays over the owner's lot; and
the owner's answer before takeoff, whether the house stands alone, stands over what the
photo seemed to show. Seven of the eleven scenes pass. Open: the south half of
`tree_corner`'s gutter facing the neighbour across the gap, the end of `tree_front`'s
front gutter by the garage, and the shadow taken for silt.

Since 2026-12-06 the drone can be given a site prior: what open data shows of the site
before takeoff, the heights of buildings and trees on a grid, with when the data was
taken and how far off it may be. It only adds caution. Snow reported on the site means
no takeoff. In flight the drone places the prior by the buildings it measures, keeps
clear of the neighbours and trees it shows, and, where the prior and its own
measurement agree that something is a building, no longer takes it for a crown. With a
prior 2 m off and out of date, `close_neighbours_prior` (12 of 12, all from above) and
`tree_front_prior` (26 of 26) pass in Gazebo. Open: a prior from real lidar (next).
The photo-planning decision on big houses, which took up to 30 s, the limit Mission
waits for, takes 7 to 11 s in Gazebo since 2026-12-07.

Since 2026-12-07 a flight no longer stops when the simulation runs slowly: PX4's status
is judged by PX4's own time, and the front colour camera renders only the 5 frames a
second its photos need. The house is photographed above the takeoff point, three times,
turned left to right, so that a house wider than one picture and what lies beyond its
ends show; the model is told that from one spot a gap between houses can hide behind a
corner. Of 12 Gazebo flights that day one stopped, when the whole machine stalled; the
model judged the house right in 10, and the owner's answer stood in the other two
(`close_neighbours`). The plan check now measures a margin instead of rounding it to
whole cells, which had refused a way home 0.7 m outside a tree's margin: with its prior
placed again, `tree_front_prior` had landed where it was; it now flies to the end. Where
the roof runs on past an eave's measured end, the gutter is now carried on that far and
photographed like the rest, or set aside segment by segment and said so: 2.4 to 2.6 m of
the garage's gutter behind the tree, which the report had left out, and the house's
front gutter where it was measured short of its corner.

The [bilingual guide](docs/GETTING_STARTED.md#project-status) explains the
evidence behind these results and how to reproduce or diagnose them. The
[detailed roadmap](docs/PLAN.md), [development notes](docs/DEV_SETUP.md), and
[obstacle-avoidance design](docs/OBSTACLE_AVOIDANCE.md) are in English.

**Simulation-stage software.** These results cover the test scenes and sensor
assumptions described in the guide. They do not establish readiness for
autonomous flights around real houses.

## 中文

Wukong 探索如何让无人机理解一句自然语言指令，找到房屋、测绘屋檐、逐段拍摄水槽，
并在返航降落后生成本地报告。PX4 负责飞行控制，ROS 2 运行感知和任务逻辑，Gazebo
提供测试环境。Claude 解读指令、从照片判断房屋类型，并判断水槽状况。可飞范围由机载
几何计算和航线检查决定。

### 上手

按[上手指南](docs/GETTING_STARTED.md#中文)安装开发环境，并用一次离线试飞检查安装是否
正确。指南也说明了如何用 Claude 跑完整巡检并为报告评分。

### 看看现在能做什么

截至 **2026-12-06**，Wukong 能应对的最复杂场景是 `close_neighbours`：一栋陡峭双坡屋顶的
两层住宅，两侧邻居都只隔 3 米（墙到墙），无人机加上余量没法从房子之间飞过；后院之外、
测绘环线本该经过的地方是高大的树林；房子后面还有一个一层的加建部分。场景给出了业主的
地块（从街道到树林、两侧到缝隙中线），规划的每一段航线都在地块上方。运行前需完成上手
指南，并在 `.env` 中填好 Claude API 密钥。

**终端 1 · 在 Gazebo 中启动场景**

```bash
SCENARIO=close_neighbours ./scripts/sim.sh
```

**终端 2 · 终端 1 出现 `PX4 logger restarted` 后运行任务**

```bash
source scripts/env.sh
ros2 run wukong_mission run_task "检查我旁边这栋房子的所有水槽，告诉我哪些段需要清理"
```

无人机起飞后，从街上只看得到山墙，于是越过山墙爬升去找房子。它在起飞点上方从左到右转着
给房子拍三张照片，由模型判断是不是独立屋；业主起飞前也已说明这是独立屋，照片看起来像联排时
以业主的回答为准。房子周围没有地方绕圈，它就在屋檐内侧的屋顶上方测绘，
用前视和下视两个深度相机给屋檐建图，只在相机确认为空的地方直上直下。它离树 3 米，从不
飞进树冠下方，用云台相机从上方逐段拍水槽，让湿叶和泥沙所在的槽底进入画面；最后降落并
写出报告：哪些段需要清理，哪些段无法检查以及原因。在 Gazebo 窗口中，按住 Shift 拖动（或
按住中键拖动）旋转视角，拖动平移，滚轮缩放；在实体列表中右键 `x500_wukong_0` 选 Follow
可让视角跟随无人机。把下方命令中的 `RUN_DIR` 换成任务打印的路径，为报告评分：

```bash
python3 sim/evaluate.py RUN_DIR/report.json sim/generated/close_neighbours/truth.json
```

最近一次评测（2026-12-06）中，它在 12 个站点测绘（其中 7 个在屋檐内侧的屋顶上方），
从上方拍了全部 12 段水槽，12 段全部判对，包括有杂物的 4 段；真实航迹始终在地块上方，
离每根树枝 3 米以外。2026-12-07 换成三张概览照后重飞：12 段全对。`tree_corner`（邻居隔 3.5 米，缝隙前有一棵云杉）还不能通过：朝向
邻居那条水槽的南半段找不到视点。本节会随着 Wukong 能应对的最复杂场景更新。

### 当前进度

截至 **2026-12-04**，仿真已能在独立屋和联排房屋场景中执行巡检闭环，M4 避障仍在
开发。仿真默认使用 **10 米深度截断值**（接近真实双目相机对树叶的有效距离），测绘和
拍摄航段只进入已观测为空的空间。杂物高出水槽外沿的每个场景都在这个距离下的 Gazebo
中通过过，但联排
还不稳定，最近 6 次中各通过 4 次。这些失败除一次仿真偶发故障外都已修复（回家路线；
照片把端户判成中间户；近照按邻居家的杂物做了判断）；`row_middle` 另有 8 次中 1 次因
坡度跳过远侧低圈，仍未解决。在之前的 18.5 米下六个
场景全部通过。2026-12-01 新增了两个树木场景，用来测出飞行逻辑在树木贴近房屋时哪里
失败。两个树木场景现在都能在 Gazebo 中飞完，不进树冠下方；树冠后面的屋檐现在会沿
屋檐挪到旁边去拍。落叶树的细枝深度相机看不到，测绘时离这种光枝树冠改为保持 4.5 米之后，
包括只在站点之间飞行时看到的部分，Gazebo 和离线时都离每根枝条 3 米以外。`tree_front`
大约一半的飞行能通过：其余的或者树后面正面水槽有一部分没量到，或者回家路线离之后才看到
的树冠太近，提前原地降落。站点之间飞行时相机看到的邻居现在也保持 2 米：`tree_corner` 中
以前离邻居屋面只有 1.6 米，现在至少 2.27 米。`tree_corner` 还不能通过：隔着缝隙朝向邻居
的那条水槽南端还没有检查，车库屋顶上方的东檐也常常量短。单次失败记录
见路线图。如何从照片准确判断目标户的户界，
是另一项仍在解决的问题。

2026-12-04 经过一次外部评审，方向做了调整（见路线图 M4）。水槽改由云台相机从上方
俯拍：水平相机看不到湿叶和泥沙所在的槽底。真机配一个朝前、一个朝下的双目深度相机。
起飞前从开放地图数据取得的场地先验只能让飞机更谨慎；从起飞到降落无人干预。不再
手写区分屋顶和树的规则。仿真里的杂物现在可以低于水槽外沿：在这种场景中，现在的
水平照片把 9 段有杂物的水槽全部判成了干净。2026-12-05 起，无人机配了云台相机和下视深度
相机，尽量用云台相机从上方逐段拍水槽：在 Gazebo 中，这 9 段里找到了 8 段的杂物（第 9 段
只能从侧面拍）；只从侧面拍过的段报告为“部分检查”，不再报“干净”。十个场景中五个通过；
背阴处有时会把槽里的阴影当成泥沙。

2026-12-06 起，夹在近邻之间、周围没地方绕圈的房子改为在屋檐内侧的屋顶上方测绘；规划的
每一段航线都在业主的地块上方；业主起飞前回答的“是否独立屋”优先于照片的判断。十一个场景
中七个通过。未解决：`tree_corner` 隔着缝隙朝向邻居那条水槽的南半段、`tree_front` 正面
水槽靠车库的一端，以及被当成泥沙的阴影。

2026-12-06 起可以给无人机一份场地先验：起飞前公开数据显示的场地情况，即网格上建筑和树木
的高度，附带数据采集日期和可能的位置误差。先验只增加谨慎：报告场地有积雪就不起飞；飞行中
用实测到的建筑把先验对齐，避开先验显示的邻居和树木；先验和实测一致认为是建筑的地方，不再
误当成树冠。在先验偏差 2 米且数据过时的情况下，Gazebo 中 `close_neighbours_prior`（12 段
全对，全部从上方拍）和 `tree_front_prior`（26 段全对）通过。未解决：用真实激光雷达数据生成先验（下一步）。
大房子的拍照规划决策原来最长要 30 秒，已到任务等待的上限；2026-12-07 起在 Gazebo 中为 7 到 11 秒。

2026-12-07 起，仿真变慢时飞行不再中止：PX4 的状态按 PX4 自己的时间判断，前视彩色相机只按
拍照所需每秒渲染 5 帧。房子改为在起飞点上方拍，从左到右转着拍三张，让比一张照片宽的房子和
它两端以外的情况都进入画面；提示词告诉模型，从一个位置看，房子之间的缝隙可能藏在墙角后面。
当天 Gazebo 中 12 次飞行有一次中止，原因是整台机器卡住；模型在 10 次中判对了房子类型，另外
两次（`close_neighbours`）以业主的回答为准。飞行检查现在按实际距离判断余量，不再按整格取整：
取整曾把离树的余量外 0.7 米的回家路线也拒绝了，`tree_front_prior` 在先验重新对齐后因此原地
降落；现在能飞完全程。屋檐测量的尽头之外屋面还在延续的地方，水槽现在也延续到那里，和其余部分
一样拍照，拍不到的逐段放弃并在报告中说明：树后车库水槽的 2.4 到 2.6 米（以前报告里漏掉了），
以及主屋正面水槽量短、没到转角的那一段。

[双语上手指南](docs/GETTING_STARTED.md#项目进度)说明这些结果如何验证、复现和排查。
更多细节见[路线图](docs/PLAN.md)、[开发环境说明](docs/DEV_SETUP.md)和
[避障设计](docs/OBSTACLE_AVOIDANCE.md)。

**当前处于仿真阶段。** 已有结果适用于指南所述的场景和传感器假设，不能作为真机
在住宅周边自主飞行的依据。

## License · 许可证

Copyright 2026 Yue Zhang. [Apache License 2.0](LICENSE).

# Wukong 悟空

**An open-source drone autonomy project, starting with gutter inspection.**
**一个从屋檐水槽巡检起步的开源无人机自主工作项目。**

[English](#english) · [中文](#中文)

## English

Wukong explores how a drone can take a plain-language request, find a house,
survey its roofline, photograph each gutter section, and return with a local
report. PX4 flies the vehicle, ROS 2 runs perception and mission logic, and
Gazebo provides the test environment. A large model (Claude by default; the
engine can be switched) interprets requests, classifies houses from photos, and
judges gutter images. Onboard geometry and flight checks govern where the
vehicle can go.

### Where the project stands

As of **2026-12-18**, Wukong runs in simulation only. The milestones of the
[roadmap](docs/PLAN.md):

| Milestone | State |
|---|---|
| M0 Development environment | Done |
| M1 One sentence to a report, with no intervention | Done (2026-11-20) |
| M2 The gutters of a simple house | Done (2026-11-20) |
| M3 Complex houses: two storeys, garages and porches, townhouse rows | Done (2026-11-24) |
| M4 Perception and safety: trees, close neighbours, the site prior, failures, light | In progress since 2026-11-25; due 2027-03-31 |
| M6–M7 The real drone, then the owner's house | Not started; due 2027-06-30 and 2027-08-31 |
| M5 General inspection: the model finds what to inspect, not only gutters | Not started; after M7, once the gutter task has flown for real |
| M8 Extensions | Not started |

What works in simulation today:

- **The whole task with no intervention.** From one plain-language sentence the drone
  takes off, finds the house, surveys it, photographs each gutter section, lands and
  writes a report: which sections need cleaning, which could not be inspected, and why.
- **Houses.** Detached houses with several roof levels, garages and porches; townhouse
  rows, where only the target unit is inspected, its boundaries read from a photo.
- **The gutter's bottom in view.** Each section is photographed from above with a gimbal
  camera, so wet leaves and silt below the lip show. Where a tree's margin or a corner
  closes part of a gutter to every view from above, the sections are laid out round
  that stretch, so a photo reaches as far into it as one can. A section not seen well
  enough is reported as partly inspected or not inspected, never as clean.
- **Safety from geometry.** A forward and a down-looking depth camera map the site. The
  drone flies only through space its cameras have seen free, keeps 2 m from buildings
  and 3 m from trees (4.5 m from a bare crown), stays over the owner's lot, and checks
  every plan before flying it. When no safe way is left, or a leg does not get there, it
  holds for the pilot, then goes back the way it came and lands where it took off.
- **A site prior.** The heights of buildings and trees from open airborne lidar, fetched
  before takeoff. It only adds caution: the drone places it by what it measures, keeps
  clear of what it shows, and does not take off when snow is reported. Where it shows a
  building that the drone took for a tree, the drone photographs that spot and asks the
  model what it is.
- **A switchable AI engine.** Claude is the default; a Gemini adapter exists, and an
  engine must pass a set of checks before it flies. Claude answers all 117 cases right and
  in time; no Gemini model passes yet (one is too slow, one too often wrong).
- **Testing.** 15 public test scenes, each scored against its ground truth; every
  flight's decisions can be replayed offline. All 15 have passed in Gazebo, some not
  every time (townhouse rows, `tree_corner`, `two_storey_below_lip`). The simulator now draws the sun's shadows finer (2026-12-15):
  the lip's shadow in a shaded gutter, once drawn in steps and specks, is seldom
  taken for silt now. `tree_corner` (the
  gutters by a spruce, across a narrow gap from a neighbour) passed for the first time
  on 2026-12-16, 1 flight of 3: its porch's gutter is no longer carried on under the
  spruce's outline, where the camera had seen through to the wall, and no gutter that is
  not there is reported; the survey no longer ends without a photo when the trail home
  comes within the margin of something seen since. Its west gutter, facing the neighbour,
  is no longer closed to photos from above by what is not the tree (2026-12-17), and a
  drone standing at the very edge of a tree's margin finds its way on (it had found none
  and left nine segments not inspected, once). Since 2026-12-20 two flights of three
  pass; what fails the others is the spruce's shadow (docs/PLAN.md, section 10).
- **Decisions by AI, safety by geometry: the target's outline comes first**
  (2026-12-18). This changes the order of the flight: before flying close, the
  drone climbs until the whole house fits its photo camera, and the model marks the
  target's roofs on that picture, as an operator would; the depth cameras then check
  the mark. Measured offline: shown such photos of the 13 scenes with a detached house
  from 30 m and 45 m, the model drew 52 outlines of 52 within 0.5 m of the truth (most
  within 0.2 m) and none on a neighbour's roof. And flown in Gazebo on one scene: the
  drone climbs to 30 m, photographs the house straight down and has the model mark it;
  in four flights its mark lay 0.17 to 0.43 m from the truth in the picture. The
  outline is kept with the flight, and after the survey each of its corners gets the
  height the depth cameras measured there (2026-12-19), which put it within 0.5 m of the
  true roofs on the drone's map in three flights of three. The survey now goes round that
  outline from its first station on, where it used to go round the part of the house seen
  so far, and the report names what of the outline was not measured: in the next three
  flights no survey station was given up (4, 2 and 3 before) and no more than 0.3 m of a
  gutter was missing without the report saying so. The photos are planned by it too
  (2026-12-20): where nothing straight out from a gutter is free, the drone photographs
  it from further along the eave. In three flights beside the spruce of `tree_corner`,
  the hardest scene, every stretch that can be photographed was, and two of the three
  passed; in the third the tree's shadow in a clean gutter was taken for debris. Whether
  that happens with real photos too is to be measured before anything is done about it.
  One home of a townhouse row it cannot mark from above, since the roof shows no
  line between homes; and the scenes' roofs are plain red on plain ground, so real photos
  will measure worse. `sim/outline_check.py` repeats the measure for any model.

**Current focus: the owner's house.** A private scene of the owner's house, modelled from
the town's open lidar, is the real target and the hardest case so far: neighbours close
on both long sides, the steep roof sloping towards them, woods behind, a pavilion in the
back yard. Its latest three full flights, each with the whole simulation paused twice
on purpose (below), all went through, with 22 right of 26 to 29 reported sections (6 or
7 problems), each back at the takeoff point.
Two earlier flights held at the back of the house, where a neighbour's wall was taken
for a bare crown; now the drone photographs such a spot and asks the model what it is
(below). Finding the house from the
driveway, where the drone first sees only one corner of it, no longer turns the overview
photo away from the house. The site prior, placed again as more of the site is measured,
moves its margins, and they no longer close the way home along legs the drone has
already flown. Back above the driveway, the drone now stops before PX4 lands it: coming
in level at 3 m/s, it was set down 2 m on, 1.9 m from a tree beside the driveway. What
is still hard:

- **Gutters in tight corners.** Short gutters in the corners between two wings and on
  the pavilion were too short for the drone to measure as eaves, and the report left
  them out. Now what is left of the roof's lower edge is measured as short eaves and
  photographed, and what is still too short or broken is reported as not inspected,
  with its side and height. Some ends in those corners are still missed. Where two wings
  stand 2 m apart, the eave between them, lower than theirs, came apart into pieces under
  a metre: each roof cell's slope was fitted over more than the gap and took in the
  wings' roofs. Now a corner's cells face the side their roof drops on. Two more things
  kept its leaves out of the photos: the survey station over the gap was dropped when a
  spruce's margin covered the way towards the ridge, and the measured eave stopped short
  of the wing it runs under. Now such a station moves up to 2 m along the edge, and a
  gutter that runs on under a higher roof's edge is photographed 0.7 m past that roof's
  eave line; in three flights in a row it was photographed from above and judged in need
  of cleaning, with nothing of it missed. In the latest three, too, nothing of it was
  missed.
- **A canopy by the takeoff point.** The canopy over the front door, 2.7 m up and
  under the house's gable end, was in no survey scan, and its gutter, with leaves in
  it, was never inspected. Now what the down camera saw of it, looking round from above
  the takeoff point right after takeoff, is measured too, and the way to its photo is
  found higher up round a tall tree; in three flights it was photographed and judged in
  need of cleaning, though each time 0.5 m to 0.75 m of it, once with leaves, was not in
  the photo. No view from above reaches its first 2.8 m, and the gutter was cut into
  equal sections, so the section that reached past that stretch was left out whole. Now
  the sections are laid out round the stretch: in one of the next two flights the
  gutter was photographed with nothing missed; in the other its eave was measured only
  2 m long.
- **A long gutter beside a neighbour.** The north-west wing's side runs 17.5 m, 2.3 m
  from a neighbour, with a spruce at its front corner. No drone fits outside it, so its
  roof is seen only from above, and often only in part: its eave was measured anywhere
  from 5 m to 14 m long, and in 12 of 24 flights up to 12 m of the gutter was in no
  report. Now, where the roof was not seen and the site prior has the house's edge at
  the eave's height, the eave is carried on as the prior has it: what can be
  photographed is, and the rest is reported as not inspected. In the latest three
  flights the whole gutter was in the report, every segment right, its eave measured
  10.1 m to 14.4 m long.
- **Held in a margin.** Once, at the back of the house, the 4.5 m margin of what was
  taken for a bare crown, a neighbour's roof edge seen from the side, closed every way on
  and home. The drone held for a minute, then landed where it was: on the house's roof.
  Now a hold nobody takes over goes back the way it came, along legs already flown, and
  lands where it took off. Held on purpose at three points of the owner's flight, over
  the roof among them, it came back down within 0.5 m of the takeoff point each time.
  Why it held is the next point.
- **Telling a roof from a tree.** Hand-written rules for this were frozen on 2026-12-04:
  they fit the simulation's box trees, not a real depth camera's noise. A neighbour's
  roof seen in part, where the site prior has it but may lie up to a metre off, is
  taken for that building when some of its roof is measured as the prior gives it; once,
  before, such a piece ended a survey with no photo. A neighbour's wall seen only from
  the side, with none of its roof, gave the prior nothing to agree with and stayed a
  bare crown: it cost a survey station in many flights and held two. Now the drone
  points the gimbal camera at such pieces, outlines them on the photo and asks the model
  what they are. Where the model says a building and a piece lies on the prior's
  building as a whole, it keeps a building's 2 m; a tree the model got wrong would still
  have to lie on that building. On the owner's house, in the 17 flights flown with it, the
  model was asked 61 times, one to six times a flight, about the neighbours' walls, eaves
  and shed and the house's own roof edge, and every answer was right. Replayed with the
  looks, 6 of the 8 flights that had lost a survey station to such a piece, and replay as
  flown, keep it, the held one among them; what only the frames on the way see, and a
  small piece standing alone further off, are not shown to the model yet. With no site
  prior, a neighbour whose roof the scans measured stands in for the prior's building
  (2026-12-15): on `tree_corner` a piece of the neighbour's wall beside the spruce,
  joined to the spruce's crown, had kept 0.9 m of the house's west gutter out of every
  photo offline. Asked about, it is a building; offline the scene now plans without a
  problem, and in three flights the model was asked 8 times, every answer right, and
  nothing was lost to such a piece. Away from these buildings, a gable seen
  in pieces is still taken for a bare crown, and a gable end for an eave, which costs a
  survey station or a wrong section; once the west end of the house's own roof was
  taken for a crown, and the north-west gutter was not found at all.
- **A stalled virtual machine.** Now and then the virtual machine stalls, and the whole
  simulation, PX4 with it, stops for a few seconds. After 1 s without word from PX4 the
  drone landed where it was: 27 of the 418 flights kept were cut short so, one onto the
  house's roof. On a real drone PX4 does not stop with the onboard computer, and its own
  failsafe answers a computer gone silent. Now the drone hovers on its last setpoint for
  up to 30 s and flies on once PX4 is heard again; no leg, photo or decision times out
  for the wait. With the simulation paused on purpose for 15 s twice in each of three
  flights, it flew on every time and landed where it took off. Paused for 40 s, it
  still lands where it is.
- **A leg that does not get there.** A leg 30 s past its time means something keeps the
  drone from getting there. Once, in an early townhouse flight, it had flown into the
  corner of a roof and sat on it, and it was landed there. Now it holds where it is, as
  for the pilot, then goes back the way it came, along the unfinished leg first, and
  lands where it took off. With a leg timed out on purpose halfway along in three
  flights of the owner's house, twice over its roof, it held a minute and came back 46 m
  to 97 m, never more than 0.8 m off the way it had flown in, and landed within 0.35 m of
  the takeoff point. A leg of the way back that times out still lands where it is.
- **The cost of evidence.** A Gazebo flight takes about 10 minutes and the virtual
  machine sometimes stalls, so every finding takes several flights.

A low battery and a sudden drop of its charge are handled in simulation since
2026-12-25: the drone goes home with 15% left, or, when a fault takes the charge for that,
stops and comes down at the soonest place found good from the air
([the design and its flights](docs/designs/sudden-battery-drop.md)). M4 goes on with a lost
link and lost localization, wind, the light (low sun, backlight, shade, overcast), and
depth noise measured on real data and the way home under it; before the real flights, also
safe landing spots and real-time braking. The dates are in the [roadmap](docs/PLAN.md) section 13.

The [bilingual guide](docs/GETTING_STARTED.md#project-status) explains the evidence
behind these results and how to reproduce or diagnose them. The
[detailed roadmap](docs/PLAN.md), [development notes](docs/DEV_SETUP.md),
[obstacle-avoidance design](docs/OBSTACLE_AVOIDANCE.md),
[designs for individual changes](docs/designs/), and
[research reports](docs/references/README.md) are in English.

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
of the gap) passes offline, and 2 flights of 3 in Gazebo (2026-12-20): in the third the
spruce's shadow in a clean gutter was taken for debris. This section follows the hardest scene Wukong can take on
as that changes.

**Simulation-stage software.** These results cover the test scenes and sensor
assumptions described in the guide. They do not establish readiness for
autonomous flights around real houses.

## 中文

Wukong 探索如何让无人机理解一句自然语言指令，找到房屋、测绘屋檐、逐段拍摄水槽，
并在返航降落后生成本地报告。PX4 负责飞行控制，ROS 2 运行感知和任务逻辑，Gazebo
提供测试环境。大模型（默认 Claude，可以切换）解读指令、从照片判断房屋类型，并判断
水槽状况。可飞范围由机载几何计算和航线检查决定。

### 当前进度

截至 **2026-12-18**，Wukong 只在仿真中运行。[路线图](docs/PLAN.md)中的里程碑：

| 里程碑 | 状态 |
|---|---|
| M0 开发环境 | 完成 |
| M1 一句话到报告，全程无人干预 | 完成（2026-11-20） |
| M2 简单房屋的水槽 | 完成（2026-11-20） |
| M3 复杂房屋：两层、车库和门廊、联排 | 完成（2026-11-24） |
| M4 感知与安全：树木、近邻、场地先验、异常处理、光照 | 进行中（2026-11-25 起），计划 2027-03-31 完成 |
| M6–M7 真机准备，然后在业主的房子上实飞 | 未开始，计划 2027-06-30 和 2027-08-31 完成 |
| M5 通用巡检：由模型找出要检查的东西，不限于水槽 | 未开始；排在 M7 之后，先让水槽任务真机跑通 |
| M8 扩展 | 未开始 |

仿真中现在能做到：

- **全程无人干预完成任务。** 收到一句自然语言指令后，无人机起飞、找到房子、测绘、
  逐段拍水槽、降落，写出报告：哪些段需要清理，哪些段无法检查以及原因。
- **房屋类型。** 多层屋面、带车库和门廊的独立屋；联排房屋只检查目标户，户界从照片中
  读出。
- **看到槽底。** 用云台相机从上方逐段拍水槽，槽沿以下的湿叶和泥沙也能拍到。树的余量
  或墙角让一段水槽从上方哪里都拍不到时，分段会绕开这一段来排，让照片尽量往里多拍一些。
  没看清的段报告为"部分检查"或"未检查"，绝不报"干净"。
- **安全靠几何。** 前视和下视两个深度相机给场地建图。无人机只飞相机确认为空的空间，
  离建筑 2 米、离树 3 米（光枝树冠 4.5 米），不离开业主的地块，每个计划飞之前都要
  通过检查。没有安全路线、或某个航段飞不到时，先悬停等飞手接管，之后沿原路飞回，在起飞点
  降落。
- **场地先验。** 起飞前从公开的机载激光雷达数据取得建筑和树木的高度。它只增加谨慎：
  飞行中用实测把它对齐，避开它显示的东西；报告有积雪就不起飞。先验显示有建筑、无人机
  却当成了树的地方，无人机会拍下来问模型那是什么。
- **AI 引擎可切换。** 默认用 Claude，已有 Gemini 适配；换上的引擎必须先通过一组检查
  用例才能飞。Claude 117 个用例全部答对且及时；还没有通过的 Gemini 模型（一个太慢，
  一个错得太多）。
- **测试。** 15 个公开测试场景，每个都按真值评分；每次飞行的决策都能离线重放。其中
  15 个都在 Gazebo 中通过过，有的并非每次都过（联排、`tree_corner`、`two_storey_below_lip`）。仿真器现在把太阳的阴影画得更细
  （2026-12-15）：背阴处槽沿的影子以前被画成台阶和斑点、被当成泥沙，现在很少了。
  `tree_corner`（云杉旁、隔着窄缝对着邻居的水槽）在 2026-12-16 第一次通过（3 次飞行中
  1 次）：门廊的水槽不再沿着云杉树冠的轮廓被延长——相机其实已经从那里看穿到了墙，报告里
  不再有不存在的水槽；回家的原路进了后来才看到的东西的余量时，测绘也不再一张照片不拍就
  结束。它对着邻居的西侧水槽，不再被不是树的东西挡住俯拍视点（2026-12-17）；无人机正好
  停在树的余量边缘时，也能找到接着飞的路（曾有一次找不到，9 段没有检查）。
  2026-12-20 起三次飞行通过两次，没通过的原因是云杉的影子（见 docs/PLAN.md 第 10 节）。
- **决策靠 AI，安全靠几何：先定目标房屋的轮廓**（2026-12-18）。飞行的顺序由此改变：
  靠近之前，无人机先爬升到整栋房子能装进照相机画面的高度，由模型像操作员那样在这张照片上
  标出目标房屋的屋顶轮廓，再由深度相机核对。离线测量：给模型看 13 个独栋场景从 30 米和
  45 米俯拍的照片，52 次标注全部落在真值 0.5 米以内（多数在 0.2 米以内），没有一次圈到
  邻居的屋顶。并且已经在 Gazebo 的一个场景里飞过：无人机爬升到 30 米，垂直向下拍照，由
  模型标注；四次飞行中，标注在照片上与真值相差 0.17 到 0.43 米。轮廓随飞行保存，
  测绘之后每个角点再按深度相机测到的屋顶定高度（2026-12-19）：三次飞行中，轮廓在无人机的
  地图上都落在真实屋顶的 0.5 米以内。测绘现在从第一站起就绕着这个轮廓飞，而不再绕着
  当时看到的那部分房屋；轮廓上没有测到的地方写进报告。随后的三次飞行中，没有一个测绘站点
  中途放弃（之前三次分别是 4、2、3 个），漏了而报告没说的水槽不超过 0.3 米。照片现在也按轮廓规划
  （2026-12-20）：水槽正前方没有可用的位置时，无人机沿屋檐方向挪开，从旁边拍。在最难的场景
  `tree_corner` 的云杉旁飞了三次，能拍到的水槽全部拍到，三次通过两次；另一次把树影当成了
  杂物，真实照片上是否也会这样，先测了再决定怎么处理。联排中的一户从正上方标不出来，因为屋顶上看不出户与户的
  分界；仿真场景的屋顶是纯红色、地面是纯色，真实照片的结果会差一些。
  `sim/outline_check.py` 可以对任何模型重做这项测量。

**当前重点：业主自己的房子。** 根据当地公开激光雷达数据建的业主房屋私有场景，是真正的
目标，也是迄今最难的场景：两条长边都紧挨邻居，陡峭的屋面朝邻居倾斜，后面是树林，后院
还有一个凉亭。最近三次完整飞行（每次都故意让整个仿真暂停两次，见下）都飞完了全程，
报告的 26 到 29 段中有 22 段正确（6 或 7 个问题），每次都回到起飞点。更早有两次飞行，
邻居的墙被当成了光枝树冠，无人机在房子后面悬停；现在遇到这样的地方，无人机会拍下来问
模型那是什么（见下）。
从车道起飞时一开始只看得到房子的一个角，概览照片现在不会再背对房子。
随着测到的场地越来越多，场地先验会重新对齐，余量也跟着移动；现在它不会再封住沿已经飞过
的路线回家的路。回到车道上方后，无人机现在先停稳再交给 PX4 降落：以前以 3 米/秒水平飞回时，
它被降落在 2 米开外，离车道旁的树只有 1.9 米。仍然困难的地方：

- **角落里的水槽。** 两翼之间角落里和凉亭上的水槽太短，无人机测不成屋檐，报告就把它们
  漏掉了。现在屋面低边上剩下的部分会测成短屋檐并拍照，仍然太短或断开的部分在报告里写明
  未检查，以及在哪一侧、多高。角落两端还有一些漏拍。两翼相距 2 米时，夹在两翼之间、比
  它们低的那条屋檐，测量时会断成不到一米的几段：每个屋面格子的坡向是在比这条缝更宽的
  范围内拟合的，把两侧翼的屋面也算了进去。现在角落里的格子按屋面往哪一侧下降来定朝向。
  落叶还拍不到，另有两个原因：一棵云杉的安全范围挡住了朝屋脊方向的空间，缝上方的测绘站
  就被放弃；量出的屋檐在伸到翼屋檐下面之前就断了。现在这样的测绘站会沿屋檐挪动最多 2 米；
  水槽伸到更高屋面边缘下面时，照片会拍过那条更高屋檐线 0.7 米。连续三次飞行中这条水槽都
  从上方拍到了，判断需要清理，没有漏拍；最近三次飞行中也没有漏拍。
- **起飞点旁的雨篷。** 前门上方的雨篷高 2.7 米，在房子山墙端的下方，任何一次测绘扫描都
  没看到它，里面有落叶的水槽从来没被检查过。现在起飞后在起飞点上方环视时下视相机看到的
  部分也用来测量，去拍照的路线也能从更高处绕过一棵高树；有三次飞行它都拍到了，判断
  需要清理，但每次都有 0.5 到 0.75 米不在照片里，其中一次那里有落叶。它开头的 2.8 米
  从上方哪里都拍不到，而水槽是等分成段的，伸过这一截的那一整段都被跳过。现在分段绕开
  这一截来排：之后两次飞行中，一次没有漏拍；另一次它的屋檐只测出 2 米长。
- **紧挨邻居的长水槽。** 西北翼的长边有 17.5 米，离邻居 2.3 米，前角有一棵云杉。外侧
  容不下无人机，这段屋面只能从上方看到，而且常常只看到一部分：量出的屋檐从 5 米到 14 米
  不等，24 次飞行中有 12 次，这条水槽最多有 12 米没出现在报告里。现在屋面没看到、而场地
  先验在那里有房子且边缘与屋檐同高时，屋檐按先验延续下去：能拍的拍，拍不到的写明未检查。
  最近三次飞行中整条水槽都在报告里，每一段都对，量出的屋檐长 10.1 到 14.4 米。
- **困在余量里。** 有一次在房子后部，一段从侧面看到的邻居屋檐被当成了光枝树冠，它的
  4.5 米余量封住了所有去路和回家的路。无人机悬停一分钟后原地降落，落在了房子的屋顶上。
  现在悬停无人接管时，无人机沿飞来的原路（都是已经飞过的航段）飞回，在起飞点降落。在业主
  房子的飞行中故意在三个位置让它悬停（其中一处在屋顶上方），每次都落在离起飞点 0.5 米以内。
  它为什么会被困，见下一条。
- **分辨屋顶和树。** 这类手写规则从 2026-12-04 起冻结：它们适合仿真里的方块树，不适合
  真实深度相机的噪声。邻居的屋顶只看到一部分时，场地先验里有这栋房子，但对齐可能偏了
  将近一米；只要测到的一部分屋顶和先验给出的高度相符，这一块就按那栋建筑处理。以前
  有一次，这样的一块让测绘没拍照就结束了。只从侧面看到墙、一点屋顶都没看到的邻居房子，
  先验没有可以比对的东西，仍被当成光枝树冠：它在很多次飞行中让无人机少了一个测绘站点，
  还有两次因此悬停。现在无人机把云台相机对准这样的几块，在照片上圈出来，问模型那是
  什么。模型说是建筑、而且一块整体落在先验的那栋建筑上时，它按建筑保持 2 米；模型若把
  树说成建筑，这棵树也还得整体落在那栋建筑上才算数。在业主房子上，用上它的 17 次飞行共问了
  模型 61 次，每次飞行一到六次（邻居的墙、屋檐和棚屋，以及自家屋顶的边缘），模型每次都
  答对。按回放，曾因这样的一块少了测绘站点、又能按原样回放的 8 次飞行中，有 6 次能保住
  站点，悬停的那次也在其中；只在途中深度帧里看到的部分、离得较远的单独一小块，还不会拿去
  问模型。没有场地先验时，扫描测到屋顶的邻居房子代替先验里的建筑（2026-12-15）：在
  `tree_corner` 上，云杉旁邻居墙的一块曾被并进云杉的树冠，离线时让房子西侧水槽有 0.9 米
  始终拍不到。现在拿去问模型，答案是建筑；离线时这个场景的规划不再有问题，三次飞行共问了
  模型 8 次，全部答对，没有再因为这样的碎块丢掉什么。离开这些建筑，零碎看到的山墙仍会被
  当成光枝树冠，山墙端会被当成屋檐，代价是少一个测绘站点或错一段；
  有一次房子自己屋顶的西端被当成了树冠，西北水槽完全没找到。
- **虚拟机卡顿。** 虚拟机偶尔会卡住，整个仿真（包括 PX4）停下几秒。以前 1 秒收不到 PX4
  的消息，无人机就原地降落：保留的 418 次飞行中有 27 次因此中途结束，有一次落在了房子的
  屋顶上。真机上 PX4 不会跟着机载电脑一起停下，机载电脑没了声音由 PX4 自己的失效保护处置。
  现在无人机在最后的设定点悬停，最多等 30 秒，一收到 PX4 的消息就继续飞；等待的时间不算进
  任何航段、照片或决策的超时。三次飞行中每次故意让仿真暂停两次、每次 15 秒，它每次都继续
  飞完，并在起飞点降落。暂停 40 秒时，它仍然原地降落。
- **航段飞不到。** 一个航段超出预计时间 30 秒还没飞到，说明有东西挡住了无人机。早期一次
  联排房屋的飞行中，它飞进了一处屋顶的角上，停在那里，随后就在那里降落。现在它原地悬停
  （和等飞手接管时一样），之后沿原路飞回，先退回这个没飞完的航段，在起飞点降落。在业主
  房子的三次飞行中故意让一个航段飞到一半时超时（其中两次在屋顶上方），它每次悬停一分钟后
  飞回 46 到 97 米，离飞来时的路线从未超过 0.8 米，落在离起飞点 0.35 米以内。返程中的航段
  超时，仍然原地降落。
- **验证成本。** Gazebo 每次飞行约 10 分钟，虚拟机偶尔卡顿，每个发现都要飞好几次。

之后 M4 还有：低电量、通信中断和定位丢失、风、光照（低角度阳光、逆光、阴影、阴天），
以及在真实数据上测量深度噪声和带噪声的回家路线；真机飞行之前还要有安全降落点和实时制动。
日期见[路线图](docs/PLAN.md)第 13 节。

[双语上手指南](docs/GETTING_STARTED.md#项目进度)说明这些结果如何验证、复现和排查。
更多细节见[路线图](docs/PLAN.md)、[开发环境说明](docs/DEV_SETUP.md)、
[避障设计](docs/OBSTACLE_AVOIDANCE.md)、[各项改动的设计](docs/designs/)和
[技术调研报告](docs/references/README.md)（英文）。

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
离每根树枝 3 米以外。2026-12-07 换成三张概览照后重飞：12 段全对。`tree_corner`（邻居隔 3.5 米，缝隙前有一棵云杉）离线已能通过，在
Gazebo 中三次通过两次（2026-12-20）：另一次把落在干净水槽里的云杉影子当成了杂物。本节会随着 Wukong 能应对的最复杂场景更新。

**当前处于仿真阶段。** 已有结果适用于指南所述的场景和传感器假设，不能作为真机
在住宅周边自主飞行的依据。

## License · 许可证

Copyright 2026 Yue Zhang. [Apache License 2.0](LICENSE).

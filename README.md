# Wukong 悟空

**An open-source drone autonomy project, starting with gutter inspection.**
**一个从屋檐水槽巡检起步的开源无人机自主工作项目。**

[English](#english) · [中文](#中文)

## English

Wukong explores how a drone can take a plain-language request, find a house,
survey its roofline, photograph each gutter section, and return with a local
report. PX4 flies the vehicle, ROS 2 runs perception and mission logic, and
Gazebo provides the test environment. Claude interprets requests, classifies
houses from a photo, and judges gutter images. Onboard geometry and flight
checks govern where the vehicle can go.

### Run your first simulation

Follow the [bilingual setup guide](docs/GETTING_STARTED.md#english) to install
the Ubuntu 24.04 toolchain. From the repository root, open two terminals.

**Terminal 1 · Start PX4, Gazebo and the ROS 2 bridge**

```bash
SCENARIO=basic ./scripts/sim.sh
```

**Terminal 2 · Run a mission after Terminal 1 prints `PX4 logger restarted`**

```bash
source scripts/env.sh
ros2 run wukong_mission run_task --offline --scenario basic "Check all the gutters"
```

After landing, open the `report.md` path printed by the task. The run needs no
Claude API key. Offline mode uses a scripted request and simulation truth for
house classification, and leaves photo verdicts unjudged. The guide explains
how to run the full Claude-backed mission and score its report.

### Where the project stands

As of **2026-12-01**, the simulation can run the inspection loop on detached
houses and townhouse rows. M4 obstacle avoidance is in progress. The default
simulation uses a **10 m depth cutoff**, about what a real stereo camera gives
on leaves, and limits survey and photo travel to space observed free. Every
scenario has passed in Gazebo at that cutoff, but townhouse rows are not yet
reliable there: each passed 4 of its last 6 runs. Those failures have been fixed
since (the way home, an end unit judged a middle unit from the photo, a close-up
judged on the neighbour's debris), but for one simulator flake; `row_middle` also
skipped its far low ring for the slopes once in 8 runs, still open. At the
earlier 18.5 m cutoff all six scenarios pass. Two tree scenes, added on 2026-12-01,
do not pass yet: they measure where the current flight logic fails with trees
against the house. Individual failures are
documented in the roadmap. Reading the correct unit boundary from a photo is a
separate open problem.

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

### 第一次运行仿真

按[双语上手指南](docs/GETTING_STARTED.md#中文)安装 Ubuntu 24.04 开发环境。
在仓库根目录打开两个终端。

**终端 1 · 启动 PX4、Gazebo 和 ROS 2 桥接**

```bash
SCENARIO=basic ./scripts/sim.sh
```

**终端 2 · 终端 1 出现 `PX4 logger restarted` 后运行任务**

```bash
source scripts/env.sh
ros2 run wukong_mission run_task --offline --scenario basic "检查这栋房子的所有水槽"
```

降落后打开任务打印的 `report.md` 路径。离线模式无需 Claude API 密钥，任务请求由
本地脚本生成，房屋类型使用仿真真值，照片保留为未判断。完整的 Claude 巡检和报告
评分方法见上手指南。

### 当前进度

截至 **2026-12-01**，仿真已能在独立屋和联排房屋场景中执行巡检闭环，M4 避障仍在
开发。仿真默认使用 **10 米深度截断值**（接近真实双目相机对树叶的有效距离），测绘和
拍摄航段只进入已观测为空的空间。每个场景都在这个距离下的 Gazebo 中通过过，但联排
还不稳定，最近 6 次中各通过 4 次。这些失败除一次仿真偶发故障外都已修复（回家路线；
照片把端户判成中间户；近照按邻居家的杂物做了判断）；`row_middle` 另有 8 次中 1 次因
坡度跳过远侧低圈，仍未解决。在之前的 18.5 米下六个
场景全部通过。2026-12-01 新增的两个树木场景还不能通过：它们用来测出现有飞行逻辑在
树木贴近房屋时哪里失败。单次失败记录见
路线图。如何从照片准确判断目标户的户界，
是另一项仍在解决的问题。

[双语上手指南](docs/GETTING_STARTED.md#项目进度)说明这些结果如何验证、复现和排查。
更多细节见[路线图](docs/PLAN.md)、[开发环境说明](docs/DEV_SETUP.md)和
[避障设计](docs/OBSTACLE_AVOIDANCE.md)。

**当前处于仿真阶段。** 已有结果适用于指南所述的场景和传感器假设，不能作为真机
在住宅周边自主飞行的依据。

## License · 许可证

Copyright 2026 Yue Zhang. [Apache License 2.0](LICENSE).

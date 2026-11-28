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

As of **2026-11-28**, the simulation can run the inspection loop on detached
houses and townhouse rows. M4 obstacle avoidance is in progress. The default
simulation uses an **18.5 m depth cutoff** and limits survey and photo travel
to space observed free. Latest retained runs at that cutoff passed all six
scenarios across two batches, with individual failures documented. In the
**10 m offline raycast tests**, four detached-house scenarios passed and both
townhouse scenarios failed. At that range the roof ridge can fall out of
view from both sides, splitting one row into two apparent buildings. Reading
the correct unit boundary from a photo is a separate open problem.

The [bilingual guide](docs/GETTING_STARTED.md#project-status) explains the
evidence behind these results and how to reproduce or diagnose them. The
[detailed roadmap](docs/PLAN.md), [development notes](docs/DEV_SETUP.md), and
[obstacle-avoidance design](docs/OBSTACLE_AVOIDANCE.md) are primarily in Chinese.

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

截至 **2026-11-28**，仿真已能在独立屋和联排房屋场景中执行巡检闭环，M4 避障仍在
开发。仿真默认使用 **18.5 米深度截断值**，测绘和拍摄航段只进入已观测为空的空间。
最近保留的两批 Gazebo 回归合计覆盖六个通过的场景，期间也有单次失败记录。
**10 米离线射线仿真**中，四个独立屋场景通过，两个联排场景失败。这个距离下，
从联排两侧都可能看不到屋脊，导致同一排房屋被拆成两个建筑。如何从照片准确判断目标户
的户界，是另一项仍在解决的问题。

[双语上手指南](docs/GETTING_STARTED.md#项目进度)说明这些结果如何验证、复现和排查。
更多细节见[路线图](docs/PLAN.md)、[开发环境说明](docs/DEV_SETUP.md)和
[避障设计](docs/OBSTACLE_AVOIDANCE.md)。

**当前处于仿真阶段。** 已有结果适用于指南所述的场景和传感器假设，不能作为真机
在住宅周边自主飞行的依据。

## License · 许可证

Copyright 2026 Yue Zhang. [Apache License 2.0](LICENSE).

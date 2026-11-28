# 开发环境搭建 (Development Setup)

本文档对应 [PLAN.md](PLAN.md) 的 M0 阶段：在 Ubuntu 虚拟机里搭好 PX4 仿真、
Gazebo 和 ROS 2，并让三者连通。第一次使用请先看[双语上手指南](GETTING_STARTED.md)。

For installation, your first flight, and current test results, start with the
[bilingual getting-started guide](GETTING_STARTED.md#english).

## 1. 版本

| 组件 | 版本 | 说明 |
|---|---|---|
| Ubuntu | 24.04 LTS（ARM64） | VMware Fusion 虚拟机，宿主机为 MacBook Air M2 |
| ROS 2 | Jazzy | 与 Ubuntu 24.04 配套的 LTS 版本 |
| Gazebo | Harmonic | PX4 与 ROS 2 Jazzy 共同支持的版本 |
| PX4 | v1.17.0 | 本项目锁定版本 |
| px4_msgs | `release/1.17` | 必须与 PX4 版本对应 |
| Micro XRCE-DDS Agent | v2.4.3 | PX4 v1.17 不兼容 v3.x |

所有版本号集中写在 [scripts/versions.env](../scripts/versions.env) 和
[wukong.repos](../wukong.repos)，升级时只改这两个文件。

## 2. 目录布局

```
~/wip/
├── wukong/                     本仓库，同时也是 colcon 工作空间
│   ├── src/                    Wukong 自己的 ROS 2 功能包
│   │   └── third_party/        由 wukong.repos 导入的 px4_msgs 等（不提交）
│   ├── build/ install/ log/    colcon 产物（不提交）
│   └── scripts/
└── wukong_deps/                第三方源码，放在仓库之外
    ├── PX4-Autopilot/
    └── Micro-XRCE-DDS-Agent/
```

## 3. 虚拟机准备

开始之前，在 VMware Fusion 的虚拟机设置里确认：

- **显示器 → 加速 3D 图形**：打开。Gazebo 需要 OpenGL 3.3 以上。
- **处理器**：M2 有 8 个核心，可以给虚拟机 6 个，编译会快不少（当前是 4 个）。
- **内存**：保持 12GB 左右即可。
- **磁盘**：至少留出 30GB 空间。PX4 源码加编译产物大约 10GB。

## 4. 安装步骤

每一步都可以重复执行。中途失败的话，修好问题后重跑当前这一步就行。

```bash
cd ~/wip/wukong

# 1. ROS 2 Jazzy、ros_gz 和开发工具（约 15 分钟）
./scripts/setup/01_ros2.sh

# 2. PX4 源码、PX4 依赖（含 Gazebo Harmonic）、编译 SITL（约 30–60 分钟）
./scripts/setup/02_px4.sh
#    完成后注销并重新登录一次

# 3. Micro XRCE-DDS Agent（约 10 分钟）
./scripts/setup/03_xrce_agent.sh

# 4. 导入 px4_msgs / px4_ros_com，编译工作空间，并把 env.sh 加入 ~/.bashrc
./scripts/setup/04_workspace.sh

# 5. 任务层的 Python 包（Claude API SDK），装在 ~/.local
./scripts/setup/05_python_deps.sh

# 打开一个新终端后自检
./scripts/check_env.sh
```

`04_workspace.sh` 会在 `~/.bashrc` 中加入一行 `source .../scripts/env.sh`。
这个文件负责加载 ROS 2 和本仓库的工作空间，把 ROS 2 节点发现限制在本机，
并让 Gazebo 的界面走 XWayland。

## 5. 连通性测试

打开两个终端。

**终端 1：一条命令启动仿真**

```bash
./scripts/sim.sh                   # 带相机的 x500 + 房屋世界，带 Gazebo 界面
HEADLESS=1 ./scripts/sim.sh        # 无界面，省 CPU
./scripts/sim.sh gz_x500           # 不带相机的机型
WORLD=default ./scripts/sim.sh     # PX4 自带的空世界
```

`sim.sh` 会依次启动 XRCE-DDS Agent、PX4 SITL + Gazebo，机型带相机时还会启动
相机桥，把图像发到 ROS 2 话题 `/camera/image_raw`。出现 `pxh>` 提示符后，就可以
在这里输入 PX4 命令。按 Ctrl+C 或输入 `shutdown`，会把所有进程停掉。日志在
`log/sim/`。

仿真世界 `wukong_house` 在 [sim/worlds/](../sim/worlds/)，起飞点以北 15 米有一栋
房屋，南侧水槽里有落叶，北侧水槽是干净的。PX4 只从自己的目录加载世界文件，
`sim.sh` 会把本仓库的世界文件链接过去。

**相机需要显示器**：VMware 里用的 ogre1 渲染引擎只能通过 X 显示器（GLX）渲染，
即使 `HEADLESS=1` 也一样。在桌面的终端里运行没有问题；通过 SSH 或在没有
`DISPLAY` 的环境中运行时，Gazebo 会报 `Unable to open display` 并崩溃。这种情况
下先设置 `export DISPLAY=:0`（需要桌面已登录），或者改用不带相机的 `gz_x500`。
桌面是 GNOME Wayland 时，`:0` 是 Xwayland，还要指定它的授权文件，否则仍然报
`Unable to open display`：
`export XAUTHORITY=$(ls /run/user/$(id -u)/.mutter-Xwaylandauth.* | head -1)`。

**终端 2：ROS 2**

```bash
ros2 topic list | grep fmu                          # 应列出约 65 个 /fmu/in/... 和 /fmu/out/... 话题
ros2 topic echo /fmu/out/vehicle_status_v1 --once
ros2 run px4_ros_com offboard_control               # 解锁，起飞到 5 米高度悬停
```

`pxh>` 提示符只在启动完成时打印一次，很快会被后续日志推上去，但 shell 一直在
等待输入。按一下回车就能看到新的提示符。也可以从任意终端用
`./scripts/px4cmd.sh <命令>` 发送 PX4 命令，例如
`./scripts/px4cmd.sh commander land`，效果与在 `pxh>` 中输入相同。

如果无人机起飞并悬停（`/fmu/out/vehicle_local_position_v1` 的 `z` 约为 -5，
NED 坐标系中负值表示向上），就说明 PX4、Gazebo、ROS 2 三者已经连通。之后可以
在 `pxh>` 中输入 `commander land` 让它降落。

## 6. 用 Wukong 自己的节点飞一次

`wukong_flight` 功能包的 `fly_mission` 节点完成起飞、按航点飞行、降落，结束后
自动退出。仿真启动后，在终端 2 中：

```bash
colcon build --symlink-install --packages-select wukong_flight   # 第一次或改动 setup.py 后

ros2 run wukong_flight fly_mission                    # 起飞到 5 米，向北飞 5 米，降落
ros2 run wukong_flight fly_mission --ros-args \
    --params-file install/wukong_flight/share/wukong_flight/config/square.yaml   # 飞一个 10 米正方形
ros2 run wukong_flight fly_mission --ros-args -p waypoints:="[20.0, 0.0, 8.0]"   # 自定义航点
```

航点是“北、东、高度”三个数一组，单位米，相对起飞点。正常结束时退出码为 0。

- 飞行中按 **Ctrl+C**：先刹车悬停，再自动降落，落地后退出。再按一次立即退出，
  由 PX4 的失效保护接管。
- 飞行中在 `pxh>` 里切换模式（例如 `commander mode auto:loiter`），节点会认为有人接管，
  立即停止发指令并退出。降落阶段同样如此：PX4 进入降落模式后再被切走，节点不会切回去；
  PX4 10 秒内没有进入降落模式时，节点也不再请求，交给 PX4 的失效保护。

可以连续运行多次，不需要重启仿真。每次都以当前所在位置为起飞点。

> **关于 `NAV_DLL_ACT`**：PX4 v1.17 的 `gz_x500` 机型把 `NAV_DLL_ACT`（数据链
> 丢失时的动作）设为 2（返航）。这样一来，没有 MAVLink 地面站（如 QGroundControl）
> 时，PX4 会报 `Preflight Fail: No connection to the GCS` 并拒绝解锁。仿真中
> 由 ROS 2 节点控制飞行，所以 `sim.sh` 在 PX4 启动后把它改为 0。这个参数必须在
> 启动后设置：用 `PX4_PARAM_NAV_DLL_ACT=0` 环境变量在启动时设置不会生效。
> **这一设置只用于仿真，真机必须保留数据链丢失保护。**

## 7. 用一句话完成任务（M1 历史入口）

本节记录 M1 的固定房屋演示。第一次试飞建议使用[当前的 `basic` 场景流程](GETTING_STARTED.md#中文)。

`wukong_mission` 功能包的 `run_task` 把一句话交给 Claude 规划成技能序列，飞完后
汇总照片判断结果。先把 Claude API 密钥写进仓库根目录的 `.env`（参考
`.env.example`，`.env` 不会被提交）：

```bash
ANTHROPIC_API_KEY=sk-ant-...
```

仿真启动后，在终端 2 中：

```bash
colcon build --symlink-install            # 第一次需要编译 wukong_mission

ros2 run wukong_mission run_task "帮我检查一下面前这栋房子的水槽，需要清理的地方拍照片给我"
ros2 run wukong_mission run_task --offline "任意一句话"   # 不联网：固定计划 + 不判断照片
```

一次任务的过程：

1. 读取无人机当前位置。
2. **在地面上规划**：Claude 根据地图（[sim_house.yaml](../src/wukong_mission/config/sim_house.yaml)）
   把这句话变成技能序列。计划必须通过飞行前检查（高度、距离、与房屋保持 2 米
   以上），不通过就把错误反馈给 Claude 重试一次，仍不通过就**不起飞**。
3. **飞行**：按计划执行。每拍一张照片，就在后台线程里交给 Claude 判断，飞行
   不等待结果。
4. 降落后等待判断结果，写出报告。

照片和报告在 `log/missions/<时间>/`（`report.md` 给人看，`report.json` 给程序用）。
`log/` 不会被提交。

技能有：起飞、飞到某点（可以指定朝向某个点）、悬停、拍照、返航降落、原地降落。
飞行速度限制在 3 m/s。网络或 API 出错时：规划阶段出错就不起飞；判断阶段出错，
报告里这张照片标为“未判断”，飞行不受影响。

## 8. 检查不同房屋的水槽（M2）

M2 中无人机只知道房屋的大概位置。它在那附近找到房屋，绕房屋扫描深度，算出房屋
轮廓和屋檐线，再沿屋檐逐段拍照，每段照片单独交给 Claude 判断。从 2026-11-25 起，
M2 的场景和 M3 走同一个流程（第 9 节），只是用大概位置代替“最近的建筑”；原来起飞前
就排好整圈扫描航线的 M2 流程不再使用。

**仿真场景**在 [sim/scenarios/](../sim/scenarios/)，每个 YAML 文件描述一栋房屋：
位置、尺寸、朝向、屋顶坡度，以及每段水槽的状态（`clean` 干净、`leaves` 有落叶、
`blocked` 堵塞）。启动时 `sim.sh` 会生成三样东西，放在 `sim/generated/<场景>/`
（不提交）：

- 仿真世界文件；
- `truth.json`：真值，用来给报告打分；
- `map.yaml`：给无人机的粗略地图，只有房屋的大概位置（有误差）和一个肯定能
  包住房屋的半径。

```bash
SCENARIO=basic ./scripts/sim.sh          # 终端 1；默认机型 x500_depth（带深度相机）

ros2 run wukong_mission run_task --scenario basic "检查这栋房子的水槽，告诉我哪几段需要清理"
python3 sim/evaluate.py log/missions/<时间>/report.json sim/generated/basic/truth.json
```

一次任务的过程：

1. Claude 只理解要检查哪栋房屋、哪几个方向的水槽，不负责坐标。
2. 在起飞点上方环视扫描，取伸进大概位置那个圆里、离圆心最近的建筑（圆一定包住房屋，
   邻居也可能伸进来）。有效深度距离内看不到时朝大概位置前进再看，但不进入那个圆和
   它外面的安全距离：看到房屋之前，整个圆柱是禁飞区。
3. 之后和 M3 一样：拍一张照片由 Claude 判断房屋类型，分高低两圈逐站扫描，用高度图
   识别屋檐，规划逐段拍照的视点（先试距屋檐 4.5 米、比水槽高 0.9 米，被挡住或进了
   禁飞区时再远一些、高一些）。房屋没看到的部分按地图给的最高高度禁飞。
4. 飞行中给出的新航点必须通过飞行前检查才会执行，检查不通过就按已经检查过的路线
   返航。
5. 每张照片按拍照时的位姿裁剪到对应的那一段（相邻段的部分调暗），再交给
   Claude 判断。裁剪框上沿在水槽上方 0.6 米、下沿在下方 0.9 米，留出高度估计的
   误差；上沿不能再高，否则会把转角后面更远的水槽也框进来。按位姿算出这一段不在
   画面里时，报“未检查”，不用整张照片代替。
6. 报告按段列出结果，`report.json` 里带每段实际判断的那一段的坐标。`evaluate.py`
   按位置把它和真值对应，逐段打分。

输出目录里还有 `survey_points.npy`（对齐后的扫描点云）、`scans.npz`（每次扫描单独
保存，对齐之前，带转换时用的位姿）、`registration.json`（每次扫描的航向修正）、
`eaves.json`（识别出的屋檐）和 `flight_frames.npz`（飞行中加入体素地图的深度帧：
成像时刻的位姿和每帧的一部分击中点），方便排查。`python3 sim/scan_replay.py
log/eval_m2/<时间>/<场景>` 用 `scans.npz` 重新测量屋檐并和真值比较，`--align
none,heading,truth` 分别是不对齐、按任务的方式对齐、按真实几何对齐（对齐能达到的
上限），`--errors` 列出每次扫描的真实位姿误差。日志里
`depth frames in flight` 一行说明取了多少帧、有多少帧因为得不到成像时刻的位姿没有用、
有几次扫描只能用请求时的位姿（这样的扫描只用于房屋形状，不作为“空”的证据）。

深度图像的时间戳用哪个时钟由 `run_task --depth-clock` 说明，不按时间戳猜：Gazebo 用
仿真时钟，也就是 SITL 中 PX4 的时钟（`px4`，默认）；真实相机的驱动用机载电脑的时钟
（`companion`），上真机时必须改。说错时日志里几乎每帧都是 “its stamp is seconds from
every pose sample”。

**关于高度**：PX4 的高度估计会随气压计漂移，在仿真中与真值相差可达约 0.45 米，
偶尔几秒内突然偏开（有一次飞机实际下沉了 0.9 米，自己没察觉）。飞行和拟合使用同一个
高度坐标系，但测屋檐和拍照不在同一时刻，中间的漂移会让水槽在照片里偏离预测的位置，
所以裁剪框上下都留了余量。`eaves.json` 里的 `ground_level` 是从点云中测得的地面高度，
和实际比较时要减去它。点云里没有地面（高度直方图里没有明显的峰，例如相机水平、
飞机在 6 米高处时，10 米以内看不到地面）时取起飞点的地面，即 0。

## 9. 复杂房屋（M3）

M3 的场景不告诉无人机房屋在哪里、是什么类型，地图里只有安全限制和搜索半径；
房屋类型（独立屋还是联排、几层、目标户的分界）由 Claude 看照片判断。`run_task`
会根据正在运行的仿真世界自动选择地图，不需要指定场景，命令和 M2 一样：

```bash
SCENARIO=two_storey ./scripts/sim.sh      # 两层独立屋，带车库和门廊
SCENARIO=row_middle ./scripts/sim.sh      # 五户联排，目标是中间户
SCENARIO=row_end ./scripts/sim.sh         # 四户联排，目标是端户（三面水槽）

ros2 run wukong_mission run_task "帮我检查一下旁边这栋房子所有的水槽，告诉我哪几段需要清理"
./scripts/eval_m2.sh two_storey row_end row_middle    # 批量打分
```

`evaluate.py` 分三项验收：每段的判断是否正确（照片里拍到的杂物都算，包括邻居家的）；
目标房屋的水槽有没有超过 0.5 米的一段没拍到；别人家的水槽有没有超过 0.5 米被拍进来
并判断。`eval_m2.sh` 同时运行 `sim/truth_pose.py` 记录飞机的真实位姿，打分时按真实
位姿核对每张照片的判断区域里实际是哪一段水槽，位置漂移会表现为漏拍或越界；单独运行
`evaluate.py` 时用 `--poses` 指定位姿文件，不指定就按报告声明的范围计算。

`--offline` 不联网时没有 Claude 判断房屋类型，改用仿真生成的真值
（`sim/generated/<场景>/truth.json`）代替，作用和离线时的假照片判断一样，只用于仿真。

一次任务的过程：

1. 在起飞点上方 6 米环视扫描，找出最近的建筑。有效深度距离（`geometry.DEPTH_RANGE`）
   以内没有建筑时，沿起飞前机头的朝向每次前进 3 米再扫描（最后一步可以短一些），
   直到看到建筑，或者扫描范围到达搜索半径。每一步扫过的空间必须在体素地图里确认为空
   （起飞点上方半径 3.5 米的竖直通道算作操作员确认的空），前方走廊里看到任何东西也
   不再前进。所以起飞前要把飞机朝着房屋放下；仿真里由场景的 `takeoff_facing_deg`
   决定（默认正北），`sim.sh` 按它放置飞机。
2. 对准房屋正面上离起飞点最近的位置（离两端至少 3 米），停稳后拍一张照片，画上
   每米一格的刻度尺和一条中线，由 Claude 判断是独立屋还是联排；联排还要读出中线所在
   那一户的分界。端户靠外的一端直接取整排的尽头。判断失败、读不出户界，或读出的
   那一户不是中线所在的那一户时，不检查，直接返航，报告里写明原因：否则会检查到
   邻居家的水槽。Claude 把握不大时照样按它的判断检查，报告的“Understood as”一行
   注明“Unsure what kind of house this is”，请用户核对（Gazebo 中没有门窗的山墙被
   判断对了，但把握不大，原来因此什么都不检查）。
   房屋比飞机低时，先沿起飞点上方的竖直通道下降，直到画面下沿落在房屋前方 1 米的
   地面上再拍，让整个正面从地面起都在画面里：从 6 米高俯视单层房屋时，墙只露出约
   0.5 米，Claude 判断的把握不大，于是不检查；下沿只到墙上离地 0.5 米处时，素墙被
   画面截断，也有一次判为把握不大。
   （照片比拍照请求晚几百毫秒到达，飞机还在转动时刻度尺会画偏，所以这张照片要像深度
   扫描一样等朝向误差在 1 度以内、静止 1 秒再拍。）
3. 逐站扫描：每扫描一次就重新估计建筑轮廓，只决定下一站。先在高处绕一圈，
   再降低绕一圈。联排只扫描目标户附近，需要时从屋顶上方越过。默认只飞体素地图
   确认为空的空间（M4 A 级，`SurveyConfig.seen_free_only`）；`run_task --fly-unseen`
   按 M3 的方式规划（房屋以外没看到的空间算作空），只用于对比。A 级只在起飞点上方
   竖直升降，其他地方的升降坡度不超过 20°（相机上下各看 29°，飞的时候看得到要去的
   地方），回家的路线也一样；附近没有缓坡所需的水平距离时（升降 6.7 米要 18 米），
   先回到起飞点上方升降，再飞过去，取两者中较短的一个。
4. 测绘扫描先相互对齐（`wukong_perception/register.py`）：PX4 的航向估计在 Gazebo 中
   每次扫描都差几度（刚起飞时约 -6 度），位置却准到约 0.1 米，所以每次扫描绕当时
   飞机的位置旋转，只允许很小的平移，对齐到其余扫描的墙、屋顶和地面上；日志里
   `scan(s) lined up` 一行给出修正的范围。然后用高度图识别所有楼层的屋檐，规划逐段拍照的航线（绕开一切看到的东西），
   拍照、判断、写报告。拍照前要离视点 0.2 米以内、速度连续 0.5 秒低于 0.15 m/s：
   判断照片的哪一部分要用拍照时的位姿来算，而水槽离画面底边只有约 6°，飞机还在下降
   或刹车时，水槽一端会出画面。屋檐两端多拍 0.3 米；较低屋顶的屋檐一端紧挨更高的楼体（车库接主楼墙）
   时多拍 1.2 米，因为扫描没对齐时，高墙在高度图里会盖到低屋面上，测得的屋檐会短
   约 1 米（扫描对齐后、甚至按真实位姿对齐时也短 1.1–1.4 米，所以这条规则保留）。联排沿长轴方向的水槽在共用墙外多拍 1.5 米：先问 Claude 照片里
   两户的分界在哪里，只判断目标户一侧；看不到分界时，只判断按读数属于目标户的部分。
   一张照片里看到的分界也约束同一条水槽的其他照片，完全在分界之外的段标为
   “邻居家，未检查”。

不用 Gazebo 也能检查逻辑：

```bash
python3 sim/perception_check.py two_storey     # 只检查屋檐识别
python3 sim/mission_check.py two_storey row_end                    # 整个任务
python3 sim/mission_check.py --heading-drift 4 two_storey           # 含航向估计误差
python3 sim/mission_check.py --fly-unseen row_end   # 按 M3 的方式规划，只用于对比
python3 sim/mission_check.py --steep-seen-free row_middle   # 测量坡度规则的代价
python3 sim/mission_check.py --depth-range 10 basic two_storey   # 10 米有效深度距离
```

`mission_check.py` 用光线投射代替深度相机，和飞行中一样沿每段航线每隔 1 米取一帧
深度加入体素地图（模拟边飞边建图），每个场景一两分钟。`--heading-drift 4` 让航向
估计一开始偏 4 度，之后逐次扫描在正负 4 度以内随机游走（Gazebo 中实测正负 2.5 度
左右，刚起飞时 -6 度）；`--drift` 是位置的随机游走（米）；`--no-register` 不对齐
扫描。Gazebo 中对应的是 `run_task --fly-unseen` 和 `FLY_UNSEEN=1 ./scripts/eval_m2.sh`。
每个场景的结果行给出扫描次数（其中 way check 几次）、飞行距离，以及竖直通道以外
超过 20° 的升降段数（应为 0，`-v` 列出每一段）。`--steep-seen-free` 只用于测量：
扫过的空间已在体素地图里确认为空时，升降不受坡度限制（包括竖直升降），尽管飞的时候
相机看不到；比较两次的飞行距离就是坡度规则的代价（`ExploreConfig.steep_seen_free`，
Gazebo 中没有对应的开关）。`--depth-range 10` 丢弃 10 米以外的深度读数（默认 18.5 米，
`geometry.DEPTH_RANGE`，也可以用环境变量 `WUKONG_DEPTH_RANGE` 设置），Gazebo 中对应
`DEPTH_RANGE=10 ./scripts/eval_m2.sh`。现在独立屋在 10 米下可以完成，联排还不行
（OBSTACLE_AVOIDANCE.md 第 8 节第 1 项）。

## 10. 常见问题

**Gazebo 三维视图一片灰色，看不到地面和无人机**

这是 VMware 3D 驱动跑 Gazebo 默认渲染引擎 ogre2 时的问题：只画得出背景色，
画不出任何物体。实测对比如下：

| 渲染方式 | 结果 | 界面 CPU 占用 |
|---|---|---|
| ogre2 + VMware 硬件加速 | 全灰 | — |
| ogre2 + 软件渲染（`LIBGL_ALWAYS_SOFTWARE=1`） | 正常 | 约 145% |
| ogre1 + 硬件加速 | 正常 | 约 10% |

因此 `sim.sh` 默认设置 `PX4_GZ_SIM_RENDER_ENGINE=ogre`。换到有独立显卡的机器
后，可以用 `PX4_GZ_SIM_RENDER_ENGINE=ogre2 ./scripts/sim.sh` 改回 ogre2。
M2 阶段加入相机传感器时，需要再验证 ogre1 下相机图像是否正常。

**Gazebo 窗口黑屏、崩溃，或报 OpenGL / ogre2 错误**

1. 运行 `glxinfo -B`，确认 OpenGL 版本在 3.3 以上，并且渲染器不是 `llvmpipe`。
2. 检查 `~/.profile` 里是否还有 `SVGA_VGPU10=0`。PX4 的安装脚本在 VMware 中
   会加上这一行，它会把 OpenGL 降到 2.1。`02_px4.sh` 会自动删掉它，删除后
   需要重新登录才生效。
3. 确认 VMware 的“加速 3D 图形”已经打开。
4. 实在不行，登录界面右下角选择 “Ubuntu on Xorg” 再试。

**`ros2 topic list` 里看不到 `/fmu/...` 话题**

- 确认 Agent 正在运行，端口为 8888。
- 确认当前终端已经加载了 `env.sh`：`echo $WUKONG_ROOT` 有输出。
- 确认 `px4_msgs` 的分支与 PX4 版本对应（见第 1 节）。两边对不上时，需要运行
  PX4 的消息转换节点，见 PX4 文档 *ROS 2 Message Translation Node*。

**colcon 编译 Python 包时报 setuptools 相关的警告或错误**

PX4 的安装脚本会用 pip 往 `~/.local` 安装一批 Python 包，其中可能包括较新的
setuptools，与 ROS 2 用 apt 安装的版本冲突。可以用
`pip list --user | grep -i setuptools` 检查；必要时执行
`pip uninstall --break-system-packages setuptools`，删掉用户目录里的那份。

**PX4 报 `gz_bridge: Task already running` 或 `failed to start and spawn model`**

上一次仿真的 Gazebo 服务器还在运行。`pgrep -af '^gz sim'` 查看，用
`pkill -f '^gz sim'` 结束后再启动。

**`run_task` 报 “no vehicle position from PX4”，但 PX4 话题都在**

PX4 的位置估计没有接受 GPS：航向没有对准，因为磁场被判为“受到干扰”。用
`./scripts/px4cmd.sh listener estimator_status_flags` 检查，`cs_yaw_align` 为
False、`cs_mag_field_disturbed` 为 True 就是这个问题。

原因是 PX4 会在飞行中学习磁力计偏置，并在上锁时保存。在同一个 PX4 上仿真飞行
几十次后，偏置漂到了 0.25 高斯，约为地磁场的一半，修正后的磁场强度明显偏小。
`sim.sh` 现在每次启动时把 `CAL_MAG0_*OFF` 清零，并关闭 `SENS_MAG_AUTOCAL`。
这只用于仿真，真机必须使用真实的磁力计校准。

**解锁被拒，PX4 报 `Preflight Fail: Battery unhealthy`**

这是 PX4 SITL 的问题，出现过两次，都在带深度相机的仿真运行约 10 分钟、飞过几次
之后。现象是 PX4 里所有按定时器运行的模块同时停止，模拟电池和 `load_mon` 都不再
发布消息；由数据驱动的模块（传感器、位置估计）照常运行。电池状态超过 5 秒没有
更新，PX4 就判定电池故障，拒绝解锁。

用 `./scripts/px4cmd.sh uorb top -1 battery_status cpuload` 检查：两者的
RATE 都是 0，就是这个问题。重启仿真即可。

还没有找到触发条件：空转超过 10 分钟、连续飞 4 次都没有复现。要查清原因，需要
用 gdb 附加到 PX4 进程，而这台虚拟机限制了 ptrace，必须用 sudo。
`scripts/eval_m2.sh` 每个场景都重新启动仿真，不受影响。

**任务中途报 `-> land (lost vehicle state)`，但 PX4 一切正常**

`run_task` 超过 0.5 秒收不到 PX4 的状态或位置消息，就认为失去了联系。M3 中出现过
一次：PX4 的日志显示飞机一直在 offboard 模式下正常悬停，是 `run_task` 这一侧暂时
没有收到消息，原因还没查清。现在的处理：

- 中断不到 1 秒：保持最后的设定点，恢复后继续飞。
- 超过 1 秒：请 PX4 原地降落，并持续重发降落指令，直到重新收到消息、确认已经落地
  上锁；60 秒仍无消息就结束任务，由 PX4 的失效保护处置。报告里写明飞行没有完成，
  没拍到的段标为“未检查”。
- 日志里的 `no fresh vehicle state: status ... position ... old` 记录了哪种消息停了
  多久，再出现时用它查原因。

**磁盘被 PX4 日志写满**

PX4 SITL 的启动脚本默认设置 `SDLOG_MODE=1`，意思是从启动开始记录日志，直到
第一次上锁。仿真启动后如果一直不起飞，日志就会一直写下去，速度约 1 GB/小时。
仿真曾经空转两天，写出了一个 44 GB 的 `.ulg` 文件。

现在 `sim.sh` 在 PX4 启动后把 `SDLOG_MODE` 改为 0，并重启 logger，只在解锁期间
记录日志，每次飞行约 10 MB。日志在
`$PX4_DIR/build/px4_sitl_default/rootfs/log/`，超过 5 GB 时 `sim.sh` 启动时会提醒。
可以随时整个删除。

不用仿真时记得关掉，`pgrep -af 'px4|gz sim'` 可以检查是否还有残留进程。

**在没有终端的环境里运行 PX4（脚本、CI）**

`make px4_sitl` 会启动交互式的 `pxh>` shell。没有终端时，它会在 EOF 上空转，
日志可以在几分钟内涨到几百 MB。`sim.sh` 检测到没有终端时，会自动改用
`px4 -d`（daemon 模式）。

**QGroundControl**

M0 阶段用 ROS 2 节点控制无人机，暂时用不到 QGroundControl。需要时建议装在
Mac 宿主机上，再通过 UDP 连到虚拟机里的 PX4 SITL。

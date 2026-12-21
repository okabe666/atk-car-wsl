# ATK-DNF103 小车 · WSL Ubuntu 版

## V2 · 先打开控制台，再选场景

已经部署过本项目的电脑：接好开发板，在 **WSL 的 Ubuntu-22.04** 中进入本工程的 Windows 挂载目录，运行 `bash ./start.sh`。脚本经 WSL 互操作使用 Windows Python 和 CH340，不用在 Linux 里寻找 COM12，也不需要启动虚拟机。首次部署仍要按下文安装依赖。

```bash
# 可选：在项目根目录执行一次；同名文件存在时不覆盖
ln -s -- "$PWD/start.sh" "$HOME/atk-car.sh"
# 此后在 Ubuntu-22.04 中任意目录执行
~/atk-car.sh
```

- 优先识别 CH340 的 COM12；无板时首页提示 PC 模式，`~/atk-car.sh --pc` 可显式无板启动。多个串口请先核实板子，必要时在 Windows 指定 `BOARD_SERIAL_PORT` 再运行 `car.cmd console`。
- 先看首页连接及地图状态。此时只开控制台和必要的桥接节点，不开 Gazebo。实板模式需真实握手、地图匹配和场景回执。选择仓库/赛车/环形后等待车模就绪再操作；**火灾巡检**按首页所选策略自动开始移动和计时起火。
- “停车”保留仿真；“退出仿真”结束当前场景并回首页。关闭整个控制台，或在另一个 Ubuntu-22.04 终端执行 `~/atk-car.sh stop` 释放会话。先退出再拔板；若断电导致串口桥退出，重新接板后再运行脚本。脚本为 WSL 设计，不是原生 Ubuntu 串口驱动。
- Windows 等价入口：`car.cmd console`、`car.cmd console --pc`。不带参数的 `car.cmd` 仍直启仓库，与下面的旧使用方式兼容。不要同时开两套会话。

### 侦察选路 V2

保留日常 13 站和逐段 A* 安全检查。应急阶段优先覆盖可见角度稀少的格子，在可达观测点间按避障、通道风险和转向代价建立连通图；固定出口为终点，用插入法和局部反转优化访问顺序。对前几段估计沿途视野，只执行第一个目标；发现新火情立即重算。预测不写入已查区域。确认已无收益时可省略驻留，低速下允许作废冗余目标并从当前位姿重新规划。

演练结果另有侦察里程、复行估计、最后 1% 距离和选路延迟。复行按 25 cm 格、两次通过相隔至少 1 m 估算；不是轮迹碰撞面积。`test_scout_routes.py` 包含同条件离线对照；`test_field_scout.py` 只可在与 `test_east_handoff.py` 相同的隔离环境执行，使用现场三火点，检查 100% 累计覆盖、真实揭示、未入险、零接触和安全室停车。

## DRILL2 · 演示控制台

**启动**：已经安装过 v1.1 的电脑，先关闭旧会话，再双击 `car.cmd`。保持命令行窗口。只想演示电脑仿真，不接板时运行 `car.cmd pc`。退出请双击 `停止仿真.cmd`；所有入口共用同一仿真工作区，不要同时打开两套。此目录为开发版本，不等于 GitHub 的 v1.1 标签。

### 三种操作方式

- **实板代操作（默认）**：电脑左键点白色区域，查看预规划，按 Enter 或“确认出发”。终点换算到实际板端格子，收到开发板带相同编号、动作和参数的 `@UI ... OK` 后才正式出发。超时不执行。暂停、继续、复位、场景、速度和视角同样支持代操作。紧停和停止无需等待板子。
- **实板操作**：板上控制小车和选择目标；PC 监看、控制演练。`KEY1` 只控制蜂鸣器，不能当作清除火灾。触屏逃生页下方也有静音和紧停。
- **PC 调试**：电脑直接控制，新增“调试起点”可把仿真车放到指定空地。正常选点不再把车传送到起点。“复位”是仿真复位，不是自动返航。若以 `car.cmd pc` 启动则不占用串口且不会鸣响。

右键或 Esc 取消预选；空格停止；滚轮缩放，中键平移，双击全图。紧停后双击确认解锁不会自行恢复旧路线。切换跑道会重启 Gazebo，控制台保留；在仓库触发火灾不重启 Gazebo。

### 体感与真实轨迹

- 先选场景，点控制台“体感驾驶”或开发板地图右上角体感键，握稳姿态传感器约 1 秒。等体感接管再倾斜，不需要点“启动”。小模块请固定到板上；方向以模块安装方向为准。默认 9° 内不动，40° 满量程，超过约 60° 或传感器断流会退出。按“停止”后才会回到普通任务选择。切场景需重新归零。
- 玫红线是由实际车模位姿采样的历史轨迹，蓝线是剩余路线，灰色虚线为整圈参考路线，紫色圈是观测半径而非无障碍可见区。停止和到达保留历史；显式清轨迹、复位和切换物理场地时清空。仓库与巡检同底图，不应凭空重置位置。电脑最多保留近 1200 个采样点；实板使用低分辨率占用位图，不能恢复每个采样时刻。
- 关闭火警后，可点“继续巡检”回到首个未到站点；选“仓库导航”退出巡检，重新进入以第 1 站开始。板端地图底部右侧为停止，发生火警后改为紧停，左侧为消音；触摸左上角可回到小车页。

### 演示顺序

1. 先在仓库点“纯巡检”。按 `car_sim/config/patrol.json` 的 13 站顺序走，目标停稳确认后短暂停留，最后返回原点。纯巡检默认一圈后停车；若有待出现或未发现火点则继续巡视。进度以到站为准，而不是路线绘制进度。
2. “火灾巡检”启动同一任务并设置随机起火时间（默认 10–30 秒）。也可先纯巡检，再手动点“立即随机起火”，或展开设置并指定火点；数量 1–3、半径 0.6–2.5 m。推荐指定 `(0.8,5.0)`，从原点开始观察起火、发现、改道。启动前选好报警开关。车辆在安全室时应先复位。
3. Gazebo 先出现火焰和标志，未发现时继续巡视且不把坐标发给开发板。车载观测使用二维地图模拟 360° 环视，半径默认为 4 m，实体和未知区域遮挡视线，连续可见约 0.3 秒才确认。多个火点分开发现，只有识别出的火点才参与报警与路径规划。指定点可以故意封路，随机模式检查初始可逃性，但现场变化后仍可能无解。这不是实体消防传感器。
4. 确认首个火点时中断巡检或体感输出，按设置报警，默认先侦察再撤离。取消“自动启动”会等待人工确认。开启蔓延时首次发现后每约 5 个 Gazebo 仿真秒扩大 0.2 m（最多增加 1.2 m，重建标记也会耗时）。有新发现或危险范围变化则重新规划。无解停车，不强行穿过危险区。静音只关蜂鸣器。
5. 记录位于项目用户空间的 `/home/car/patrol-results.jsonl`、`/home/car/drill-results.jsonl`。演练耗时从首次确认起计，起火到发现单独记为 `detection_delay`；`visits` 为从零开始的到站编号，`missed` 是未完成站名。重演从原点开始。碰撞话题缺失时显示未统计。切换跑道时 ROS 与 Gazebo 会重启，控制台保留。

### 应急侦察与撤离

在“火源设置”里选策略，再启动火灾巡检或手动指定火点。建议先用 **先侦察**、3 处火源、半径 1.2 米、不蔓延，在原点指定 `(0.8,5)`、`(-4,2)`、`(0.9,-4.7)`。用 **限时侦察** 可缩短演示；**立即撤离** 保留旧版直接去安全室的逻辑。

- 先侦察：从第一次确认火情开始，按车的实际位置重新积累观测。360°、4 m、仓内碰撞遮挡、连续可见至少 0.30 秒；观测断帧超过 0.45 秒重新计时。地图上浅绿表示本轮已查，不保证以后无火；紫色过期表示超过 300 秒未复查。进度分母是北门内静态可通行的 66,831 个 5 cm 栅格，覆盖率是本轮累计确认的比例，不是整个三维仓库的消防安全评级。危险区和外侧 0.8 m 警戒带在同一范围内去重计面积，显示优先于观测色。
- 每次从未查区域中选观测收益高、绕行较短的下一个位置，并验证去程和到 `(0,14.5)` 的退路。开启蔓延时按已知火源的最大增长范围保守检查，可能提前结束侦察。无法安全补盲时单列未确认面积，不按全覆盖处理。火点数量、隐藏位置和后台漏检统计不参与选路或完成判定；演练报告才与模拟真值核对。
- 限时侦察从首报开始按主机经过时间计时，1–3600 秒，默认 120 秒，不含后续撤离。暂停不冻结时限或火势；暂停时点击“立即撤离”只改变任务，仍须手动继续。普通停止取消当前路线，选择“重新疏散”直接从当前车位重算出口路线。紧停和失联均不自动恢复。
- 侦察/撤离的直道目标上限是 1.10/1.30 m/s，不与用户档位相乘。窄道、近火、弯道及制动时主动降速，普通模式仍限 0.8 m/s。界面实速取车模位姿差和 Gazebo 时间戳；软件渲染时实际等待时间可能明显长于仿真时间。仅到达并停稳在安全室目标附近才判定撤离成功，撤离成功不等于侦察完成。
- PC 模式可直接使用全部侦察操作。新实板通过 `@READY DRILL2 SCOUT` 声明支持覆盖层、暂停/继续和 `evac`。旧 DRILL2 板保留原有控制和报警；没有新能力时不推送覆盖帧，实板代操作不能假装确认 `evac`。不更新实板可在开始前切至 PC 调试。`#SCOUT` 指定轮次、阶段和百分比，`#COV` 低优先级更新北向 150×160 位图，每包最多 4 行，断线重连后重新同步。
- 回归测试：`test_scout.py` 核对视线、覆盖和补盲，`test_response.py` 检查控制与串口契约，`test_emergency_speed.py` 检查限速和制动。`test_incident.py single|multi|timed|manual|blocked|spread` 和 `test_east_handoff.py --restart` 是独立无界面实跑；只在独立构建、无 `CAR_WS`、ROS 域 116/117、独立 `east_test_` 分区运行，禁止接入现场域 103。

### 兼容和限制

- 巡检版固件需要额外支持 `#PATROL`、`#TRACE CLEAR`、`#UI … imu`；仍沿用 DRILL2 握手，单凭地图标识不能判断轨迹功能是否存在。固件需同时返回 `@READY DRILL2` 和匹配的 `@MAP` 才允许实板代操作。旧版有相同底图并不代表具备演练协议。不要使用旧烧录脚本的全片擦除流程。
- 真实模型只有北侧安全室一个出口。没有安全路径时停在原地；不做穿墙、虚拟第二出口或真实火灾传感器检测。火焰和蔓延是演练用事件模型。板端压缩路线只用于显示，跟踪使用完整路线。
- `car_sim/tools/check_drill.py` 是会控制仿真的显式演练工具，非单元测试；只在独占演示环境调用。`test_collision_map.py`、`test_route_grid.py`、`test_console.py`、`test_drill_rules.py`、`test_patrol.py`、`test_observation.py` 为回归测试，`test_imu_scenes.py` 仅用于隔离的模拟输入；`test_fire_marker.py --gazebo` 使用隔离的无界面世界验证火源。

## v1.1-map-sync · 地图同步版

本版将 Gazebo 货架支脚、WSL 导航地图和 STM32 选点统一到同一世界坐标系。[新旧地图对照](car_sim/candidate/comparison.png) · [碰撞地图测试](car_sim/tools/test_collision_map.py) · [板端地图生成器](atk_car_app/tools/gen_board_map.py)。

- 地图标识：`38945f3d1bd97fd0`。旧标签 `wsl-baseline-v1` 使用不同地图，不能只回退电脑端并假设它与当前开发板匹配。
- 公开仓库可复现地图、板端位图和预览，不含完整控制板固件。安装 NumPy 和 Pillow 后，在仓库根目录运行 `python -I atk_car_app/tools/gen_board_map.py --firmware build/board-preview`，输出 `gen/ui_map.c`、`gen/ui_map.h`、`build/board_map.png`，不访问串口。
- 实测通过长货架内部穿行及安全室导航。已知限制：部分简化路径会接近或进入安全边界，复杂转角仍可能卡住；到达后速度为零不代表控制模式自动切换为 `stop`。本版本不是无碰撞保证。

## 首次安装与版本范围

公开基线 `wsl-baseline-v1` 保存 WSL 仿真、旧仓库地图、模型和 Windows 串口桥。需要 Windows Python 3.10+、名为 `Ubuntu-22.04` 的 WSL 2 和 WSLg，使用时接入已烧录兼容固件的 CH340 开发板。**厂商 SDK、STM32 工程、字模、固件镜像、设备备份及现场日志均不在公开仓库中。** `car_sim` 沿用其 `package.xml` 中声明的 Apache-2.0，模型适用 `models/LICENSE`，两者不代表整个项目统一授权。

在克隆目录打开 PowerShell，先检查 `wsl_scripts/setup.sh`（通过 WSL root 初始化项目专用用户空间），再执行：

```powershell
.\car.cmd setup
.\car.cmd build
```

本分支只控制 Gazebo 仿真车，STM32 是触屏控制器。`car_sim/README.md` 是早期 ROS 包说明，当前 WSL 入口以本文为准。旧版可用 `git worktree add --detach ../atk-car-baseline wsl-baseline-v1` 单独取出。切换版本请先停止当前仿真，再启动另一目录的 `car.cmd`，两个版本共用开发板和端口，不能同时运行。

## 仓库碰撞地图

`car_sim/config/warehouse_map.pgm` 已替换为 `candidate/warehouse_collision.pgm`，用于普通仓库和火灾场景导航。旧 PGM 只保留在 `candidate/warehouse_before.pgm` 用于图像对比。图像行号沿世界 +Y 增大，不能按标准 ROS 地图读取方式直接上下翻转。WSL 工作区独立为 `/home/car/work-collision`。每次启动核对安装 PGM 和源码 PGM 一致，并在 `logs/simulation.log` 输出 SHA-256。`Warehouse map:` 行报告规划窗口实际读取的路径、大小及障碍格数。

当前已烧录控制板和 WSL 使用地图 `38945f3d1bd97fd0`（PGM SHA-256 前 16 位）。启动仓库时 WSL 查询 `#MAP?`，只有收到开发板 `@MAP` 并且版本匹配，日志才会报告“板端与 WSL 地图版本一致”。切换分支或修改 PGM 不会自动更新实板 Flash。旧版 `WSL版` 不能与新固件作为同图版本使用。

- 两端默认 +Y 朝上，安全室在上方。规划窗口“旧板方向”只用于对照旧版，“恢复俯视”回到新版方向。窗口手动移动后，可使用 `重排窗口.cmd` 再次并排。
- 深蓝为实体、浅灰为墙外或安全边界、白色可选。PC 按 5 cm 网格显示并裁去留白；板端用 150×160 格保守汇总实体，按厘米坐标反算后沿用仓库 9 格安全边界。细支脚在 LCD 上可能略粗，目标坐标不是按屏幕像素直接传递。
- `shelf_supports.py` 根据视觉网格 0.25 m 以下部分，重新划分 D/E 每架 6 个、F 长架 10 个支脚碰撞体。超高部分保留原碰撞网格上段，箱堆和墙不改。`candidate/warehouse_before_supports.pgm` 是支脚调整前的另一张对照图。模型变更后要同步重建整张碰撞图、板端资源并校验，不能只改屏幕像素。

```powershell
# 先 build；以下都是只读测试或生成到新目录，不会替换当前地图
.\car.cmd check python3 -I /project/car_sim/tools/test_collision_map.py
# 在仓库场景运行时核对在线模型位姿；输出目录须为新路径
.\car.cmd check python3 -I /project/car_sim/tools/gen_collision_map.py --check-live --out /home/car/map-review-01
```

不要使用旧的 `gen_warehouse_exit.py` 重新刷白出口。修改模型后先核对新图和通道，再更新候选与配置目录的 PGM。

## 日常使用

1. 接好开发板并通电，退出占用其 CH340 的串口助手。不要启动 VMware、SSH、旧版串口桥或 USB 直通。
2. 双击 `car.cmd`，默认启动仓库。保留命令窗口，等 Gazebo Sim、仓库路径规划两扇窗口出现。已有实例时不要重复启动。
3. 看板端 PC 连接状态。若在主页，点“小车启动”→“启动”→“终点”→地图上点可通行处→确认。要换场景，在小车页进入场景选择；重新选当前场景也会重启该场景，等新窗口和心跳恢复。火灾模式会触发板载声光报警，KEY1 可静音。
4. 结束时双击 `停止仿真.cmd`，等待原命令窗口退出、串口释放，再启动下一次。只关 Gazebo 窗口不等同于完整停止。

PowerShell 中也可运行：

```powershell
# 在项目根目录执行
.\car.cmd                 # 默认 warehouse
# 以下是独立命令，按需选择，不要连续启动多个实例
.\car.cmd stop
.\car.cmd oval            # 环形；另支持 race、warehouse、fire
.\car.cmd build           # 仅构建，先停仿真
.\car.cmd check gz model --list
.\car.cmd check ros2 topic echo /model/car/pose --once
```

安装完成后，日常不需要 setup。Windows 侧自动匹配 `1A86:7523`（本次为 COM12，115200 8N1）。多个 CH340 时先在同一 PowerShell 运行 `$env:BOARD_SERIAL_PORT='COM12'`，再运行 `.\car.cmd`。默认桥只监听 `127.0.0.1:15555`，如端口冲突可设置 `$env:BOARD_BRIDGE_PORT='15556'` 后启动。端口号以设备管理器为准，不再使用旧 VM 地址或 COM4。

## 目录与运行链路

| 位置 | 职责 |
|---|---|
| `car.cmd`、`wsl_scripts/car.py` | 指定 `Ubuntu-22.04`、选择 CH340、启动 WSL 和 Windows 串口客户端、检查重复启动、写日志。 |
| `wsl_scripts/setup.sh`、`mount.sh`、`enter.sh` | 在现有 WSL 里准备独立 Ubuntu 24.04 用户空间；用私有挂载命名空间和 chroot 运行。不另建虚拟机或发行版，不往 22.04 混装 Noble 包。挂载准备使用 root，仿真用普通用户 `car`，项目映射为只读 `/project`。 |
| `wsl_scripts/session.sh`、`supervisor.py` | 加载 ROS 2 Jazzy，构建 `car_sim`，启停 PTY 与仿真进程组。切场景时只换仿真组，不全局 pkill，不关其他 WSL 进程。 |
| `atk_car_app/tools/board_tcp_client.py`、`board_pty_server.py` | Windows COM ↔ TCP 回环 ↔ WSL `/tmp/ttyV0`。打开串口前关闭 DTR/RTS。 |
| `car_sim/launch/sim.launch.py`、`urdf/car.urdf`、`worlds/` | 启动 Gazebo Harmonic、生成差速车、桥接位姿/里程计/速度。oval 用 arena.sdf，race 用 racetrack.sdf，warehouse 与 fire 共用 warehouse.sdf；fire.sdf 是火焰模型。 |
| `car_sim/scripts/imu_serial.py` | 解析 `@CMD`，回传 `#S`、`#PATH`、`#DONE`；场景切换交给 WSL 监控进程，不再调用旧版 VM 脚本。串口调试触摸是 `#TAP`，不是虚拟串口代替实板。 |
| `warehouse_ui.py`、`auto_lap.py`、`fire_sim.py`、`view_control.py`（均在 `car_sim/scripts/`） | 仓库 Tk 地图、栅格 A* 与路径简化、路线跟踪/跑圈、火灾逃生、相机视角。现有仓库导航用静态地图与仿真位姿，不是实时激光建图。 |
| `imu_control.py`、`cmd_mux.py`、`imu_sim.py`、`keyboard_tilt.py`、`serial_monitor.py` | 姿态控制、速度源选择及调试工具。默认 `use_serial:=true`，不启用虚拟 IMU；板端界面通信不代表物理 IMU 已接通。 |
| `car_sim/config/`、`car_sim/tools/` | IMU 参数、赛道点列、仓库 PGM/YAML 地图及生成工具；旧版 VM 脚本不参与启动。 |
| `models/` | 补齐原包缺失的 AWS 仓库模型，9 种、场景引用 20 次。来源见下。 |

### 运行环境与复建

- 测试环境 Windows Python 3.13，依赖在相邻的 `..\WSL版环境`（pyserial 3.5）。现有 WSL 2 Ubuntu-22.04、WSLg、NAT 回环转发可用。系统默认发行版未更改。
- 运行依赖存放于该发行版内 `/opt/atk-car/noble`，含 ROS 2 Jazzy、Gazebo Sim 8.15.0、Tk/PIL、colcon 等；运行环境与固件编译链均在独立目录中，同一 WSL 内核，非额外 VHD。Linux 工作区 `/home/car/work-collision` 是 chroot 内路径。`car.cmd check ...` 进入相同上下文，不能直接在宿主 22.04 中 `source /opt/ros/jazzy/...`。
- 重新准备依赖时停掉仿真，运行 `.\car.cmd setup`，然后 `.\car.cmd build`。需要 Windows Python、WSLg 和 Ubuntu 22.04 的 bash、curl、gpg、tar、unshare、chroot、flock，联网下载固定校验的 Ubuntu Base，使用签名的 Ubuntu / ROS apt 源。当前路径按 Windows 盘符映射至 `/mnt/<盘符>/`。不要把安装脚本直接在宿主 shell 中 source。
- `car_sim` 为 Python 节点包，CMake 只负责安装，不要求 C++ 编译器。两个原脚本的 CRLF 已转 LF。ROS 域 103，发现范围为本机；Gazebo 分区 `atk_car_103`。当前 WSLg 使用 Mesa llvmpipe 软件渲染，显示可用，复杂场景可能比实时慢。
- 模型来源：[AWS RoboMaker Small Warehouse World](https://github.com/aws-robotics/aws-robomaker-small-warehouse-world/tree/ee0af733315e78432408c3cd98d378ecee5f767c)，许可见 `models/LICENSE`。除上述货架支脚外，还对静态 `GroundB_01` 去掉不满足惯性约束的 `<inertial>`，否则 Harmonic 报 `Error Code 19` 并拒绝载入；没有更改碰撞或材质。

## 验证和排障

- 本机已实测：构建通过，四个 SDF 通过 `gz sdf -k`，环形 → 实板命令切赛车 → 停止释放 COM12 → 启动仓库。实板 UI 测试使用现有 `/board_tap` 调试触摸，实际 `@CMD` 来自 CH340，不是向 ROS 伪造板端返回。仓库收到了 `@CMD goal 106 0`，发布两点路径、车模前进、回传 `#DONE`、速度归零。`@CMD home` 后心跳回到 `mode=stop carx=0 cary=0`。随后还记录到实板物理 `TOUCH`、`@CMD goal 223 293` 和第二次 `#DONE`。此为旧版记录；巡检版对照验收结果见本机巡检验收资料。
- `logs/simulation.log` 是本次仿真日志，`logs/previous.log` 是上次。`atk_car_app/board_link_host.log` 记录双向串口数据。`WSL->BOARD #S` 只证明下发；必须同时有 `BOARD->WSL @CMD ...` 才证明板端回传。切换/关闭时原节点可能打印 `KeyboardInterrupt` 或退出码 -2；看新场景能否持续收到位姿。
- 只见地图不见 Gazebo：查 `simulation.log` 的 `Failed to load a world`、`invalid inertia`、资源路径，并运行 `.\car.cmd check gz sdf -k /project/car_sim/worlds/warehouse.sdf`。车模缺失先用 `.\car.cmd check gz model --list` 核对，不并发重复生成。串口被占用时先关闭串口助手或上次运行的实例。

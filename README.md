# ATK-DNF103 小车 · WSL Ubuntu 版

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

- 本机已实测：构建通过，四个 SDF 通过 `gz sdf -k`，环形 → 实板命令切赛车 → 停止释放 COM12 → 启动仓库。实板 UI 测试使用现有 `/board_tap` 调试触摸，实际 `@CMD` 来自 CH340，不是向 ROS 伪造板端返回。仓库收到了 `@CMD goal 106 0`，发布两点路径、车模前进、回传 `#DONE`、速度归零。`@CMD home` 后心跳回到 `mode=stop carx=0 cary=0`。随后还记录到实板物理 `TOUCH`、`@CMD goal 223 293` 和第二次 `#DONE`。未验证触摸校准精度、真实 IMU 或火灾声光全流程。
- `logs/simulation.log` 是本次仿真日志，`logs/previous.log` 是上次。`atk_car_app/board_link_host.log` 记录双向串口数据。`WSL->BOARD #S` 只证明下发；必须同时有 `BOARD->WSL @CMD ...` 才证明板端回传。切换/关闭时原节点可能打印 `KeyboardInterrupt` 或退出码 -2；看新场景能否持续收到位姿。
- 只见地图不见 Gazebo：查 `simulation.log` 的 `Failed to load a world`、`invalid inertia`、资源路径，并运行 `.\car.cmd check gz sdf -k /project/car_sim/worlds/warehouse.sdf`。车模缺失先用 `.\car.cmd check gz model --list` 核对，不并发重复生成。串口被占用时先关闭串口助手或上次运行的实例。

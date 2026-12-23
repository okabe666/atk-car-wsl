# 启动、演示与排障

[项目首页](../README.md) · [硬件与串口](../atk_car_app/README.md) · [测试](../car_sim/tests/README.md)

## 已部署的演示机

在 Ubuntu-22.04 中执行以下命令之一。保留启动终端；关闭控制台后再断开 USB。

```bash
~/atk-car.sh       # 先开首页，自动检测 CH340
~/atk-car.sh --pc  # 只用电脑，不占串口
~/atk-car.sh stop  # 在另一个终端结束整套会话
```

如果是刚复制的工程，进入包含 `start.sh` 的目录执行 `bash ./start.sh`。可选快捷方式：在该目录运行 `ln -s -- "$PWD/start.sh" "$HOME/atk-car.sh"`。若同名文件已存在，先用 `readlink -f ~/atk-car.sh` 判断是否已指向正确位置，不要覆盖其他脚本。

### PowerShell 等价入口

在工程根目录执行。下面每条是独立命令，不要连开多套。

| 命令 | 效果 |
|---|---|
| `./car.cmd console` | 先出现控制台，再按所选场景启动 Gazebo |
| `./car.cmd console --pc` | 先出现不连接开发板的控制台 |
| `./car.cmd warehouse` 或双击 `car.cmd` | 直接启动仓库和控制台 |
| `./car.cmd oval`、`./car.cmd race` | 直接打开环形或竞速跑道 |
| `./car.cmd fire` | 自动开始巡检并设置定时起火，会发车 |
| `./car.cmd pc` | 不接板，直接进入仓库 |
| `./car.cmd stop` | 完整退出，也可双击 `停止仿真.cmd` |

默认「实板代操作」要求开发板返回同序号、同动作及参数的确认。「实板操作」由板上触屏发起动作，电脑监看；「PC 调试」直接控制仿真。板端静音只关蜂鸣器。空格停车，紧停锁定后需手动解锁；「退出仿真」保留首页和串口连接。

## 首次准备环境

需要 Windows、Windows Python 3.10+、WSL 2 **Ubuntu-22.04** 与 WSLg。把工程放在 Windows 本地盘可写目录，确保 WSL 能通过挂载访问它。工程内不附虚拟机、WSL 磁盘或 Python 环境。

1. `wsl -l -v` 确认有 `Ubuntu-22.04`。脚本显式指定它，无需改默认发行版。
2. 阅读 [setup.sh](../wsl_scripts/setup.sh) 和 [mount.sh](../wsl_scripts/mount.sh)。允许联网和在该 Ubuntu 下用 root 安装项目环境后，从 Windows PowerShell 运行 `./car.cmd setup`。该命令会在工程的上一级创建 `WSL版环境`，并在 `/opt/atk-car/noble` 配置 Ubuntu 24.04 用户空间、ROS 2 Jazzy 和 Gazebo Harmonic。它不负责刷写实板。
3. 运行 `./car.cmd build`。构建和启动都要取得会话锁。Linux 应用用户为 `car`，项目只读挂载在 `/project`，工作区为 `/home/car/work-collision`。启动前会比较安装后的地图与源地图。
4. 先用 `./car.cmd console --pc` 验证显示，再关闭该会话，接上开发板后重新运行 `./car.cmd console`。不要同时运行旧目录的另一套实例。

## 常用操作

- 地图左键选白区，右键或 Esc 取消，Enter 确认。滚轮缩放、中键拖动，双击回到全图。复位是重新设置车模位置，不是导航返航。
- 体感接管后不需要再按启动。保持自然握姿约 1 秒完成归零，9° 内不动、40° 满量程；恢复普通任务前先停止。过度翻转或数据断流会退出体感。
- 火源数量 1～3 个，危险半径 0.6～2.5 m。开启蔓延后约每 5 个仿真秒增加 0.2 m，最多增加 1.2 m。计时侦察从首报起按主机经过时间统计，暂停不会冻结火势与限时。
- 解除火警后可以从未完成站点继续巡检。车已在安全室时，下一轮布火前先复位。

## 快速排障

| 现象 | 检查顺序 |
|---|---|
| COM 已打开但没有窗口 | `opened COM…` 只说明串口打开。先检查 Windows 任务栏和最小化窗口；在 Ubuntu 中用 `xwininfo -root -tree` 查看 `仓库路径规划 · ATK` 和 `Gazebo Sim`。若 Linux 窗口存在、桌面没有对应窗口，检查 WSLg，不要反复启动串口桥 |
| 首页可见但没有 Gazebo | 首页待机时属于正常情况。点选场景；实板方式还需检查握手、地图和场景确认 |
| 窗口重叠 | 两窗都出现后，运行 `重排窗口.cmd` |
| 模型缺失或启动超时 | 查看 `logs/simulation.log` 中的 `Launching`、`Entity creation` 与 `/clock` 重复发布告警。在场景已启动时运行 `./car.cmd check gz model --list`，以及 `./car.cmd check ros2 topic echo /model/car/pose --once`。如果旧世界没有退出，先正常停止会话；不要全局结束其他项目进程 |
| 多个串口或板子未确认 | 退出其他串口工具，检查供电，必要时在 PowerShell 设置 `$env:BOARD_SERIAL_PORT='COM12'` 后运行 `./car.cmd console`。实际端口按设备管理器为准 |
| 运行较慢 | 比较 Gazebo 时间与主机时间；软件渲染、窗口分辨率和同时运行多个实例会影响体验。课堂演示可以选限时侦察 |

本地 `logs/` 保存 `simulation.log`、`previous.log`、`board_link_host.log` 和会话锁。空间内的 `/home/car/patrol-results.jsonl`、`/home/car/drill-results.jsonl` 记录演练结果，前者按实际到站统计，后者使用首报到停车的耗时；未收到有效接触数据时不会把碰撞记作零。运行记录不随源码公开。

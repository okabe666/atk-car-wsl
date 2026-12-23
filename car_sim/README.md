# car_sim｜仿真与控制源码导航

[项目场景与演示](../README.md) · [安装与启动](../docs/running.md) · [测试说明](tests/README.md)

`car_sim` 是 ROS 2 包。`CMakeLists.txt` 将 `scripts/` 的节点和共用模块装到同一位置，将 `launch/`、`worlds/`、`urdf/`、`config/` 安装为运行资源。只读测试和地图样本不安装到运行目录。

## 从动作追到源码

| 动作 | 入口和数据流 |
|---|---|
| 选场景 | [控制台](scripts/warehouse_ui.py) 的 `launch_scene` → [会话管理](../wsl_scripts/supervisor.py) 的 `Session.command` → [sim.launch.py](launch/sim.launch.py) 创建世界和车模 |
| 在地图选终点 | `Controller.select` → [drill_rules.board_target](scripts/drill_rules.py) → [RouteGrid.plan](scripts/route_grid.py) → `handoff` 用最新位姿复核 → `drive` 下发路线 |
| 沿路线行驶 | [auto_lap.py](scripts/auto_lap.py) 的 `warehouse_tick` 逐段跟踪；环形和竞速由 `tick` 中的前视跟踪控制。到站后由 [fire_sim.py](scripts/fire_sim.py) 的 `finished` 判断下一任务 |
| 倾斜传感器 | [imu_serial.py](scripts/imu_serial.py) 读取真实六轴帧 → [imu_control.py](scripts/imu_control.py) 归零、滤波和映射 → [cmd_mux.py](scripts/cmd_mux.py) 按控制权输出 `/cmd_vel` |
| 巡检发现火点 | [patrol.py](scripts/patrol.py) 提供巡检站和视线判断；[observation.py](scripts/observation.py) 区分现场火源与已确认火源。三维标记由 [fire_marker.py](scripts/fire_marker.py) 创建和移除 |
| 报警后选择下一站 | [scout.py](scripts/scout.py) 的 `_cover`、`_tour`、`_rank`、`choose` 计算覆盖和选路；[response.py](scripts/response.py) 处理策略、退路、速度和指标。控制器负责最终发车或停车 |
| 切换视角 | [view_control.py](scripts/view_control.py) 根据车位设置俯视、第一人称或跟车视角 |

## 文件按用途存放

- `scripts/`：运行节点、算法模块和模拟输入。`imu_sim.py`、`keyboard_tilt.py` 用于模拟输入；不要把这些结果写作真实传感器测试。
- `config/`：正式仓库地图及坐标参数、姿态参数、巡检站和赛道参考点。
- `worlds/`：`warehouse.sdf` 同时用于仓库与火灾巡检；`arena.sdf` 与 `racetrack.sdf` 对应两条跑道。`urdf/car.urdf` 定义车身、差速驱动和接触传感器。
- `tools/`：地图和场景生成器，以及能向运行实例发送操作的 `check_drill.py`。不要把它们当成日常启动脚本。
- `tests/offline/`：离线回归；`tests/integration/`：隔离 ROS / Gazebo 测试；`tests/fixtures/maps/`：生成器对照输入和预期输出，不是运行地图。

## 改动时需要同时检查的地方

1. 新增运行模块要同步 `CMakeLists.txt`；修改场景名或出生点要同时检查 `supervisor.py` 和 `launch/sim.launch.py`。
2. 更换地图必须重新核对实体碰撞、可通行格、板端位图和地图 ID。PGM 第 0 行在南侧，显示层翻转一次，不改变寻路坐标。
3. 改变状态名或板端命令时，同时核对控制台白名单、控制器、串口协议和固件的解析分支。停止和紧停不能被普通确认流程阻塞。
4. 生成器会写文件。只在副本中运行 `gen_race.py`、`gen_world.py` 或 `shelf_supports.py`。`tools/legacy/gen_warehouse_exit.py` 是历史对照工具，仅接受其 `scratch` 内的副本，不用于生成正式仓库地图。

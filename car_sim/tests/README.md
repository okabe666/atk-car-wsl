# 测试与复现

[工程首页](../../README.md) · [控制与算法代码](../README.md)

下列命令从工程根目录的 PowerShell 运行。先结束现场仿真，执行 `./car.cmd build`。`check` 借用已安装的 Ubuntu / ROS 环境，本身**不会**切换到隔离域。

## 1. 离线回归

```powershell
./car.cmd check bash /project/car_sim/tests/run_offline.sh
```

[run_offline.sh](run_offline.sh) 自动清除 `CAR_WS`，选择域 112、独立分区，不打开串口，不启动 Gazebo。Tk 布局测试创建隐藏窗口，仍需可用的 WSLg 显示。每套测试在独立解释器里运行，任何一组失败就会停止。

| 路径 | 覆盖内容 |
|---|---|
| [地图碰撞](offline/test_collision_map.py)、[栅格规划](offline/test_route_grid.py) | 三维投影、货架支脚、障碍、路线净空与换路制动 |
| [巡检](offline/test_patrol.py)、[可见性](offline/test_observation.py)、[火源规则](offline/test_drill_rules.py) | 站序、连续可见与遮挡、随机点合法性 |
| [侦察](offline/test_scout.py)、[同条件对照](offline/test_scout_routes.py) | 补盲、通行和退路、重复路程与末段效率 |
| [应急控制](offline/test_response.py)、[速度](offline/test_emergency_speed.py) | 确认、暂停、状态交接、近火限速和刹车 |
| [界面](offline/test_console.py)、[会话](offline/test_standby.py) | 布局、操作互锁、冷启动与返回待机 |

完整包可逐格校验 STM32 `gen/ui_map.c`。公开仓库不附这张固件表，缺失时仅跳过该项，不能把跳过记作通过。`fixtures/maps/` 保存地图生成器的历史对照输入和期望输出，运行场景只读 `../config/` 下的正式地图。

## 2. 隔离集成测试

在没有其他人使用测试域时单独执行。下方命令通过 `env` 设置隔离条件，勿把集成测试的启动器替换成现场控制工具。

```powershell
# 合成六轴输入，回放四场景；不等同于实板手持测试
./car.cmd check env -u CAR_WS ROS_DOMAIN_ID=114 GZ_PARTITION=imu_replay ATK_SERIAL_PORT=NONE python3 -I -B /project/car_sim/tests/integration/test_imu_scenes.py
# 无界面世界，检查火源创建、替换、移除
./car.cmd check env -u CAR_WS ROS_DOMAIN_ID=114 GZ_PARTITION=marker_test ATK_SERIAL_PORT=NONE python3 -I -B /project/car_sim/tests/integration/test_fire_marker.py --gazebo
# 出口封堵：期望停车并报告 blocked，而不是强行通过
./car.cmd check env -u CAR_WS ROS_DOMAIN_ID=116 GZ_PARTITION=east_test_replay_ ATK_SERIAL_PORT=NONE python3 -I -B /project/car_sim/tests/integration/test_incident.py blocked
```

最后一条命令中的 `blocked` 可替换为 `single`、`multi`、`timed`、`manual` 或 `spread`。同样的隔离参数也适用于 [现场三火点回放](integration/test_field_scout.py) 和 [东架换路](integration/test_east_handoff.py)（可选 `--restart`）。三者的启动器要求域 116/117、分区前缀 `east_test_` 且没有 `CAR_WS`，另建临时 HOME，追加独立分区标识。

## 3. 现场工具不是测试套件

[check_drill.py](../tools/check_drill.py) 可以实际控制当前 Gazebo 会话。只读查询使用 `./car.cmd check python3 -I /project/car_sim/tools/check_drill.py status`，需要已有运行场景；不要在他人操作时运行其余命令。现场域为 103，不应用于回放。

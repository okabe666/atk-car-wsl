# STM32 控制板与串口链路

[返回项目首页](../README.md) · [启动与排障](../docs/running.md)

开发板是人机交互端，负责触屏、按键、六轴采样、地图显示、LED 和蜂鸣器。姿态解算、寻路与差速运动在电脑端执行。**不要把控制板固件当作实体车电机控制程序。**

## 目录边界

| 目录 | 内容 | 分发范围 |
|---|---|---|
| `tools/` | 串口桥与板端位图生成器 | 公开工程和组内包 |
| `firmware/src/` | `main.c` 主循环，`eeprom.c` I²C，`imu.c` 六轴，`touch.c` 触控，`pc_link.c` 串口协议，`ui.c` 界面 | 完整本地工程与授权组内包 |
| `firmware/lib/`、`drivers/`、`gen/` | 启动文件、链接脚本、驱动、字模、图标、地图和轨迹数据 | 同上，保留各文件许可 |
| `firmware/build/` | 编译临时输出，不作为发布依据 | 每次构建按需生成 |
| 工程根目录 `release/` | 经过核对的应用 BIN、Intel HEX 与注明用途的重建镜像 | 仅限本地与授权组内使用 |

## 从操作到执行

1. 实板使用 USART1，经 CH340 以 115200 8N1 连接。Windows [串口客户端](tools/board_tcp_client.py) 转发至本机回环，WSL [PTY 服务](tools/board_pty_server.py) 提供 `/tmp/ttyV0`；只有 [串口节点](../car_sim/scripts/imu_serial.py) 读写该 PTY。
2. 连接后，`#HELLO` 检查 `@READY DRILL2 SCOUT`，`#MAP?` 核对底图。得到地图匹配不代表固件支持所有扩展动作。
3. 触屏直接产生 `@CMD`。电脑代操作发 `#UI <序号> <动作> [参数]`，匹配的 `@UI <序号> OK …` 才允许控制器执行。停止、紧停不等待回执。
4. `#S` 回传模式、车位和报警状态。`#PATH` 最多显示 12 个点；控制器仍跟踪完整路线。`#SCOUT` 描述阶段与百分比，`#COV` 增量更新北向位图。姿态和控制指令优先于图块刷新。

## 传感器与坐标

实测接线：PB6 接 SCL，PB7 接 SDA，模块 3.3 V 供电、共地，AD0 接地，INT 不接。总线地址为 `0x68`，芯片身份寄存器读数 `0x70` 对应 MPU6500 兼容分支。约 50 Hz 轮询；KEY1 只切换静音。

运行底图见 [warehouse_map.yaml](../car_sim/config/warehouse_map.yaml)。板端使用 150 × 160 格，分别存储实体与可选掩码。可在装有 NumPy 和 Pillow 的环境，从工程根目录输出到**新的预览目录**：

```bash
python3 -I atk_car_app/tools/gen_board_map.py --firmware build/board-preview
```

这只生成资源，不会写板。若更换仓库模型，先完成地图和选点测试再更新固件。完整工程用 GNU Make 与 `arm-none-eabi-gcc` 构建，建议在独立 Linux 副本的 `firmware/` 下运行 `make -j4 all`，核对结果后再决定是否使用。不要把旧测试脚本当作通用下载工具。

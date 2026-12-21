# car_sim · Gazebo 仿真小车 + 六轴 IMU 姿态控制

ROS 2 Jazzy + Gazebo Harmonic（gz-sim 8）下的差速小车仿真，
支持「六轴 IMU 倾斜 → 死区 → 互补滤波 → 速度指令」的完整控制链路。

## 一、目录结构

```
car_sim/
├── worlds/arena.sdf        12m×12m 封闭场地：围墙 + 4 个障碍物
├── urdf/car.urdf           差速小车（两轮 + 万向轮 + DiffDrive 插件）
├── launch/sim.launch.py    一键启动（Gazebo + 桥接 + IMU 链路）
├── config/imu_control.yaml 死区/量程/速度/滤波系数
└── scripts/
    ├── imu_sim.py          虚拟 IMU（/tilt_cmd → /imu）
    ├── imu_control.py      IMU 姿态 → /cmd_vel（死区 + 互补滤波）
    └── keyboard_tilt.py    键盘模拟倾斜（无硬件时测试）
```

## 二、启动

```bash
source /opt/ros/jazzy/setup.bash
source ~/car_ws/install/setup.bash
ros2 launch car_sim sim.launch.py          # 图形界面
```

无界面（省资源）：

```bash
ros2 launch car_sim sim.launch.py gz_args:="-s -r -v 2 $HOME/car_ws/install/car_sim/share/car_sim/worlds/arena.sdf"
```

## 三、控制方式

### 1) 键盘模拟倾斜（现在就能玩）

另开一个终端：

```bash
source /opt/ros/jazzy/setup.bash
source ~/car_ws/install/setup.bash
ros2 run car_sim keyboard_tilt.py
```

| 按键 | 效果 |
|---|---|
| `w` / `s` | 前倾（前进）/ 后仰（后退） |
| `a` / `d` | 左倾（左转）/ 右倾（右转） |
| 空格 | 回正停车 |
| `q` | 退出 |

### 2) 直接注入倾斜角

```bash
ros2 topic pub --once /tilt_cmd geometry_msgs/msg/Vector3Stamped \
  "{vector: {x: 0.0, y: -20.0, z: 0.0}}"   # 前倾 20° → 前进
```

### 3) 真实开发板（正点原子 I.MX6U ALPHA V2.2）

板子上的六轴（ICM20602）经 SPI 读取后，通过串口/UART 发到 Ubuntu，
只需要新写一个 `imu_serial.py`：解析串口数据 → 发布 `sensor_msgs/Imu` 到 `/imu`。
**后面的死区、滤波、控制节点完全复用，不用改。**

## 四、控制参数（`config/imu_control.yaml`）

| 参数 | 默认 | 含义 |
|---|---|---|
| `deadzone_deg` | 5.0 | 死区：倾角小于它不动 |
| `full_scale_deg` | 25.0 | 满量程：到这个角度输出最大速度 |
| `max_linear_speed` | 0.5 | 最大线速度 m/s |
| `max_angular_speed` | 1.2 | 最大角速度 rad/s |
| `alpha` | 0.98 | 互补滤波系数（越大越信陀螺仪） |
| `invert_pitch` / `invert_roll` | false | 方向反了就翻这个 |

改完不需要重编译，重启 launch 即可。

## 五、话题

| 话题 | 类型 | 方向 |
|---|---|---|
| `/tilt_cmd` | Vector3Stamped | 输入（x=roll°，y=pitch°） |
| `/imu` | sensor_msgs/Imu | 内部 |
| `/imu/angles` | Vector3Stamped | 调试（解算出的 roll/pitch） |
| `/cmd_vel` | geometry_msgs/Twist | 控制输出 |
| `/odom` | nav_msgs/Odometry | 里程计 |

## 六、常见问题

- **画面全黑**：虚拟机在省电休眠。点一下虚拟机窗口即可；已关闭自动锁屏与空屏。
- **Gazebo 很卡**：这台虚拟机没开 3D 加速，走的是软件渲染（llvmpipe），
  场地越简单越流畅。可以在 VMware 设置里打开「加速 3D 图形」。
- **车不动**：确认 `/tilt_cmd` 有数据、倾角超过死区（5°）。

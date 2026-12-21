#!/usr/bin/env python3
"""六轴 IMU -> 差速小车控制。

链路：
  /imu (sensor_msgs/Imu)
    -> 陀螺仪零偏校准
    -> 互补滤波解算 pitch / roll
    -> 死区 + 防抖 + 线性映射
    -> /cmd_vel (geometry_msgs/Twist)

抗抖动设计（三道防线）：
  1. 陀螺仪零偏校准：开机静止 1 秒，测出零偏并减掉，消除缓慢漂移
  2. 防抖 persist_s：倾斜必须持续超过该时间才发指令，过滤瞬时噪声尖峰
  3. 输出死区：极小的速度直接归零，避免"微动"

控制约定：
  pitch < 0（前倾） -> 前进      pitch > 0（后仰） -> 后退
  roll  > 0（右倾） -> 右转      roll  < 0（左倾） -> 左转
"""
import math
import statistics
from collections import deque

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from geometry_msgs.msg import Twist, Vector3Stamped
from std_msgs.msg import Float32, String

G = 9.81


class ImuControl(Node):
    def __init__(self):
        super().__init__('imu_control')

        self.declare_parameter('deadzone_deg', 9.0)
        self.declare_parameter('full_scale_deg', 40.0)
        self.declare_parameter('max_linear_speed', 0.5)
        self.declare_parameter('max_angular_speed', 1.2)
        self.declare_parameter('alpha', 0.98)
        self.declare_parameter('invert_pitch', False)
        self.declare_parameter('invert_roll', False)
        self.declare_parameter('publish_rate', 50.0)
        self.declare_parameter('imu_timeout', 0.5)
        self.declare_parameter('out_topic', '/cmd_vel')
        self.declare_parameter('speed_scale', 1.0)
        # 抗抖动参数
        self.declare_parameter('persist_s', 0.25)
        self.declare_parameter('cmd_deadband_linear', 0.02)
        self.declare_parameter('cmd_deadband_angular', 0.04)
        self.declare_parameter('gyro_calib_s', 1.0)
        # 角度低通：抑制桌面振动带来的高频噪声，0 表示关闭
        self.declare_parameter('angle_lpf_alpha', 0.88)

        self.deadzone = float(self.get_parameter('deadzone_deg').value)
        self.full_scale = float(self.get_parameter('full_scale_deg').value)
        self.max_linear = float(self.get_parameter('max_linear_speed').value)
        self.max_angular = float(self.get_parameter('max_angular_speed').value)
        self.alpha = float(self.get_parameter('alpha').value)
        self.invert_pitch = bool(self.get_parameter('invert_pitch').value)
        self.invert_roll = bool(self.get_parameter('invert_roll').value)
        self.rate = float(self.get_parameter('publish_rate').value)
        self.timeout = float(self.get_parameter('imu_timeout').value)
        self.persist_s = float(self.get_parameter('persist_s').value)
        self.dead_v = float(self.get_parameter('cmd_deadband_linear').value)
        self.dead_w = float(self.get_parameter('cmd_deadband_angular').value)
        self.calib_s = float(self.get_parameter('gyro_calib_s').value)
        self.lpf_alpha = float(self.get_parameter('angle_lpf_alpha').value)

        self.pitch = 0.0
        self.roll = 0.0
        self.pitch_lp = 0.0
        self.roll_lp = 0.0
        # 陀螺仪中值滤波（抑制 SPI 偶发错帧造成的单点尖峰）
        self.gx_hist = deque(maxlen=5)
        self.gy_hist = deque(maxlen=5)
        self.last_stamp = None
        self.last_imu_time = None

        # 陀螺仪零偏校准（中位数 + 异常值剔除，防止启动瞬间收到坏数据）
        self.calib_done = False
        self.calib_time = 0.0
        self.zero_token = None
        self.neutral = None
        self.gravity_samples = []
        self.calib_x = []
        self.calib_y = []
        self.gx_bias = 0.0
        self.gy_bias = 0.0

        # 防抖计时
        self.active_time = 0.0

        self.pub_cmd = self.create_publisher(Twist, self.get_parameter('out_topic').value, 10)
        self.pub_angles = self.create_publisher(Vector3Stamped, '/imu/angles', 10)
        self.sub = self.create_subscription(Imu, '/imu', self.on_imu, 20)
        # 运行期速度倍率（板端界面 / car_speed.sh 都通过这个话题下发）
        self.rt_scale = None
        self.create_subscription(Float32, '/speed_scale', self.on_speed_scale, 10)
        self.zero_result = self.create_publisher(String, '/imu/zero_result', 5)
        self.create_subscription(String, '/imu/zero', self.zero, 5)
        self.timer = self.create_timer(1.0 / self.rate, self.tick)

        self.get_logger().info(
            'imu_control 就绪：死区 %.1f° 满量程 %.1f° 防抖 %.2fs v_max %.2f w_max %.2f'
            % (self.deadzone, self.full_scale, self.persist_s,
               self.max_linear, self.max_angular))

    def zero(self, msg):
        self.pub_cmd.publish(Twist())
        self.zero_token = msg.data or None
        self.last_imu_time = self.get_clock().now()
        self.calib_done = False
        self.calib_time = self.active_time = 0.0
        self.neutral = None
        self.pitch = self.roll = self.pitch_lp = self.roll_lp = 0.0
        for samples in (self.calib_x, self.calib_y, self.gravity_samples, self.gx_hist, self.gy_hist):
            samples.clear()

    # ---------- 姿态解算 ----------
    def on_imu(self, msg):
        now = self.get_clock().now()
        if self.last_stamp is None:
            dt = 1.0 / 100.0
        else:
            dt = (now - self.last_stamp).nanoseconds * 1e-9
            dt = min(max(dt, 1e-4), 0.1)
        self.last_stamp = now
        self.last_imu_time = now

        ax = msg.linear_acceleration.x
        ay = msg.linear_acceleration.y
        az = msg.linear_acceleration.z
        gx = msg.angular_velocity.x
        gy = msg.angular_velocity.y

        norm = math.hypot(ax, ay, az)
        if not self.calib_done:
            # A restart or a press on the board can briefly tilt the sensor.
            # Require one uninterrupted quiet window, not one second since boot.
            gravity = (ax, ay, az)
            if (not 7.5 < norm < 12.0 or math.hypot(gx, gy, msg.angular_velocity.z) > .16 or
                    (self.gravity_samples and math.dist(gravity, self.gravity_samples[0]) > .6)):
                self.calib_time = 0.0
                self.calib_x.clear()
                self.calib_y.clear()
                self.gravity_samples.clear()
                return
            self.calib_x.append(gx)
            self.calib_y.append(gy)
            self.gravity_samples.append(gravity)
            self.calib_time += dt
            if self.calib_time >= self.calib_s and len(self.calib_x) >= 20:
                self.gx_bias = statistics.median(self.calib_x)
                self.gy_bias = statistics.median(self.calib_y)
                self.calib_done = True
                if self.zero_token is not None:
                    a = tuple(map(statistics.median, zip(*self.gravity_samples)))
                    self.neutral = tuple(v/math.hypot(*a) for v in a)
                    self.zero_result.publish(String(data='ready '+self.zero_token))
                self.get_logger().info('IMU 静止校准完成：%d 帧' % len(self.calib_x))
            return

        gx -= self.gx_bias
        gy -= self.gy_bias

        # 中值滤波：5 帧取中位数，孤立坏点会被直接剔除
        self.gx_hist.append(gx)
        self.gy_hist.append(gy)
        gx = statistics.median(self.gx_hist)
        gy = statistics.median(self.gy_hist)

        if self.neutral is not None:
            nx, ny, nz = self.neutral
            # Signed inclination relative to the pose at engagement, including
            # upside-down modules. Cross product maps gyro signs to this frame.
            dot = ax*nx + ay*ny + az*nz
            if norm < 3 or norm > 22 or dot < .5 * norm:
                self.zero_result.publish(String(data='unsafe '+self.zero_token))
                self.zero(String(data=''))
                self.zero_token = None
                return
            pitch_acc = math.degrees(math.atan2(ax*nz - az*nx, dot))
            roll_acc = math.degrees(math.atan2(az*ny - ay*nz, dot))
            gx, gy = -gx, -gy
        else:
            if norm < 1e-6:
                return
            pitch_acc = math.degrees(math.asin(max(-1.0, min(1.0, ax / norm))))
            roll_acc = math.degrees(math.asin(max(-1.0, min(1.0, -ay / norm))))

        # 互补滤波
        self.pitch = self.alpha * (self.pitch + math.degrees(gy) * dt) \
            + (1.0 - self.alpha) * pitch_acc
        self.roll = self.alpha * (self.roll + math.degrees(gx) * dt) \
            + (1.0 - self.alpha) * roll_acc

        # 发散保护：姿态角不可能超过 ±90°，超了就重置为加速度角度
        if abs(self.pitch) > 90.0:
            self.pitch = pitch_acc
        if abs(self.roll) > 90.0:
            self.roll = roll_acc

    # ---------- 死区 + 映射 ----------
    def on_speed_scale(self, msg):
        self.rt_scale = float(msg.data)

    def current_scale(self):
        if self.rt_scale is not None:
            return self.rt_scale
        return float(self.get_parameter('speed_scale').value)

    def shape(self, angle_deg):
        a = abs(angle_deg)
        if a <= self.deadzone:
            return 0.0
        if a >= self.full_scale:
            return math.copysign(1.0, angle_deg)
        # Gentler around neutral without reducing the full-scale command.
        f = (a - self.deadzone) / (self.full_scale - self.deadzone)
        return math.copysign(f * (0.65 + 0.35*f), angle_deg)

    def tick(self):
        now = self.get_clock().now()
        alive = (self.last_imu_time is not None and
                 (now - self.last_imu_time).nanoseconds * 1e-9 < self.timeout)

        cmd = Twist()
        if not alive and self.zero_token:
            self.zero_result.publish(String(data='lost '+self.zero_token))
            self.zero(String(data=''))
            self.zero_token = None
        if alive and self.calib_done:
            # 角度低通：抑制振动/噪声尖峰
            a = self.lpf_alpha
            if a > 0.0:
                self.pitch_lp = a * self.pitch_lp + (1.0 - a) * self.pitch
                self.roll_lp = a * self.roll_lp + (1.0 - a) * self.roll
            else:
                self.pitch_lp = self.pitch
                self.roll_lp = self.roll

            pitch = -self.pitch_lp if self.invert_pitch else self.pitch_lp
            roll = -self.roll_lp if self.invert_roll else self.roll_lp

            v_max = self.max_linear * self.current_scale()
            w_max = self.max_angular * self.current_scale()
            v_target = -self.shape(pitch) * v_max
            w_target = -self.shape(roll) * w_max

            # 防抖：倾角必须连续超限 persist_s 秒才真正出力
            if abs(v_target) > 1e-9 or abs(w_target) > 1e-9:
                self.active_time += 1.0 / self.rate
            else:
                self.active_time = 0.0

            if self.active_time >= self.persist_s:
                cmd.linear.x = v_target if abs(v_target) >= self.dead_v else 0.0
                cmd.angular.z = w_target if abs(w_target) >= self.dead_w else 0.0

        self.pub_cmd.publish(cmd)

        angles = Vector3Stamped()
        angles.header.stamp = now.to_msg()
        angles.vector.x = self.roll
        angles.vector.y = self.pitch
        self.pub_angles.publish(angles)


def main(args=None):
    rclpy.init(args=args)
    node = ImuControl()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

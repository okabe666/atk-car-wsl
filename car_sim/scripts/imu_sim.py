#!/usr/bin/env python3
"""虚拟六轴 IMU。

在没有真实开发板时，用 /tilt_cmd 模拟「手把板子倾斜」的过程：
  vector.x = roll  角度(度)，右侧向下为正
  vector.y = pitch 角度(度)，车头向上为正
然后按真实 IMU 的物理关系发布 sensor_msgs/Imu 到 /imu，
让 imu_control 走完整的「解算 -> 死区 -> 滤波 -> 控制」链路。

真机接入后，只需把 /imu 换成串口节点的输出即可，后面全部复用。
"""
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from geometry_msgs.msg import Vector3Stamped

G = 9.81


def quat_from_rpy(roll, pitch, yaw):
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


class ImuSim(Node):
    def __init__(self):
        super().__init__('imu_sim')
        self.declare_parameter('rate', 100.0)
        self.declare_parameter('slew_deg_per_s', 150.0)

        self.rate = float(self.get_parameter('rate').value)
        self.dt = 1.0 / self.rate
        self.slew = float(self.get_parameter('slew_deg_per_s').value) * self.dt

        self.roll = 0.0
        self.pitch = 0.0
        self.target_roll = 0.0
        self.target_pitch = 0.0

        self.pub = self.create_publisher(Imu, '/imu', 20)
        self.sub = self.create_subscription(
            Vector3Stamped, '/tilt_cmd', self.on_tilt, 10)
        self.timer = self.create_timer(self.dt, self.tick)

        self.get_logger().info(
            'imu_sim 就绪：/tilt_cmd(x=roll°, y=pitch°) -> /imu')

    def on_tilt(self, msg):
        # 限幅到 +-60 度，模拟人的手腕极限
        self.target_roll = max(-60.0, min(60.0, msg.vector.x))
        self.target_pitch = max(-60.0, min(60.0, msg.vector.y))

    @staticmethod
    def _approach(current, target, step):
        if abs(target - current) <= step:
            return target
        return current + step if target > current else current - step

    def tick(self):
        prev_roll, prev_pitch = self.roll, self.pitch
        self.roll = self._approach(self.roll, self.target_roll, self.slew)
        self.pitch = self._approach(self.pitch, self.target_pitch, self.slew)

        th = math.radians(self.pitch)
        ph = math.radians(self.roll)

        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'imu_link'

        qx, qy, qz, qw = quat_from_rpy(ph, th, 0.0)
        msg.orientation.x = qx
        msg.orientation.y = qy
        msg.orientation.z = qz
        msg.orientation.w = qw

        # 加速度计：桌面平放时只测到重力 +1g
        msg.linear_acceleration.x = G * math.sin(th)
        msg.linear_acceleration.y = -G * math.sin(ph) * math.cos(th)
        msg.linear_acceleration.z = G * math.cos(th) * math.cos(ph)

        # 陀螺仪：角度的变化率（度/秒 -> 弧度/秒）
        msg.angular_velocity.x = math.radians(
            (self.roll - prev_roll) / self.dt)
        msg.angular_velocity.y = math.radians(
            (self.pitch - prev_pitch) / self.dt)
        msg.angular_velocity.z = 0.0

        # 协方差留默认，imu_control 只用到 accel/gyro
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ImuSim()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

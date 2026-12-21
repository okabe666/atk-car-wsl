#!/usr/bin/env python3
"""键盘模拟 IMU 倾斜（没有开发板时用来测试整条链路）。

手感：按住方向键/字母键持续倾斜，松手后自动回正（像弹簧摇杆）。

按键：
  w 或 ↑ : 前倾（前进）
  s 或 ↓ : 后仰（后退）
  a 或 ← : 左倾（左转）
  d 或 → : 右倾（右转）
  空格    : 立即回正
  q       : 退出

本节点只发布 /tilt_cmd，后面的 imu_sim -> imu_control 链路与真机完全一致。
"""
import os
import select
import sys
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import Vector3Stamped

STEP = 5.0          # 每按一次改变的角度（度）
LIMIT = 60.0        # 最大倾斜角
HOLD_S = 0.25       # 松手多久后开始回正
DECAY_DPS = 120.0   # 回正速度（度/秒）

ARROW = {'A': 'up', 'B': 'down', 'C': 'right', 'D': 'left'}


class KeyboardTilt(Node):
    def __init__(self):
        super().__init__('keyboard_tilt')
        self.pub = self.create_publisher(Vector3Stamped, '/tilt_cmd', 10)
        self.roll = 0.0
        self.pitch = 0.0
        self.running = True
        self.last_key = time.monotonic()
        self.last_tick = time.monotonic()
        self.get_logger().info(
            '键盘遥控：w/s 或 ↑/↓ 前后，a/d 或 ←/→ 左右，空格回正，q 退出')

    def on_key(self, key):
        self.last_key = time.monotonic()
        if key in ('w', 'up'):
            self.pitch = max(-LIMIT, self.pitch - STEP)
        elif key in ('s', 'down'):
            self.pitch = min(LIMIT, self.pitch + STEP)
        elif key in ('a', 'left'):
            self.roll = max(-LIMIT, self.roll - STEP)
        elif key in ('d', 'right'):
            self.roll = min(LIMIT, self.roll + STEP)
        elif key == ' ':
            self.roll = 0.0
            self.pitch = 0.0
        elif key == 'q':
            self.running = False
        else:
            return
        self.get_logger().info(
            'roll=%+.0f pitch=%+.0f' % (self.roll, self.pitch))

    def update_decay(self):
        now = time.monotonic()
        dt = min(now - self.last_tick, 0.2)
        self.last_tick = now
        if now - self.last_key < HOLD_S:
            return
        step = DECAY_DPS * dt
        if abs(self.pitch) <= step:
            self.pitch = 0.0
        else:
            self.pitch -= step if self.pitch > 0 else -step
        if abs(self.roll) <= step:
            self.roll = 0.0
        else:
            self.roll -= step if self.roll > 0 else -step

    def publish_tilt(self):
        msg = Vector3Stamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.vector.x = self.roll
        msg.vector.y = self.pitch
        self.pub.publish(msg)


def read_keys(fd):
    try:
        data = os.read(fd, 64)
    except (BlockingIOError, OSError):
        return []
    if not data:
        return []
    s = data.decode('utf-8', errors='ignore')
    keys = []
    i = 0
    while i < len(s):
        if s[i] == '\x1b' and i + 2 < len(s) and s[i + 1] == '[':
            keys.append(ARROW.get(s[i + 2], 'esc'))
            i += 3
        else:
            keys.append(s[i])
            i += 1
    return keys


def main(args=None):
    rclpy.init(args=args)
    node = KeyboardTilt()
    fd = sys.stdin.fileno()
    old_attrs = None
    try:
        import termios
        import tty
        if sys.stdin.isatty():
            old_attrs = termios.tcgetattr(fd)
            tty.setcbreak(fd)
        while rclpy.ok() and node.running:
            rclpy.spin_once(node, timeout_sec=0.01)
            r, _, _ = select.select([sys.stdin], [], [], 0.03)
            if r:
                for key in read_keys(fd):
                    node.on_key(key)
            node.update_decay()
            node.publish_tilt()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # 退出时务必把倾斜归零，否则镜像里的 imu_sim 会一直保持最后的倾角
        node.roll = 0.0
        node.pitch = 0.0
        node.publish_tilt()
        if old_attrs is not None:
            import termios
            termios.tcsetattr(fd, termios.TCSADRAIN, old_attrs)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

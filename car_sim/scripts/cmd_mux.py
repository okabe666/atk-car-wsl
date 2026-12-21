#!/usr/bin/env python3
"""指令仲裁：根据 /control_mode 决定把哪一路速度指令转发给 /cmd_vel。

  /cmd_vel_imu   <- imu_control（六轴体感）
  /cmd_vel_auto  <- auto_lap（自动跑圈）

模式：
  imu   : 听体感控制
  auto  : 听自动跑圈
  stop  : 全部归零

任何一路数据断流超过 stale_s 秒，就输出零速度，保证安全。
"""
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import String


class CmdMux(Node):
    def __init__(self):
        super().__init__('cmd_mux')

        self.declare_parameter('rate', 50.0)
        self.declare_parameter('stale_s', 0.6)

        self.rate = float(self.get_parameter('rate').value)
        self.stale_s = float(self.get_parameter('stale_s').value)

        # A live board may already be tilted before the first pose arrives.
        self.mode = 'stop' if self.declare_parameter('real_board', False).value else 'imu'
        self.imu_cmd = None
        self.imu_time = None
        self.auto_cmd = None
        self.auto_time = None

        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_state = self.create_publisher(String, '/control_mode_state', 10)

        self.create_subscription(Twist, '/cmd_vel_imu', self.on_imu, 10)
        self.create_subscription(Twist, '/cmd_vel_auto', self.on_auto, 10)
        self.create_subscription(String, '/control_mode', self.on_mode, 10)

        self.timer = self.create_timer(1.0 / self.rate, self.tick)
        self.counter = 0

        self.get_logger().info('cmd_mux 就绪，当前模式：' + self.mode)

    def on_imu(self, msg):
        self.imu_cmd = msg
        self.imu_time = self.get_clock().now()

    def on_auto(self, msg):
        self.auto_cmd = msg
        self.auto_time = self.get_clock().now()

    def on_mode(self, msg):
        mode = msg.data.strip().lower()
        if mode not in ('imu', 'auto', 'stop'):
            self.get_logger().warn('未知模式: %s' % msg.data)
            return
        if mode != self.mode:
            self.mode = mode
            self.get_logger().info('切换模式 -> %s' % mode)

    def fresh(self, stamp):
        if stamp is None:
            return False
        age = (self.get_clock().now() - stamp).nanoseconds * 1e-9
        return age <= self.stale_s

    def tick(self):
        cmd = Twist()

        if self.mode == 'imu' and self.fresh(self.imu_time) and self.imu_cmd is not None:
            # The drive now permits emergency auto speeds. Keep the previous
            # bidirectional IMU limit without modifying the cached input.
            cmd.linear.x = max(-0.8, min(0.8, self.imu_cmd.linear.x))
            cmd.angular.z = self.imu_cmd.angular.z
        elif self.mode == 'auto' and self.fresh(self.auto_time) and self.auto_cmd is not None:
            cmd = self.auto_cmd
        # stop 或数据断流 -> 零速度

        self.pub.publish(cmd)

        self.counter += 1
        if self.counter % 25 == 0:
            self.pub_state.publish(String(data=self.mode))


def main(args=None):
    rclpy.init(args=args)
    node = CmdMux()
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

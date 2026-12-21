#!/usr/bin/env python3
"""六轴 IMU 串口节点：串口数据 -> sensor_msgs/Imu

串口 I/O 由本节点独占，命令解析与心跳由演练控制器负责：
  板子 -> PC : "@CMD mode auto|imu|stop" / "@CMD speed 1.0" / "@CMD view first|third"
  PC -> 板子 : "#S mode=auto speed=1.0 view=third"（每秒一次，# 开头 shell 会当注释忽略）

参数：
  port / baud / prefix / acc_unit / gyro_unit / frame_id / debug
"""
import re
import queue
import threading
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from geometry_msgs.msg import Point

try:
    import serial
except ImportError:
    serial = None

NUM = re.compile(r'[-+]?(?:\d+\.\d*|\d*\.\d+|\d+)(?:[eE][-+]?\d+)?')
G = 9.80665


class ImuSerial(Node):
    def __init__(self):
        super().__init__('imu_serial')

        self.declare_parameter('port', '/dev/ttyUSB0')
        self.declare_parameter('baud', 115200)
        self.declare_parameter('prefix', 'IMU')
        self.declare_parameter('acc_unit', 'mps2')
        self.declare_parameter('gyro_unit', 'radps')
        self.declare_parameter('acc_scale', 1.0)
        self.declare_parameter('gyro_scale', 1.0)
        self.declare_parameter('frame_id', 'imu_link')
        self.declare_parameter('debug', False)
        self.declare_parameter('scene', 'oval')

        self.port = self.get_parameter('port').value
        self.baud = int(self.get_parameter('baud').value)
        self.prefix = self.get_parameter('prefix').value
        self.acc_unit = self.get_parameter('acc_unit').value
        self.gyro_unit = self.get_parameter('gyro_unit').value
        self.acc_scale = float(self.get_parameter('acc_scale').value)
        self.gyro_scale = float(self.get_parameter('gyro_scale').value)
        self.frame_id = self.get_parameter('frame_id').value
        self.debug = bool(self.get_parameter('debug').value)
        self.scene = str(self.get_parameter('scene').value)
        if serial is None:
            self.get_logger().error('未安装 pyserial')
            raise RuntimeError('pyserial missing')

        self.pub = self.create_publisher(Imu, '/imu', 20)
        # One owner writes the PTY: status, alerts, acknowledgements and paths
        # all use the same paced queue. No other node opens /tmp/ttyV0.
        self.rx = self.create_publisher(String, '/drill/rx', 50)
        self.outbox = queue.Queue(maxsize=100)
        self.map_rows = queue.Queue(maxsize=5)  # periodic row repair; never delay controls
        self.create_subscription(String, '/drill/tx', self.enqueue, 50)
        self.create_subscription(Point, '/board_tap', self.on_board_tap, 10)
        self.running = True
        self.ser = None
        self.thread = threading.Thread(target=self.loop, daemon=True)
        self.thread.start()
        self.get_logger().info('串口桥：%s @ %d' % (self.port, self.baud))

    def enqueue(self, msg):
        line = msg.data
        if not line.startswith('#') or not line.isascii() or not line.isprintable() or len(line) >= 198:
            self.get_logger().warn('Rejected invalid serial frame')
            return
        target = self.map_rows if line.startswith('#COV ') else self.outbox
        try:
            target.put_nowait((time.monotonic(), line))
        except queue.Full:
            if target is self.outbox:
                self.get_logger().warn('板端发送队列已满')

    def discard_pending(self):
        """Drop the previous controller's frames when returning to standby."""
        for pending in (self.outbox, self.map_rows):
            while True:
                try:
                    pending.get_nowait()
                except queue.Empty:
                    break

    def on_board_tap(self, msg):
        if 0 <= msg.x < 320 and 0 <= msg.y < 480:
            self.enqueue(String(data=f'#TAP {int(msg.x)} {int(msg.y)}'))

    def loop(self):
        while self.running and rclpy.ok():
            try:
                with serial.Serial(self.port, self.baud, timeout=0.015, write_timeout=1) as ser:
                    self.ser = ser
                    self.get_logger().info('串口已打开：' + self.port)
                    buf = bytearray()
                    last_write = 0
                    while self.running and rclpy.ok():
                        now = time.monotonic()
                        pending = self.map_rows if self.outbox.empty() else self.outbox
                        if now-last_write >= 0.065 and not pending.empty():
                            try:
                                stamp, line = pending.get_nowait()
                            except queue.Empty:  # Session ended between empty() and get_nowait().
                                continue
                            if now-stamp < 1.8:
                                ser.write((line+'\n').encode('ascii'))
                                last_write = now
                        buf.extend(ser.read(ser.in_waiting or 1))
                        while b'\n' in buf:
                            frame, _, buf = buf.partition(b'\n')
                            text = frame.decode('ascii', 'ignore').strip()
                            if text.startswith(('@CMD ', '@MAP ', '@READY ', '@UI ')):
                                if not text.startswith(('@READY ', '@MAP ')):
                                    self.get_logger().info('STM32 ' + text)
                                self.rx.publish(String(data=text))
                            elif self.prefix and text.startswith(self.prefix):
                                self.parse_and_publish(text)
                        if len(buf) > 512:
                            buf.clear()
            except Exception as exc:
                if self.running and rclpy.ok():
                    self.get_logger().warn(f'串口异常：{exc}')
                    time.sleep(1)

    def parse_and_publish(self, line):
        nums = NUM.findall(line)
        if len(nums) < 6:
            return
        ax, ay, az, gx, gy, gz = (float(v) for v in nums[:6])

        if self.acc_unit == 'g':
            ax, ay, az = ax * G, ay * G, az * G
        if self.gyro_unit == 'dps':
            import math
            gx, gy, gz = (math.radians(gx), math.radians(gy), math.radians(gz))

        ax, ay, az = ax * self.acc_scale, ay * self.acc_scale, az * self.acc_scale
        gx, gy, gz = gx * self.gyro_scale, gy * self.gyro_scale, gz * self.gyro_scale

        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.linear_acceleration.x = ax
        msg.linear_acceleration.y = ay
        msg.linear_acceleration.z = az
        msg.angular_velocity.x = gx
        msg.angular_velocity.y = gy
        msg.angular_velocity.z = gz
        msg.orientation.w = 1.0
        self.pub.publish(msg)

    def shutdown(self):
        self.running = False
        self.thread.join(timeout=2)


def main(args=None):
    rclpy.init(args=args)
    node = ImuSerial()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

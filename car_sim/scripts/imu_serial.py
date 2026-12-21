#!/usr/bin/env python3
"""六轴 IMU 串口节点：串口数据 -> sensor_msgs/Imu

同时承担「板端界面」的通信：
  板子 -> PC : "@CMD mode auto|imu|stop" / "@CMD speed 1.0" / "@CMD view first|third"
  PC -> 板子 : "#S mode=auto speed=1.0 view=third"（每秒一次，# 开头 shell 会当注释忽略）

参数：
  port / baud / prefix / acc_unit / gyro_unit / frame_id / debug
"""
import re
import hashlib
from ament_index_python.packages import get_package_share_directory
from pathlib import Path
import threading
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import String, Float32, Bool
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Path as RosPath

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
        self.switching = False
        self.map_version = None
        if self.scene in ('warehouse', 'fire'):
            pgm = Path(get_package_share_directory('car_sim')) / 'config/warehouse_map.pgm'
            self.map_version = hashlib.sha256(pgm.read_bytes()).hexdigest()[:16]

        if serial is None:
            self.get_logger().error('未安装 pyserial')
            raise RuntimeError('pyserial missing')

        self.pub = self.create_publisher(Imu, '/imu', 20)
        self.pub_mode = self.create_publisher(String, '/control_mode', 10)
        self.pub_speed = self.create_publisher(Float32, '/speed_scale', 10)
        self.pub_view = self.create_publisher(String, '/view_mode', 10)
        self.pub_nav = self.create_publisher(String, '/board_nav_request', 10)

        self.fire = False
        self.car_x = 0.0
        self.car_y = 0.0
        self.mode = 'imu'
        self.speed = 1.0
        self.view = 'third'
        self.create_subscription(String, '/control_mode_state',
                                 self.on_mode_state, 10)
        self.create_subscription(Float32, '/speed_scale',
                                 self.on_speed_state, 10)
        self.create_subscription(Bool, '/fire_detected', self.on_fire_state, 10)
        self.create_subscription(PoseStamped, '/model/car/pose', self.on_car_pose, 20)
        self.create_subscription(RosPath, '/warehouse_path', self.on_warehouse_path, 10)
        self.create_subscription(Bool, '/nav_finished', self.on_nav_finished, 10)
        # 调试用：向板端模拟一次触摸（转发成 #TAP 状态行）
        self.create_subscription(Point, '/board_tap', self.on_board_tap, 10)

        self.debug_counter = 0
        self.ser = None
        self.running = True
        self.last_status = 0.0

        self.thread = threading.Thread(target=self.loop, daemon=True)
        self.thread.start()
        self.get_logger().info('imu_serial 启动：%s @ %d' % (self.port, self.baud))

    # ---------- 订阅回调 ----------
    def on_mode_state(self, msg):
        self.mode = msg.data.strip()

    def on_speed_state(self, msg):
        self.speed = float(msg.data)

    def on_fire_state(self, msg):
        self.fire = bool(msg.data)

    def on_car_pose(self, msg):
        self.car_x = float(msg.pose.position.x)
        self.car_y = float(msg.pose.position.y)

    def on_nav_finished(self, msg):
        if self.ser is not None and bool(msg.data):
            try:
                self.ser.write(b'#DONE\n')
            except Exception:
                pass

    def on_warehouse_path(self, msg):
        pts = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        if len(pts) < 2 or self.ser is None:
            return
        if len(pts) > 12:
            step = (len(pts) - 1) / 11.0
            pts = [pts[int(round(i * step))] for i in range(12)]
        parts = ['#PATH', str(len(pts))]
        for x, y in pts:
            parts.append('%d' % int(round(x * 100.0)))
            parts.append('%d' % int(round(y * 100.0)))
        try:
            self.ser.write((' '.join(parts) + '\n').encode())
        except Exception:
            pass

    def on_board_tap(self, msg):
        if self.ser is None:
            return
        try:
            self.ser.write(('#TAP %d %d\n' % (int(msg.x), int(msg.y))).encode())
            self.get_logger().info('调试点击：(%d, %d)' % (int(msg.x), int(msg.y)))
        except Exception:
            pass

    # ---------- 板端命令 ----------
    def handle_board_cmd(self, line):
        parts = line.strip().lstrip('@').split()
        if len(parts) < 2 or parts[0] != 'CMD':
            return
        what = parts[1]
        if what == 'home':
            self.pub_nav.publish(String(data='home'))
            self.get_logger().info('board home request')
            return
        if what == 'nav_cancel':
            self.pub_nav.publish(String(data='cancel'))
            self.get_logger().info('board nav cancelled')
            return
        if len(parts) < 3:
            return
        val = parts[2]
        if what == 'mode' and val in ('imu', 'auto', 'stop'):
            self.pub_mode.publish(String(data=val))
            self.get_logger().info('板端：切换模式 %s' % val)
        elif what == 'speed':
            try:
                v = float(val)
            except ValueError:
                return
            self.pub_speed.publish(Float32(data=v))
            self.get_logger().info('板端：设置速度 %.1f' % v)
        elif what == 'view' and val in ('first', 'third'):
            self.view = val
            self.pub_view.publish(String(data=val))
            self.get_logger().info('板端：切换视角 %s' % val)
        elif what == 'nav' and len(parts) >= 6:
            # Board map selection: coordinates are centimetres.
            try:
                vals = [int(float(parts[2 + i])) for i in range(4)]
            except (ValueError, IndexError):
                return
            self.pub_nav.publish(String(data='nav %d %d %d %d' % tuple(vals)))
            self.get_logger().info('board nav request: %s' % vals)
        elif what == 'goal' and len(parts) >= 4:
            try:
                x = int(float(parts[2]))
                y = int(float(parts[3]))
            except ValueError:
                return
            self.pub_nav.publish(String(data='goal %d %d' % (x, y)))
            self.get_logger().info('board goal request: %d %d' % (x, y))
        elif what == 'scene' and val in ('oval', 'race', 'warehouse', 'fire'):
            # Tapping the current scene again restarts it (useful after the
            # race car has stopped at the finish line).
            if self.switching:
                return
            self.switching = True
            self.scene = val
            self.fire = False
            self.get_logger().info('板端：切换场景 %s，重启仿真' % val)
            # The WSL supervisor keeps the PTY open while replacing the launch group.
            request = Path.home() / 'scene.request'
            tmp = request.with_suffix('.new')
            tmp.write_text(val)
            tmp.replace(request)

    # ---------- 主循环 ----------
    def loop(self):
        while self.running and rclpy.ok():
            try:
                if self.ser is None:
                    self.ser = serial.Serial(self.port, self.baud, timeout=1.0)
                    self.ser.reset_input_buffer()
                    self.get_logger().info('串口已打开：' + self.port)
                    if self.map_version:
                        self.ser.write(b'#MAP?\n')
                        self.get_logger().info('地图版本待核对，WSL=' + self.map_version)
                raw = self.ser.readline()
                if not raw:
                    self.send_status_if_due()
                    continue
                line = raw.decode('utf-8', errors='ignore').strip()
                if not line:
                    continue
                if line.startswith('@MAP ') and self.map_version:
                    version = line[5:].strip().lower()
                    if version == self.map_version:
                        self.get_logger().info('板端与 WSL 地图版本一致：' + version)
                    else:
                        self.get_logger().warn(f'地图版本不同：板端={version} WSL={self.map_version}')
                elif line.startswith('@'):
                    self.handle_board_cmd(line)
                elif self.prefix and line.startswith(self.prefix):
                    self.parse_and_publish(line)
                    if self.debug and self.debug_counter % 100 == 0:
                        self.get_logger().info('原始: ' + line[:120])
                    self.debug_counter += 1
                self.send_status_if_due()
            except Exception as exc:
                self.get_logger().warn('串口异常：%s' % exc)
                try:
                    if self.ser:
                        self.ser.close()
                except Exception:
                    pass
                self.ser = None
                time.sleep(1.0)

    def send_status_if_due(self):
        now = time.time()
        if now - self.last_status < 0.5:
            return
        self.last_status = now
        if self.ser is None:
            return
        try:
            self.ser.write(('#S mode=%s speed=%.1f view=%s scene=%s fire=%d carx=%d cary=%d\n'
                            % (self.mode, self.speed, self.view, self.scene,
                               1 if self.fire else 0,
                               int(round(self.car_x * 100.0)),
                               int(round(self.car_y * 100.0)))).encode())
        except Exception:
            pass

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
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass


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

#!/usr/bin/env python3
"""自动跑圈：用纯跟踪（Pure Pursuit）算法沿椭圆赛道循环行驶。

坐标系说明：
  里程计 /odom 的原点是小车出生点，而小车出生在世界坐标 (0, -b)。
  所以赛道在 odom 坐标系里就是「向下平移 b」的椭圆：
      x = A*cos(t),  y = B*sin(t) + B

节点只负责发布 /cmd_vel_auto，最终是否执行由 cmd_mux 根据模式决定。
"""
import math
from pathlib import Path
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path as RosPath
from std_msgs.msg import Float32, Bool


NORMAL_MAX = 0.8
EMERGENCY_MAX = 1.3
PACE_TIMEOUT = 0.5  # three missed 150 ms controller updates
BRAKE_ACCEL = 0.65  # reserve against the 1 m/s² drive limit
REACTION = 0.15  # pose, follower and mux latency, seconds


def braking_limit(distance, end_speed=0.0, decel=BRAKE_ACCEL):
    # Reserve v * REACTION before braking to end_speed. Never require a
    # lower speed than the restriction itself just to enter a narrow aisle.
    loss = decel * REACTION
    return max(end_speed, math.sqrt(loss**2 + end_speed**2 +
                                    2 * decel * max(0.0, distance)) - loss)


def aisle_limit(grid, start, goal, distance, speed):
    # The route grid already excludes a 45 cm vehicle envelope. Check for
    # another 50 cm of clearance around the current leg, not past a corner.
    margin = 10  # 5 cm cells; includes the east rack aisles
    narrow = 0.60
    if speed <= narrow:
        return speed
    horizon = speed * REACTION + (speed**2 - narrow**2) / (2 * BRAKE_ACCEL)
    mask = grid.walkable
    rows, cols = mask.shape
    dx, dy = (goal[0] - start[0]) / distance, (goal[1] - start[1]) / distance
    step = 0.05  # one map cell
    for i in range(math.ceil(min(distance, horizon) / step) + 1):
        ahead = min(i * step, distance)
        x, y = grid.cell(start[0] + dx * ahead, start[1] + dy * ahead)
        if (x < margin or y < margin or x + margin >= cols or y + margin >= rows or
                not mask[y-margin:y+margin+1, x-margin:x+margin+1].all()):
            return min(speed, braking_limit(ahead - step, narrow))
    return speed


def wrap_angle(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class AutoLap(Node):
    def __init__(self):
        super().__init__('auto_lap')

        self.declare_parameter('a', 4.2)
        self.declare_parameter('b', 2.6)
        self.declare_parameter('points', 180)
        self.declare_parameter('linear_speed', 0.42)
        self.declare_parameter('lookahead', 0.55)
        self.declare_parameter('max_angular', 1.2)
        self.declare_parameter('out_topic', '/cmd_vel_auto')
        self.declare_parameter('rate', 30.0)
        self.declare_parameter('odom_timeout', 0.6)
        self.declare_parameter('speed_scale', 1.0)
        self.declare_parameter('scene', 'oval')
        self.declare_parameter('path_file', '')

        self.A = float(self.get_parameter('a').value)
        self.B = float(self.get_parameter('b').value)
        n = int(self.get_parameter('points').value)
        self.v_target = float(self.get_parameter('linear_speed').value)
        self.lookahead = float(self.get_parameter('lookahead').value)
        self.max_w = float(self.get_parameter('max_angular').value)
        self.rate = float(self.get_parameter('rate').value)
        self.odom_timeout = float(self.get_parameter('odom_timeout').value)
        out_topic = self.get_parameter('out_topic').value
        self.scene = str(self.get_parameter('scene').value)
        self.closed = self.scene == 'oval'
        self.warehouse = self.scene in ('warehouse', 'fire')
        self.have_path = False

        if self.warehouse:
            self.path = []
            self.pace = 0.0
            self.grid = None
            try:
                from ament_index_python.packages import get_package_share_directory
                from route_grid import RouteGrid
                share = Path(get_package_share_directory('car_sim'))
                self.grid = RouteGrid(share / 'config/warehouse_map.pgm')
            except (ImportError, LookupError, OSError, ValueError) as error:
                self.get_logger().warn(f'无法检查通道净空，禁用应急提速: {error}')
            self.create_subscription(Float32, '/drill/pace', self.on_pace, 1)
        elif self.closed:
            self.path = []
            for i in range(n):
                t = -math.pi / 2.0 + 2.0 * math.pi * i / n
                self.path.append((self.A * math.cos(t),
                                  self.B * math.sin(t)))
        else:
            path_file = str(self.get_parameter('path_file').value)
            self.path = []
            with open(path_file, 'r') as f:
                for line in f:
                    line = line.strip()
                    if not line or line.startswith('#'):
                        continue
                    parts = line.split()
                    if len(parts) >= 2:
                        self.path.append((float(parts[0]), float(parts[1])))
            if len(self.path) < 2:
                raise RuntimeError('race path file is empty: ' + path_file)
        self.n = len(self.path)
        self.finished = False

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.have_odom = False
        self.last_odom = None

        self.prev_idx = 0
        self.laps = 0
        self.elapsed = 0.0

        self.pub = self.create_publisher(Twist, out_topic, 10)
        self.pub_finished = self.create_publisher(Bool, '/nav_finished', 10)
        self.create_subscription(PoseStamped, '/model/car/pose', self.on_pose, 20)
        self.create_subscription(RosPath, '/warehouse_path', self.on_warehouse_path, 10)
        self.rt_scale = None
        self.create_subscription(Float32, '/speed_scale', self.on_speed_scale, 10)
        self.timer = self.create_timer(1.0 / self.rate, self.tick)

        self.get_logger().info(
            'auto_lap 就绪：椭圆 a=%.1f b=%.1f，速度 %.2f m/s，前视 %.2f m'
            % (self.A, self.B, self.v_target, self.lookahead))

    def on_speed_scale(self, msg):
        self.rt_scale = float(msg.data)

    def on_pace(self, msg):
        # Absolute m/s, independent of the user's retained speed multiplier.
        value = float(msg.data)
        self.pace = min(value, EMERGENCY_MAX) if math.isfinite(value) and value > 0 else 0.0
        self.pace_until = time.monotonic() + PACE_TIMEOUT

    def on_pose(self, msg):
        p = msg.pose.position
        q = msg.pose.orientation
        self.x = p.x
        self.y = p.y
        self.yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                              1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.have_odom = True
        self.last_odom = self.get_clock().now()

    def on_warehouse_path(self, msg):
        if not self.warehouse:
            # The controller publishes an empty task on reset. A previous
            # race finish must not latch forever after the car returns home.
            if not msg.poses:
                self.finished = False
                self.laps = self.prev_idx = 0
                self.elapsed = 0.0
            return
        pts = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        self.path = pts
        self.n = len(pts)
        self.finished = False
        self.have_path = bool(pts)
        # For a controller-generated map route, pose 0 is the checked origin
        # of the first segment, not a goal to turn back to after braking.
        # Preserve standalone goals and legacy paths without a map frame.
        self.prev_idx = 1 if (len(pts) >= 2 and msg.header.frame_id == 'map' and
                              self.have_odom and math.hypot(self.x-pts[0][0], self.y-pts[0][1]) < .35) else 0
        self.aligning = True
        self.pub.publish(Twist())  # cancel any command left over from the old route
        if not pts:
            return
        self.pub_finished.publish(Bool(data=False))
        self.get_logger().info('warehouse path received: %d points' % len(pts))

    def warehouse_tick(self, cmd):
        if not self.have_path:
            self.pub.publish(cmd)
            return

        # Only consume points actually reached, even if the route doubles back
        # near the car or the final goal is already within the arrival radius.
        while self.prev_idx < self.n:
            tx, ty = self.path[self.prev_idx]
            dx, dy = tx - self.x, ty - self.y
            distance = math.hypot(dx, dy)
            tolerance = 0.07 if self.prev_idx == self.n - 1 else 0.035
            if distance > tolerance:
                break
            self.prev_idx += 1
            self.aligning = True
        else:
            self.have_path = False
            self.finished = True
            self.pub.publish(cmd)
            self.pub_finished.publish(Bool(data=True))
            return

        scale = self.rt_scale if self.rt_scale is not None \
            else float(self.get_parameter('speed_scale').value)
        speed = min(NORMAL_MAX, self.v_target * scale)
        if speed < 0.01:
            self.pub.publish(cmd)
            return
        pace = getattr(self, 'pace', 0.0)
        if pace and time.monotonic() >= self.pace_until:
            pace = 0.0

        # Correct cross-track error on this leg only. Never look through a
        # corner to the next leg, even when the next segment is very short.
        if self.prev_idx:
            ax, ay = self.path[self.prev_idx - 1]
            vx, vy = tx - ax, ty - ay
            length = math.hypot(vx, vy)
            if length > 1e-6:
                remaining = (dx * vx + dy * vy) / length
                back = max(0.0, min(length, remaining - min(self.lookahead, 0.35)))
                dx -= back * vx / length
                dy -= back * vy / length
        alpha = wrap_angle(math.atan2(dy, dx) - self.yaw)
        # Hysteresis prevents repeated switching between turning and driving.
        if abs(alpha) > 0.24:
            self.aligning = True
        elif abs(alpha) < 0.07:
            self.aligning = False
        cmd.angular.z = max(-self.max_w, min(self.max_w, 2.5 * alpha))
        if not self.aligning:
            room = distance - tolerance
            if pace:
                # Missing clearance data disables boosts, not a low fire cap.
                grid = getattr(self, 'grid', None)
                speed = min(speed, pace) if grid is None else aisle_limit(
                    grid, (self.x, self.y), (tx, ty), distance, pace)
                # Always stop at the waypoint. Start braking earlier for a
                # sharp bend or reversal, without steering onto the next leg.
                decel = BRAKE_ACCEL
                if self.prev_idx + 1 < self.n:
                    nx, ny = self.path[self.prev_idx + 1]
                    bend = wrap_angle(math.atan2(ny - ty, nx - tx) -
                                      math.atan2(ty - self.y, tx - self.x))
                    if abs(bend) > 0.5:
                        decel = 0.5
                brake = braking_limit(room, decel=decel)
            else:
                brake = math.sqrt(2 * BRAKE_ACCEL * room)
            cmd.linear.x = min(speed, max(0.04, brake), 1.8 * distance) * (1 - abs(alpha))
        self.pub.publish(cmd)

    def nearest_index(self):
        best = 0
        best_d = 1e9
        for i, (px, py) in enumerate(self.path):
            d = (px - self.x) ** 2 + (py - self.y) ** 2
            if d < best_d:
                best_d = d
                best = i
        return best, math.sqrt(best_d)

    def lookahead_point(self, idx):
        """沿路径向前找距离 >= lookahead 的点"""
        acc = 0.0
        i = idx
        if self.closed:
            for _ in range(self.n):
                j = (i + 1) % self.n
                px, py = self.path[i]
                nx, ny = self.path[j]
                acc += math.hypot(nx - px, ny - py)
                i = j
                if acc >= self.lookahead:
                    return self.path[i]
            return self.path[i]

        while i < self.n - 1:
            px, py = self.path[i]
            nx, ny = self.path[i + 1]
            acc += math.hypot(nx - px, ny - py)
            i += 1
            if acc >= self.lookahead:
                return self.path[i]
        return self.path[-1]

    def tick(self):
        cmd = Twist()
        if not self.have_odom:
            self.pub.publish(cmd)
            return

        age = (self.get_clock().now() - self.last_odom).nanoseconds * 1e-9
        if age > self.odom_timeout:
            self.pub.publish(cmd)
            return

        if self.warehouse:
            self.warehouse_tick(cmd)
            return

        idx, dist = self.nearest_index()

        if not self.closed:
            ex, ey = self.path[-1]
            finish_distance = math.hypot(self.x - ex, self.y - ey)
            if self.finished and finish_distance > 0.5:
                self.finished = False
            if not self.finished and finish_distance < 0.18:
                self.finished = True
                self.pub_finished.publish(Bool(data=True))
                self.get_logger().info('race scene: reached finish, stopped')
            if self.finished:
                self.pub.publish(cmd)
                return

        # 圈数统计：索引从大跨到小，说明越过起点
        if self.closed:
            if self.prev_idx > int(self.n * 0.7) and idx < int(self.n * 0.3) and self.elapsed > 3.0:
                self.laps += 1
                self.get_logger().info('完成第 %d 圈' % self.laps)
        self.prev_idx = idx
        self.elapsed += 1.0 / self.rate

        # 当前速度（含倍率）
        scale = self.rt_scale if self.rt_scale is not None \
            else float(self.get_parameter('speed_scale').value)
        v_base = self.v_target * scale
        if v_base < 0.01:
            self.pub.publish(cmd)
            return

        if dist > 0.6:
            # —— 回归模式：先原地转向赛道，再开过去（比边开边转快得多）——
            lx, ly = self.path[idx]
            dx, dy = lx - self.x, ly - self.y
            alpha = wrap_angle(math.atan2(dy, dx) - self.yaw)
            if abs(alpha) > 0.9:
                # 车头方向偏差大：先停车转向，避免越开越远
                cmd.linear.x = 0.0
                cmd.angular.z = math.copysign(self.max_w * 0.9, alpha)
            else:
                v = min(v_base, 0.5)
                look = max(0.5, min(1.2, dist))
                w = 2.0 * v * math.sin(alpha) / look
                cmd.linear.x = v
                cmd.angular.z = max(-self.max_w, min(self.max_w, w))
        else:
            lx, ly = self.lookahead_point(idx)
            dx, dy = lx - self.x, ly - self.y
            alpha = wrap_angle(math.atan2(dy, dx) - self.yaw)

            # 转角大时降速，防止冲出去
            v = v_base * max(0.35, 1.0 - 0.55 * abs(alpha) / 1.2)
            # 纯跟踪曲率控制
            w = 2.0 * v * math.sin(alpha) / self.lookahead
            w = max(-self.max_w, min(self.max_w, w))
            cmd.linear.x = v
            cmd.angular.z = w

        # Preserve the former drive saturation after the original track law.
        cmd.linear.x = min(cmd.linear.x, NORMAL_MAX)
        self.pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = AutoLap()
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

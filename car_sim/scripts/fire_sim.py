#!/usr/bin/env python3
"""Fire scene: random warehouse fire, escape path and board alarm state.

The fire is spawned at a random free warehouse cell.  For this simulation the
car is treated as receiving the fire alarm immediately (the car has no real
flame sensor in Gazebo); it plans an A* escape path from its current pose to
the safe room and switches to auto mode.  Once the car reaches the safe room,
/fire_detected goes false, which stops the board's sound/light alarm.
"""
import heapq
import math
import os
import random
import subprocess
from pathlib import Path

import numpy as np
import rclpy
from PIL import Image
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path as RosPath
from rclpy.duration import Duration
from rclpy.node import Node
from std_msgs.msg import Bool, String

from view_control import GZ  # noqa: F401  (same gz executable lookup)


class FireSim(Node):
    def __init__(self):
        super().__init__('fire_sim')
        self.declare_parameter('map_file', '')
        self.declare_parameter('exit_x', 0.0)
        self.declare_parameter('exit_y', 14.5)
        self.declare_parameter('spawn_delay', 0.6)
        self.map_file = self.get_parameter('map_file').value
        if not self.map_file:
            self.map_file = str(Path(get_package_share_directory('car_sim')) / 'config' / 'warehouse_map.pgm')
        self.exit_world = (float(self.get_parameter('exit_x').value),
                           float(self.get_parameter('exit_y').value))
        self.spawn_delay = float(self.get_parameter('spawn_delay').value)
        self.origin_x, self.origin_y, self.res = -14.3, -15.5, 0.05
        self.arr = np.array(Image.open(self.map_file).convert('L'))
        self.h, self.w = self.arr.shape
        self.blocked = self.arr < 250
        self.walk = ~self._inflate(self.blocked, 6)
        self.start_time = self.get_clock().now()
        self.car = None
        self.fire_done = False
        self.path_sent = False
        self.fire_px = None
        self.safe_x = 0.0
        self.safe_y = 14.5

        self.pub_path = self.create_publisher(RosPath, '/warehouse_path', 10)
        self.pub_mode = self.create_publisher(String, '/control_mode', 10)
        self.pub_fire = self.create_publisher(Bool, '/fire_detected', 10)
        self.create_subscription(PoseStamped, '/model/car/pose', self.on_pose, 20)
        self.timer = self.create_timer(0.2, self.tick)
        self.get_logger().info('fire_sim ready: map=%s exit=%s' % (self.map_file, self.exit_world))

    def _inflate(self, blocked, radius):
        infl = blocked.copy()
        for dy in range(-radius, radius + 1):
            for dx in range(-radius, radius + 1):
                if dx * dx + dy * dy > radius * radius:
                    continue
                ys = slice(max(0, dy), self.h + min(0, dy))
                xs = slice(max(0, dx), self.w + min(0, dx))
                yt = slice(max(0, -dy), self.h + min(0, -dy))
                xt = slice(max(0, -dx), self.w + min(0, -dx))
                infl[ys, xs] |= blocked[yt, xt]
        return infl

    def to_cell(self, x, y):
        return (int(round((x - self.origin_x) / self.res - 0.5)),
                int(round((y - self.origin_y) / self.res - 0.5)))

    def to_world(self, col, row):
        return (self.origin_x + (col + 0.5) * self.res,
                self.origin_y + (row + 0.5) * self.res)

    def nearest_free(self, col, row):
        if 0 <= row < self.h and 0 <= col < self.w and self.walk[row, col]:
            return col, row
        for r in range(1, 60):
            for dy in range(-r, r + 1):
                for dx in range(-r, r + 1):
                    if max(abs(dx), abs(dy)) != r:
                        continue
                    x, y = col + dx, row + dy
                    if 0 <= y < self.h and 0 <= x < self.w and self.walk[y, x]:
                        return x, y
        return None

    def on_pose(self, msg):
        p = msg.pose.position
        q = msg.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.car = (p.x, p.y, yaw)

    def astar(self, start, goal):
        sx, sy = start
        gx, gy = goal
        if not self.walk[sy, sx] or not self.walk[gy, gx]:
            return None
        nbrs = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
                (-1, -1, 1.4142), (-1, 1, 1.4142), (1, -1, 1.4142), (1, 1, 1.4142)]
        q = [(0.0, 0.0, sx, sy)]
        gs = {(sx, sy): 0.0}
        came = {}
        while q:
            _, g, x, y = heapq.heappop(q)
            if (x, y) == (gx, gy):
                path = [(x, y)]
                while (x, y) != (sx, sy):
                    x, y = came[(x, y)]
                    path.append((x, y))
                path.reverse()
                return path
            if g > gs.get((x, y), 1e30) + 1e-9:
                continue
            for dx, dy, c in nbrs:
                nx, ny = x + dx, y + dy
                if nx < 0 or ny < 0 or nx >= self.w or ny >= self.h:
                    continue
                if not self.walk[ny, nx]:
                    continue
                ng = g + c
                if ng < gs.get((nx, ny), 1e30):
                    gs[(nx, ny)] = ng
                    came[(nx, ny)] = (x, y)
                    heapq.heappush(q, (ng + math.hypot(gx - nx, gy - ny), ng, nx, ny))
        return None

    def simplify(self, path):
        if not path:
            return path
        def clear(a, b):
            x0, y0 = a
            x1, y1 = b
            dx, dy = abs(x1 - x0), abs(y1 - y0)
            sx = 1 if x0 < x1 else -1
            sy = 1 if y0 < y1 else -1
            err = dx - dy
            while True:
                if not self.walk[y0, x0]:
                    return False
                if (x0, y0) == (x1, y1):
                    return True
                e2 = 2 * err
                if e2 > -dy:
                    err -= dy
                    x0 += sx
                if e2 < dx:
                    err += dx
                    y0 += sy
        out = [path[0]]
        i = 0
        while i < len(path) - 1:
            j = len(path) - 1
            while j > i + 1 and not clear(path[i], path[j]):
                j -= 1
            out.append(path[j])
            i = j
        return out

    def spawn_fire(self):
        # Random free cell inside the warehouse, away from the safe room.
        for _ in range(200):
            col = random.randint(0, self.w - 1)
            row = random.randint(0, self.h - 1)
            x, y = self.to_world(col, row)
            if -3.0 <= x <= 3.0 and -5.0 <= y <= 5.0 and self.walk[row, col] and (self.car is None or (x-self.car[0])**2 + (y-self.car[1])**2 > 1.5):
                self.fire_px = (col, row)
                break
        if self.fire_px is None:
            self.fire_px = self.to_cell(0.0, 0.0)
        x, y = self.to_world(*self.fire_px)
        fire_sdf = str(Path(get_package_share_directory('car_sim')) / 'worlds' / 'fire.sdf')
        try:
            subprocess.run(['ros2', 'run', 'ros_gz_sim', 'create',
                            '-name', 'fire', '-file', fire_sdf,
                            '-x', '%.2f' % x, '-y', '%.2f' % y, '-z', '0.05'],
                           capture_output=True, text=True, timeout=12)
        except Exception as exc:
            self.get_logger().warn('fire spawn failed: %s' % exc)
        self.get_logger().info('fire at world (%.2f, %.2f)' % (x, y))

    def publish_path(self, path):
        msg = RosPath()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        for col, row in path:
            x, y = self.to_world(col, row)
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x = x
            ps.pose.position.y = y
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)
        self.pub_path.publish(msg)
        self.pub_mode.publish(String(data='auto'))
        # Send the route to the board as compact centimetre coordinates.
        pts = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        if len(pts) > 12:
            step = (len(pts) - 1) / 11.0
            pts = [pts[int(round(i * step))] for i in range(12)]
        parts = ['#PATH', str(len(pts))]
        for x, y in pts:
            parts.append('%d' % int(round(x * 100.0)))
            parts.append('%d' % int(round(y * 100.0)))
        try:
            with open('/tmp/ttyV0', 'wb', buffering=0) as f:
                f.write((' '.join(parts) + '\n').encode())
        except OSError:
            pass
        self.get_logger().info('escape path: %d points' % len(path))

    def tick(self):
        if self.fire_done:
            return
        if self.get_clock().now() - self.start_time < Duration(seconds=self.spawn_delay):
            return
        if self.car is None:
            return
        if self.fire_px is None:
            self.spawn_fire()
            self.pub_fire.publish(Bool(data=True))
            self.get_logger().info('flame detected')
        # stop the alarm once the car is in the safe room
        x, y, _ = self.car
        if y > 12.4 and abs(x) < 2.2:
            self.fire_done = True
            self.pub_fire.publish(Bool(data=False))
            self.get_logger().info('car reached safe room; fire alarm cleared')
            return
        if not self.path_sent:
            start = self.nearest_free(*self.to_cell(x, y))
            goal = self.nearest_free(*self.to_cell(*self.exit_world))
            if start and goal:
                path = self.astar(start, goal)
                if path:
                    self.publish_path(self.simplify(path))
                    self.path_sent = True


def main(args=None):
    rclpy.init(args=args)
    node = FireSim()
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

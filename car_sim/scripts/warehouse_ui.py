#!/usr/bin/env python3
"""Warehouse map / A* UI for the simulation car.

Displays the detailed SLAM map from the training project, lets the user choose
a start and a goal by clicking, plans an 8-connected A* route, teleports the car
to the start, publishes the path and switches the car to auto mode.
"""
import heapq
import math
import os
import subprocess
import threading
import tkinter as tk
from pathlib import Path

import numpy as np
import rclpy
from PIL import Image, ImageTk
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path as RosPath
from rclpy.node import Node
from std_msgs.msg import String

from view_control import GZ  # reuse the same gz executable lookup


class WarehousePlanner(Node):
    def __init__(self):
        super().__init__('warehouse_ui')
        self.pub_path = self.create_publisher(RosPath, '/warehouse_path', 10)
        self.pub_mode = self.create_publisher(String, '/control_mode', 10)
        self.pose = None
        self.nav_cb = None
        self.create_subscription(PoseStamped, '/model/car/pose', self.on_pose, 20)
        self.create_subscription(String, '/board_nav_request', self.on_board_nav, 10)

    def on_board_nav(self, msg):
        if self.nav_cb is not None:
            self.nav_cb(msg.data)

    def on_pose(self, msg):
        p = msg.pose.position
        q = msg.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.pose = (p.x, p.y, yaw)

    def publish_path(self, points):
        msg = RosPath()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        for x, y in points:
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x = x
            ps.pose.position.y = y
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)
        self.pub_path.publish(msg)
        self.pub_mode.publish(String(data='auto'))
        # The board draws the planned route from a compact #PATH line.  Write
        # it directly to the VM PTY as well (more reliable than relying on
        # imu_serial's callback ordering).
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


class PlannerWindow:
    def __init__(self, root):
        self.root = root
        self.root.title('仓库路径规划 - 左键选起点 / 右键选终点')
        self.root.geometry('650x700+50+30')
        self.root.resizable(False, False)
        self.canvas = tk.Canvas(root, width=587, height=624, bg='white',
                                highlightthickness=0)
        self.canvas.pack(side='top')
        bar = tk.Frame(root)
        bar.pack(side='top', fill='x')
        tk.Button(bar, text='规划并出发', command=self.plan_and_go).pack(side='left', padx=8, pady=6)
        tk.Button(bar, text='清除选择', command=self.clear).pack(side='left', pady=6)
        tk.Button(bar, text='出口终点', command=self.set_exit_goal).pack(side='left', padx=8, pady=6)
        self.status = tk.Label(bar, text='请选择起点和终点', anchor='w')
        self.status.pack(side='left', padx=10, fill='x', expand=True)

        self.yaw_origin, self.resolution = -15.5, 0.05
        self.yaw_origin_x = -14.3
        self.map_path = Path(get_package_share_directory('car_sim')) / 'config' / 'warehouse_map.pgm'
        im = Image.open(self.map_path).convert('L')
        self.arr = np.array(im)
        h, w = self.arr.shape
        rgb = np.zeros((h, w, 3), dtype=np.uint8)
        rgb[self.arr >= 250] = (248, 248, 248)
        rgb[(self.arr > 0) & (self.arr < 250)] = (190, 190, 190)
        rgb[self.arr == 0] = (20, 20, 20)
        self.image = ImageTk.PhotoImage(Image.fromarray(rgb))
        self.canvas.create_image(0, 0, anchor='nw', image=self.image)

        # Free cells, with the unknown/gray area treated as blocked.  Inflate
        # the obstacles by roughly the car half-width plus a safety margin.
        free = self.arr >= 250
        blocked = ~free
        infl = blocked.copy()
        for dy in range(-9, 10):
            for dx in range(-9, 10):
                if dx * dx + dy * dy > 81:
                    continue
                ys = slice(max(0, dy), h + min(0, dy))
                xs = slice(max(0, dx), w + min(0, dx))
                yt = slice(max(0, -dy), h + min(0, -dy))
                xt = slice(max(0, -dx), w + min(0, -dx))
                infl[ys, xs] |= blocked[yt, xt]
        self.walkable = ~infl
        self.start = None
        self.goal = None
        self.path = []
        self.path_item = None
        self.markers = []
        self.exit_px = self.to_pixel(0.0, 14.5)

        self.canvas.bind('<Button-1>', self.on_left)
        self.canvas.bind('<Button-3>', self.on_right)
        self.root.protocol('WM_DELETE_WINDOW', self.on_close)

        self.node = WarehousePlanner()
        self.node.nav_cb = self.on_board_nav
        self.thread = threading.Thread(target=self._spin, daemon=True)
        self.thread.start()
        self.draw_markers()
        self.root.after(150, self.update_robot)

    def _spin(self):
        while rclpy.ok():
            rclpy.spin_once(self.node, timeout_sec=0.1)

    def to_world(self, col, row):
        return (self.yaw_origin_x + (col + 0.5) * self.resolution,
                self.yaw_origin + (row + 0.5) * self.resolution)

    def to_pixel(self, x, y):
        return (int(round((x - self.yaw_origin_x) / self.resolution - 0.5)),
                int(round((y - self.yaw_origin) / self.resolution - 0.5)))

    def nearest_walkable(self, col, row):
        if 0 <= row < self.arr.shape[0] and 0 <= col < self.arr.shape[1] and self.walkable[row, col]:
            return col, row
        for r in range(1, 40):
            best = None
            for dy in range(-r, r + 1):
                for dx in range(-r, r + 1):
                    if max(abs(dx), abs(dy)) != r:
                        continue
                    x, y = col + dx, row + dy
                    if 0 <= y < self.arr.shape[0] and 0 <= x < self.arr.shape[1] and self.walkable[y, x]:
                        best = (x, y)
                        break
                if best:
                    return best
        return None

    def on_left(self, event):
        p = self.nearest_walkable(event.x, event.y)
        if p:
            self.start = p
            self.status.config(text='起点已设，请右键选择终点')
            self.draw_markers()
        else:
            self.status.config(text='这里不可通行')

    def on_right(self, event):
        p = self.nearest_walkable(event.x, event.y)
        if p:
            self.goal = p
            self.status.config(text='终点已设，点击“规划并出发”')
            self.draw_markers()
        else:
            self.status.config(text='这里不可通行')

    def clear(self):
        self.start = None
        self.goal = None
        self.path = []
        if self.path_item:
            self.canvas.delete(self.path_item)
            self.path_item = None
        self.draw_markers()
        self.status.config(text='请选择起点和终点')

    def set_exit_goal(self):
        self.goal = self.nearest_walkable(*self.exit_px)
        self.status.config(text='终点已设为出口，点击“规划并出发”')
        self.draw_markers()

    def draw_markers(self):
        for item in self.markers:
            self.canvas.delete(item)
        self.markers = []
        if self.start:
            x, y = self.start
            self.markers.append(self.canvas.create_oval(x - 9, y - 9, x + 9, y + 9,
                                                        outline='#008800', width=3, tags='marker'))
        if self.goal:
            x, y = self.goal
            self.markers.append(self.canvas.create_oval(x - 9, y - 9, x + 9, y + 9,
                                                        outline='#cc0000', width=3, tags='marker'))
        # Permanently mark the fire exit at the end of the escape corridor.
        ex, ey = self.exit_px
        self.markers.append(self.canvas.create_rectangle(ex - 13, ey - 9, ex + 13, ey + 9,
                                                         outline='#00a040', width=2, tags='marker'))
        self.markers.append(self.canvas.create_text(ex, ey - 16, text='EXIT',
                                                    fill='#007a30', tags='marker'))
        if self.start and self.goal and self.path:
            self.draw_path()

    def draw_path(self):
        if self.path_item:
            self.canvas.delete(self.path_item)
        if not self.path:
            self.path_item = None
            return
        coords = []
        for col, row in self.path:
            coords.extend((col, row))
        self.path_item = self.canvas.create_line(*coords, fill='#1565c0', width=3, tags='path')

    def astar(self, start, goal):
        h, w = self.walkable.shape
        sx, sy = start
        gx, gy = goal
        if not self.walkable[sy, sx] or not self.walkable[gy, gx]:
            return None
        nbrs = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
                (-1, -1, 1.4142), (-1, 1, 1.4142), (1, -1, 1.4142), (1, 1, 1.4142)]
        open_q = [(0.0, 0.0, sx + sy * w, sx, sy)]
        g_score = {(sx, sy): 0.0}
        came = {}
        while open_q:
            _, g, _, x, y = heapq.heappop(open_q)
            if (x, y) == (gx, gy):
                path = [(x, y)]
                while (x, y) != (sx, sy):
                    x, y = came[(x, y)]
                    path.append((x, y))
                path.reverse()
                return path
            if g > g_score.get((x, y), 1e30) + 1e-9:
                continue
            for dx, dy, cost in nbrs:
                nx, ny = x + dx, y + dy
                if nx < 0 or ny < 0 or nx >= w or ny >= h:
                    continue
                if not self.walkable[ny, nx]:
                    continue
                ng = g + cost
                key = (nx, ny)
                if ng < g_score.get(key, 1e30):
                    g_score[key] = ng
                    came[key] = (x, y)
                    f = ng + math.hypot(gx - nx, gy - ny)
                    heapq.heappush(open_q, (f, ng, nx + ny * w, nx, ny))
        return None

    def line_clear(self, a, b):
        x0, y0 = a
        x1, y1 = b
        dx, dy = abs(x1 - x0), abs(y1 - y0)
        sx = 1 if x0 < x1 else -1
        sy = 1 if y0 < y1 else -1
        err = dx - dy
        while True:
            if not self.walkable[y0, x0]:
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

    def simplify(self, path):
        if not path:
            return path
        out = [path[0]]
        i = 0
        while i < len(path) - 1:
            j = len(path) - 1
            while j > i + 1 and not self.line_clear(path[i], path[j]):
                j -= 1
            out.append(path[j])
            i = j
        return out

    def plan_and_go(self, teleport=True):
        if not self.start or not self.goal:
            self.status.config(text='请先设置起点和终点')
            return
        self.status.config(text='正在规划路径...')
        self.root.update_idletasks()
        raw = self.astar(self.start, self.goal)
        if not raw:
            self.status.config(text='没有找到可行路径')
            return
        self.path = self.simplify(raw)
        self.draw_path()
        world = [self.to_world(c, r) for c, r in self.path]
        if len(world) < 2:
            self.status.config(text='路径太短')
            return
        # Teleport the car to the selected start, face along the first segment.
        sx, sy = world[0]
        yaw = math.atan2(world[1][1] - sy, world[1][0] - sx)
        req = ('name: "car", position { x: %.4f y: %.4f z: 0.155 }, '
               'orientation { z: %.6f w: %.6f }'
               % (sx, sy, math.sin(yaw / 2.0), math.cos(yaw / 2.0)))
        cmd = [GZ, 'service', '-s', '/world/default/set_pose',
               '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
               '--timeout', '3000', '--req', req]
        if teleport:
            try:
                subprocess.run(cmd, capture_output=True, text=True, timeout=4)
            except Exception as exc:
                self.status.config(text='传送失败：%s' % exc)
                return
            import time
            time.sleep(0.35)
        self.node.publish_path(world)
        self.status.config(text='路径已发送，共 %d 个点' % len(world))

    def update_robot(self):
        if not self.node.pose:
            self.root.after(150, self.update_robot)
            return
        x, y, yaw = self.node.pose
        col, row = self.to_pixel(x, y)
        self.canvas.delete('robot')
        if 0 <= col < self.arr.shape[1] and 0 <= row < self.arr.shape[0]:
            r = 7
            self.canvas.create_oval(col - r, row - r, col + r, row + r,
                                    fill='#1565c0', outline='#0d47a1', tags='robot')
            ex = col + 14 * math.cos(-yaw)
            ey = row + 14 * math.sin(-yaw)
            self.canvas.create_line(col, row, ex, ey, fill='#0d47a1', width=3, tags='robot')
        self.root.after(150, self.update_robot)

    def on_board_nav(self, data):
        self.root.after(0, self._board_nav, data)

    def _board_nav(self, data):
        parts = data.split()
        if parts and parts[0] == 'cancel':
            self.clear()
            return
        if parts and parts[0] == 'home':
            self.teleport_car(0.0, 0.0, 0.0)
            self.node.pub_mode.publish(String(data='stop'))
            self.clear()
            self.status.config(text='已回到原点')
            return
        if parts and parts[0] == 'goal' and len(parts) == 3:
            try:
                gx, gy = float(parts[1]) / 100.0, float(parts[2]) / 100.0
            except ValueError:
                return
            g = self.nearest_walkable(*self.to_pixel(gx, gy))
            if not g:
                self.status.config(text='板端终点不可通行')
                return
            pose = self.node.pose
            if not pose:
                self.status.config(text='等待小车位置')
                return
            s = self.nearest_walkable(*self.to_pixel(pose[0], pose[1]))
            if not s:
                self.status.config(text='小车当前位置不可用')
                return
            self.start = s
            self.goal = g
            self.status.config(text='板端终点已选，正在规划')
            self.draw_markers()
            self.plan_and_go(teleport=False)
            return
        if len(parts) != 5 or parts[0] != 'nav':
            return
        try:
            vals = [float(v) / 100.0 for v in parts[1:]]
        except ValueError:
            return
        s = self.nearest_walkable(*self.to_pixel(vals[0], vals[1]))
        g = self.nearest_walkable(*self.to_pixel(vals[2], vals[3]))
        if not s or not g:
            self.status.config(text='板端选点不可通行')
            return
        self.start = s
        self.goal = g
        self.status.config(text='板端已选点，正在规划')
        self.draw_markers()
        self.plan_and_go()

    def teleport_car(self, x, y, yaw):
        req = ('name: "car", position { x: %.4f y: %.4f z: 0.155 }, '
               'orientation { z: %.6f w: %.6f }'
               % (x, y, math.sin(yaw / 2.0), math.cos(yaw / 2.0)))
        cmd = [GZ, 'service', '-s', '/world/default/set_pose',
               '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
               '--timeout', '3000', '--req', req]
        try:
            subprocess.run(cmd, capture_output=True, text=True, timeout=4)
        except Exception:
            pass

    def on_close(self):
        rclpy.shutdown()
        self.root.destroy()


def main():
    rclpy.init()
    root = tk.Tk()
    win = PlannerWindow(root)
    try:
        root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            win.node.destroy_node()
        except Exception:
            pass


if __name__ == '__main__':
    main()

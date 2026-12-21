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
        self.root.title('仓库路径规划 · ATK')
        sw, sh = root.winfo_screenwidth(), root.winfo_screenheight()
        height = max(510, sh - 150)
        width = max(420, int(height * 0.58))
        root.geometry(f'{width}x{height}+{max(0, sw-width-60)}+45')
        root.minsize(410, 490)
        root.configure(bg='#f1f5f9')
        root.option_add('*Font', ('WenQuanYi Zen Hei', 11))
        self.north_up = True
        self.viewport = None
        self.resize_job = None
        top = tk.Frame(root, bg='#162f44', padx=12, pady=8)
        top.pack(fill='x')
        self.heading = tk.Label(top, text='出口朝上  ·  +Y ↑', fg='white', bg='#162f44')
        self.heading.pack(side='left')
        self.orientation = tk.Button(top, text='板端方向', command=self.flip_view)
        self.orientation.pack(side='right', padx=(6, 0))
        tk.Button(top, text='恢复俯视', command=self.reset_camera).pack(side='right')
        bottom = tk.Frame(root, bg='#f1f5f9', padx=12, pady=8)
        bottom.pack(side='bottom', fill='x')
        self.status = tk.Label(bottom, text='左键选起点，右键选终点', anchor='w',
                               bg='#f1f5f9', fg='#254764')
        self.status.pack(fill='x', pady=(0, 6))
        bar = tk.Frame(bottom, bg='#f1f5f9')
        bar.pack(fill='x')
        tk.Button(bar, text='设为出口', command=self.set_exit_goal).pack(side='left')
        tk.Button(bar, text='清除选择', command=self.clear).pack(side='left', padx=6)
        tk.Button(bar, text='规划并出发', command=self.plan_and_go, bg='#0b6680',
                  fg='white', activebackground='#125379', activeforeground='white').pack(side='right')
        tk.Label(root, text='深蓝：实体  ·  浅灰：安全边界  ·  白色：可选', bg='#f1f5f9',
                 fg='#415972', pady=4).pack(side='top', fill='x')
        self.canvas = tk.Canvas(root, width=1, height=1, bg='#e3ebf2', highlightthickness=0)
        self.canvas.pack(fill='both', expand=True)

        self.yaw_origin, self.resolution = -15.5, 0.05
        self.yaw_origin_x = -14.3
        self.map_path = Path(get_package_share_directory('car_sim')) / 'config' / 'warehouse_map.pgm'
        im = Image.open(self.map_path).convert('L')
        self.arr = np.array(im)
        print(f'Warehouse map: {self.map_path}, size={im.size}, occupied={np.count_nonzero(self.arr == 0)}', flush=True)
        h, w = self.arr.shape
        rgb = np.zeros((h, w, 3), dtype=np.uint8)
        rgb[self.arr >= 250] = (255, 255, 255)
        rgb[(self.arr > 0) & (self.arr < 250)] = (227, 235, 242)
        rgb[self.arr == 0] = (32, 55, 75)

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
        rgb[free & infl] = (210, 222, 230)
        rows, cols = np.where(free | (self.arr == 0))
        self.crop = (max(0, cols.min()-7), max(0, rows.min()-7),
                     min(w, cols.max()+8), min(h, rows.max()+8))
        self.base_image = Image.fromarray(rgb).crop(self.crop)
        self.start = None
        self.goal = None
        self.path = []
        self.path_item = None
        self.markers = []
        self.exit_px = self.to_pixel(0.0, 14.5)

        self.canvas.bind('<Configure>', self.on_resize)
        self.canvas.bind('<Button-1>', self.on_left)
        self.canvas.bind('<Button-3>', self.on_right)
        self.root.protocol('WM_DELETE_WINDOW', self.on_close)

        self.node = WarehousePlanner()
        self.node.nav_cb = self.on_board_nav
        self.camera = self.node.create_publisher(String, '/view_mode', 10)
        self.thread = threading.Thread(target=self._spin, daemon=True)
        self.thread.start()
        self.root.after(150, self.update_robot)
        self.root.after(3200, self.arrange_windows)

    def arrange_windows(self, retries=5):
        script = Path('/project/wsl_scripts/window_layout.py')
        if not script.is_file() or not os.environ.get('CAR_WS'):
            return
        proc = subprocess.run(['python3', '-I', str(script)], capture_output=True, timeout=3)
        if proc.returncode and retries:
            self.root.after(1300, self.arrange_windows, retries-1)

    def reset_camera(self):
        self.north_up = True
        self.render_map()
        self.camera.publish(String(data='overview'))
        self.status.config(text='已请求 Gazebo 恢复仓库俯视')

    def flip_view(self):
        self.north_up = not self.north_up
        self.render_map()

    def on_resize(self, event):
        if self.resize_job is not None:
            self.root.after_cancel(self.resize_job)
        self.resize_job = self.root.after(45, self.render_map)

    def render_map(self):
        self.resize_job = None
        cw, ch = self.canvas.winfo_width(), self.canvas.winfo_height()
        if min(cw, ch) < 10:
            return
        w, h = self.base_image.size
        scale = min(cw / w, ch / h)
        iw, ih = max(1, round(w * scale)), max(1, round(h * scale))
        x, y = (cw - iw) // 2, (ch - ih) // 2
        self.viewport = x, y, iw / w, ih / h
        source = self.base_image.transpose(Image.Transpose.FLIP_TOP_BOTTOM) if self.north_up else self.base_image
        self.image = ImageTk.PhotoImage(source.resize((iw, ih), Image.Resampling.NEAREST))
        self.canvas.delete('base')
        self.canvas.create_image(x, y, anchor='nw', image=self.image, tags='base')
        self.canvas.tag_lower('base')
        self.heading.config(text='出口朝上  ·  +Y ↑' if self.north_up else '旧板方向  ·  +Y ↓')
        self.orientation.config(text='旧板方向' if self.north_up else '仿真方向')
        self.draw_markers()
        self.draw_robot()

    def screen_point(self, col, row):
        # Map cell centres, not cell edges, to the scaled image on the canvas.
        x, y, sx, sy = self.viewport
        left, top, _, bottom = self.crop
        i = bottom - 1 - row if self.north_up else row - top
        return x + (col - left + 0.5) * sx, y + (i + 0.5) * sy

    def clicked_cell(self, event):
        if self.viewport is None:
            return None
        x, y, sx, sy = self.viewport
        left, top, right, bottom = self.crop
        col = left + math.floor((event.x + 0.5 - x) / sx)
        i = math.floor((event.y + 0.5 - y) / sy)
        row = bottom - 1 - i if self.north_up else top + i
        if left <= col < right and top <= row < bottom and self.walkable[row, col]:
            return col, row
        return None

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
        p = self.clicked_cell(event)
        if p:
            self.path = []
            self.start = p
            self.status.config(text='起点已设，请右键选择终点')
            self.draw_markers()
        else:
            self.status.config(text='请选择白色区域，避开障碍和安全边界')

    def on_right(self, event):
        p = self.clicked_cell(event)
        if p:
            self.path = []
            self.goal = p
            self.status.config(text='终点已设，点击“规划并出发”')
            self.draw_markers()
        else:
            self.status.config(text='请选择白色区域，避开障碍和安全边界')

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
        self.path = []
        self.goal = self.nearest_walkable(*self.exit_px)
        self.status.config(text='终点已设为出口，点击“规划并出发”')
        self.draw_markers()

    def draw_markers(self):
        if self.viewport is None:
            return
        for item in self.markers:
            self.canvas.delete(item)
        self.markers = []
        if self.start:
            x, y = self.screen_point(*self.start)
            self.markers.append(self.canvas.create_oval(x - 9, y - 9, x + 9, y + 9,
                                                        outline='#008800', width=3, tags='marker'))
        if self.goal:
            x, y = self.screen_point(*self.goal)
            self.markers.append(self.canvas.create_oval(x - 9, y - 9, x + 9, y + 9,
                                                        outline='#cc0000', width=3, tags='marker'))
        # Permanently mark the fire exit at the end of the escape corridor.
        ex, ey = self.screen_point(*self.exit_px)
        self.markers.append(self.canvas.create_rectangle(ex - 13, ey - 9, ex + 13, ey + 9,
                                                         outline='#00a040', width=2, tags='marker'))
        self.markers.append(self.canvas.create_text(ex, ey + (17 if self.north_up else -17), text='EXIT',
                                                    fill='#007a30', tags='marker'))
        self.draw_path()

    def draw_path(self):
        if self.path_item:
            self.canvas.delete(self.path_item)
        if len(self.path) < 2 or self.viewport is None:
            self.path_item = None
            return
        coords = []
        for col, row in self.path:
            coords.extend(self.screen_point(col, row))
        self.path_item = self.canvas.create_line(*coords, fill='#1565c0', width=3, tags='path')
        self.canvas.tag_raise('marker')
        self.canvas.tag_raise('robot')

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
        self.draw_robot()
        self.root.after(150, self.update_robot)

    def draw_robot(self):
        if not self.node.pose or self.viewport is None:
            return
        x, y, yaw = self.node.pose
        col, row = self.to_pixel(x, y)
        self.canvas.delete('robot')
        if 0 <= col < self.arr.shape[1] and 0 <= row < self.arr.shape[0]:
            col, row = self.screen_point(col, row)
            r = 7
            self.canvas.create_oval(col - r, row - r, col + r, row + r,
                                    fill='#1565c0', outline='#0d47a1', tags='robot')
            ex = col + 14 * math.cos(-yaw)
            ey = row + 14 * math.sin(-yaw if self.north_up else yaw)
            self.canvas.create_line(col, row, ex, ey, fill='#0d47a1', width=3, tags='robot')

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
            self.path = []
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
        self.path = []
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

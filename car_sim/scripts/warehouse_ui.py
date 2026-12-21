#!/usr/bin/env python3
"""Persistent ATK drill console. The drill centre owns all simulation state."""
import base64
import json
import math
import os
from pathlib import Path
import subprocess
import time
import tkinter as tk
import tkinter.font
import zlib

import numpy as np
from PIL import Image, ImageColor, ImageDraw, ImageTk


TITLE = '仓库路径规划 · ATK'
EXIT = (0., 14.5)
SCENES = {'warehouse': '仓库导航', 'race': '竞速跑道', 'oval': '环形跑道', 'fire': '火灾巡检'}
SOURCES = {'proxy': '实板代操作', 'board': '实板操作', 'pc': 'PC 调试'}
VIEWS = {'first': '第一人称', 'third': '跟车', 'overview': '俯视'}
STATES = {'idle': '待命', 'planning': '规划中', 'running': '行驶中', 'paused': '已暂停',
          'stopped': '已停止', 'arrived': '已到达', 'waiting': '等待中', 'fire': '火警',
          'escaping': '疏散中', 'safe': '已脱险', 'blocked': '受阻', 'error': '异常',
          'switching': '切换中', 'patrol': '巡检中', 'scouting': '侦察中'}
STRATEGIES = {'scout': '先侦察', 'direct': '立即撤离', 'timed': '限时侦察'}
# Codes 1..6 are the global grid classes; bit 7 is independent of the class.
CLASSES = [('未观测', '#a9b4c8'), ('已观测', '#86d9bd'), ('过期', '#c5a0eb'),
           ('未安全确认', '#bb8b67'), ('危险', '#f34e58'), ('警戒', '#ffc451')]
VISIBLE = '#00bce6'
EMPTY = dict(scene='warehouse', sim=False, board=False, map='unknown', proxy=False, port='',
             source='', speed=None, view='', state='waiting', notice='', pose=None, goal=None,
             path=[], trail=[], patrol=False, patrol_points=[], patrol_labels=[], patrol_index=0,
             laps=0, patrol_route=[], observe_radius=0., pending_fire=False,
             fires=[], countdown=None, muted=False, alarm=False, locked=False,
             remaining=None, elapsed=None, replans=None, result=None,
             strategy='scout', budget=120, phase='', can_evac=False, retreat='', scout_time=0.,
             coverage=0., covered_area=0., unknown_area=0., danger_area=0., warning_area=0.,
             stale_area=0., actual_speed=None, pace=None, layer='',
             imu_online=False, calibrating=False, driving=False, tilt=(0,0), velocity=(0,0))
NAVY, INK, SLATE = '#10283d', '#16344b', '#526c81'
BLUE, TEAL, RED, ORANGE = '#1260c5', '#007967', '#bc2334', '#c74510'
PAPER, SOFT, FIELD = '#ffffff', '#e9f0f6', '#dfeaf2'
OBSERVE, PREVIEW, TRACE = '#803bb2', '#798fa6', '#da2c97'
FONT = 'WenQuanYi Zen Hei'


def font(size=14, bold=False):
    return (FONT, -size, 'bold' if bold else 'normal')


def config_dir():
    source = Path(__file__).resolve().parents[1] / 'config'
    if (source / 'warehouse_map.pgm').is_file():
        return source
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('car_sim')) / 'config'


def fire_config(values):
    try:
        count, lo, hi = (int(values[k]) for k in ('count', 'minimum', 'maximum'))
        radius = float(values['radius'])
    except (ValueError, OverflowError):
        raise ValueError('请填写数字；火源数量和定时秒数须为整数') from None
    if not 1 <= count <= 3:
        raise ValueError('火源数量须为 1 至 3 个')
    if not .6 <= radius <= 2.5:
        raise ValueError('危险半径须为 0.6 至 2.5 米')
    if not 1 <= lo <= hi <= 3600:
        raise ValueError('定时范围须为 1 至 3600 秒，下限不能大于上限')
    if values['strategy'] not in STRATEGIES:
        raise ValueError('请选择应急策略')
    try:
        budget = int(values['budget'])
    except (ValueError, OverflowError):
        budget = 0
    if not 1 <= budget <= 3600:
        raise ValueError('侦察限时须为 1 至 3600 秒的整数')
    return dict(count=count, radius=radius, minimum=lo, maximum=hi,
                strategy=values['strategy'], budget=budget,
                auto=values['auto'], spread=values['spread'], alarm=values['alarm'])


def track(scene):
    return scene in ('race', 'oval')


def detected(s):
    # An armed timer or an unobserved fire is not an alarm, even in the fire scene.
    return bool(s['fires'] or s['alarm'] or s['phase'] or s['state'] in ('fire', 'scouting', 'escaping'))


def show_patrol(s):
    return not track(s['scene']) and not detected(s) and (s['patrol'] or s['state'] == 'patrol')


class Atlas:
    """PGM row 0 is south. All backdrops share a north-up metres-to-image transform."""
    resolution = .05
    origin = (-14.3, -15.5)

    def __init__(self, directory):
        with Image.open(directory / 'warehouse_map.pgm') as im:
            data = np.asarray(im.convert('L'))
        h, w = data.shape
        free = data >= 250
        blocked = ~free
        inflated = blocked.copy()
        for dy in range(-9, 10):
            for dx in range(-9, 10):
                if dx*dx + dy*dy <= 81:
                    inflated[max(0, dy):h+min(0, dy), max(0, dx):w+min(0, dx)] |= blocked[
                        max(0, -dy):h+min(0, -dy), max(0, -dx):w+min(0, -dx)]
        self.walkable = ~inflated
        rgb = np.full((h, w, 3), (223, 234, 242), dtype=np.uint8)
        rgb[free & inflated] = (186, 206, 222)
        rgb[self.walkable] = (255, 255, 255)
        rgb[data == 0] = (25, 53, 76)
        rows, cols = np.where(free | (data == 0))
        l, t, r, b = (max(0, int(cols.min())-7), max(0, int(rows.min())-7),
                      min(w, int(cols.max())+8), min(h, int(rows.max())+8))
        self.crop = l, t, r, b
        base = Image.fromarray(rgb[t:b, l:r][::-1])
        self.layers = {'warehouse': (base, self.origin[0]+l*.05, self.origin[1]+b*.05)}
        self.palette = np.zeros((256, 4), dtype=np.uint8)
        for i, (_, color) in enumerate(CLASSES, 1):
            self.palette[i] = *ImageColor.getrgb(color), 210
        self.palette[128:] = self.palette[:128]
        # Static references only; the active route always comes from /drill/status.
        race = np.loadtxt(directory / 'race_path.txt', usecols=(0, 1))
        angle = np.linspace(0, math.tau, 181)
        for name, line in [('race', race), ('oval', np.c_[4.2*np.cos(angle), 2.6*np.sin(angle)])]:
            left, bottom = line.min(axis=0)-1.1
            right, top = line.max(axis=0)+1.1
            img = Image.new('RGB', (math.ceil((right-left)*20), math.ceil((top-bottom)*20)), FIELD)
            draw = ImageDraw.Draw(img)
            pts = [((x-left)*20, (top-y)*20) for x, y in line]
            for color, width in [(SLATE, 27), (PAPER, 24), ('#aec6d6', 1)]:
                draw.line(pts, fill=color, width=width, joint='curve')
            self.layers[name] = img, left, top

    def observed(self, encoded):
        """Decode a bounded PGM-sized frame. Never retain an old layer on a bad frame."""
        count = self.walkable.size
        if not isinstance(encoded, str) or not encoded or len(encoded) > count*2:
            return None
        try:
            stream = zlib.decompressobj()
            raw = stream.decompress(base64.b64decode(encoded, validate=True), count+1)
        except (ValueError, zlib.error):
            return None
        if len(raw) != count or not stream.eof or stream.unused_data:
            return None
        l, t, r, b = self.crop
        cells = np.frombuffer(raw, np.uint8).reshape(self.walkable.shape)[t:b, l:r][::-1]
        base = self.layers['warehouse'][0].copy()
        tint = Image.fromarray(self.palette[cells])
        base.paste(tint, mask=tint)
        # Highlight the true line-of-sight footprint, keeping hazard colours legible.
        visible = cells >= 128
        inside = visible[2:-2, 2:-2] & visible[:-4, 2:-2] & visible[4:, 2:-2]
        inside &= visible[2:-2, :-4] & visible[2:-2, 4:]
        mask = visible.astype(np.uint8)*255
        mask[2:-2, 2:-2][inside] = 60
        base.paste(VISIBLE, (0, 0, *base.size), Image.fromarray(mask))
        return base

    def selectable(self, x, y):
        col = math.floor((x-self.origin[0])/self.resolution)
        row = math.floor((y-self.origin[1])/self.resolution)
        l, t, r, b = self.crop
        if l <= col < r and t <= row < b and self.walkable[row, col]:
            return [round(self.origin[0]+(col+.5)*.05, 3), round(self.origin[1]+(row+.5)*.05, 3)]
        return None


class MapView(tk.Canvas):
    def __init__(self, parent, atlas, pick, cancel):
        super().__init__(parent, bg=FIELD, highlightthickness=0, width=1, height=1, cursor='crosshair')
        self.atlas = atlas
        self.status = EMPTY
        self.drafts = []
        self.mode = None
        self.layer = 'warehouse'
        self.encoded, self.survey = '', None
        self.zoom = 1.
        self.offset = (0., 0.)
        self.scale = 0.
        self.pending = None
        self.click = None
        self.bind('<Configure>', self.resize_map)
        self.bind('<Button-1>', lambda e: self.single(e, pick))
        self.bind('<Double-Button-1>', lambda e: self.reset() if not self.mode else 'break')
        self.bind('<Button-3>', lambda e: cancel())
        self.bind('<MouseWheel>', lambda e: self.magnify(1.25 if e.delta > 0 else .8, e.x, e.y))
        self.bind('<Button-4>', lambda e: self.magnify(1.25, e.x, e.y))
        self.bind('<Button-5>', lambda e: self.magnify(.8, e.x, e.y))
        self.bind('<Button-2>', self.anchor_pan)
        self.bind('<B2-Motion>', self.pan)
        self.bind('<ButtonRelease-2>', lambda e: self.configure(cursor='crosshair'))

    def cancel_click(self):
        if self.click is not None:
            self.after_cancel(self.click)
            self.click = None

    def single(self, event, pick):
        self.cancel_click()
        if self.scale and not track(self.layer):
            p = self.atlas.selectable(*self.world(event.x+.5, event.y+.5))
            if self.mode:  # Each intentional draft click counts, even in quick succession.
                pick(p)
            else:
                self.click = self.after(260, pick, p)

    def anchor_pan(self, event):
        self.configure(cursor='fleur')
        self.anchor = event.x-self.offset[0], event.y-self.offset[1]

    def pan(self, event):
        self.offset = event.x-self.anchor[0], event.y-self.anchor[1]
        self.resize_map()

    def magnify(self, factor, x=None, y=None):
        new = max(1., min(8., self.zoom*factor))
        if new == self.zoom:
            return
        x = 0 if x is None else x-self.winfo_width()/2
        y = 0 if y is None else y-self.winfo_height()/2
        ratio = new/self.zoom
        self.offset = tuple(a+(v-a)*ratio for a, v in zip((x, y), self.offset))
        self.zoom = new
        self.render()

    def reset(self):
        self.cancel_click()
        self.zoom, self.offset = 1., (0., 0.)
        self.render()
        return 'break'

    def resize_map(self, event=None):
        if self.pending is None:
            self.pending = self.after(16, self.render)

    def screen(self, x, y):
        return self.x0+(x-self.left)*self.scale, self.y0+(self.top-y)*self.scale

    def world(self, x, y):
        return self.left+(x-self.x0)/self.scale, self.top-(y-self.y0)/self.scale

    def render(self):
        if self.pending is not None:
            self.after_cancel(self.pending)
            self.pending = None
        cw, ch = self.winfo_width(), self.winfo_height()
        if min(cw, ch) < 8:
            return
        image, self.left, self.top = self.atlas.layers[self.layer]
        if self.survey is not None:
            image = self.survey
        w, h = image.size
        ratio = min((cw-4)/w, (ch-4)/h)*self.zoom
        self.scale = ratio/self.atlas.resolution
        limits = max(0., (w*ratio-cw)/2), max(0., (h*ratio-ch)/2)
        self.offset = tuple(max(-m, min(m, v)) for m, v in zip(limits, self.offset))
        self.x0 = (cw-w*ratio)/2+self.offset[0]
        self.y0 = (ch-h*ratio)/2+self.offset[1]
        # Resample just the viewport, not an 8x full-resolution backing store.
        tile = image.transform((cw, ch), Image.Transform.AFFINE,
                               (1/ratio, 0, -self.x0/ratio, 0, 1/ratio, -self.y0/ratio),
                               resample=Image.Resampling.NEAREST, fillcolor=FIELD)
        self.photo = ImageTk.PhotoImage(tile, master=self)
        self.delete('base')
        self.create_image(0, 0, anchor='nw', image=self.photo, tags='base')
        self.tag_lower('base')
        self.overlay()

    def update_state(self, status, drafts, mode):
        self.status, self.drafts, self.mode = status, drafts, mode
        layer = status['scene'] if track(status['scene']) else 'warehouse'
        encoded = status['layer'] if layer == 'warehouse' else ''
        changed = encoded != self.encoded
        if changed:
            self.encoded, self.survey = encoded, self.atlas.observed(encoded)
        if layer != self.layer:
            self.layer = layer
            self.reset()
        elif changed:
            self.render()
        else:
            self.overlay()

    def overlay(self):
        if not self.scale:
            return
        s = self.status
        self.delete('live')
        patrol = show_patrol(s)
        car = self.screen(*s['pose'][:2]) if s['pose'] else None
        if self.layer == 'warehouse':
            x, y = self.screen(*EXIT)
            # Leave the actual target free for the goal and the car.
            self.create_text(x+18, y, text='出口', anchor='w', font=font(12, True), fill=TEAL, tags='live')
            if (self.survey is None and car and s['observe_radius'] and
                    (patrol or s['pending_fire'] or s['countdown'] is not None)):
                x, y = car
                r = s['observe_radius']*self.scale
                self.create_oval(x-r, y-r, x+r, y+r, outline=OBSERVE, dash=(5, 3), width=2,
                                 tags=('live', 'observation'))
        if patrol and len(s['patrol_route']) > 1:
            self.create_line([self.screen(*p) for p in s['patrol_route']], fill=PREVIEW, width=2,
                             dash=(3, 5), tags=('live', 'preview'))
        # Keep actual trail edges visible on a retraced segment. Never synthesize history from a plan.
        if len(s['trail']) > 1:
            self.create_line([self.screen(*p) for p in s['trail']], fill=TRACE, width=6,
                             joinstyle='round', tags=('live', 'trail'))
        if len(s['path']) >= 2:
            route = [self.screen(*p) for p in s['path']]
            if car and s['state'] in ('running', 'patrol', 'scouting', 'escaping', 'paused'):
                route[0] = car
            self.create_line(route, width=4, fill=PAPER, joinstyle='round', tags='live')
            self.create_line(route, width=3, fill=BLUE, joinstyle='round', tags=('live', 'remaining'))
        if s['goal']:
            x, y = self.screen(*s['goal'])
            self.create_oval(x-7, y-7, x+7, y+7, fill=PAPER, outline=BLUE, width=3, tags='live')
            self.create_oval(x-2, y-2, x+2, y+2, fill=BLUE, outline='', tags='live')
        if patrol:
            self.checkpoints(car)
        for i, point in enumerate(self.drafts, 1):
            x, y = self.screen(*point)
            self.create_oval(x-10, y-10, x+10, y+10, fill=ORANGE, outline=PAPER, width=2, tags='live')
            self.create_text(x, y, text='起' if self.mode == 'debug' else str(i),
                             fill=PAPER, font=font(13, True), tags='live')
        for i, (x, y, radius) in enumerate(s['fires']):
            self.flame(*self.screen(x, y), radius*self.scale, i)
        if s['pose']:
            x, y, a = s['pose']
            x, y = self.screen(x, y)
            c, d = math.cos(a), math.sin(a)
            self.create_oval(x-12, y-12, x+12, y+12, fill=NAVY, outline=PAPER, width=2, tags='live')
            arrow = [(x+u*c+v*d, y-u*d+v*c) for u, v in [(15, 0), (-7, 7), (-3, 0), (-7, -7)]]
            self.create_polygon(arrow, fill='#33e6cf', outline=NAVY, width=1, tags='live')

    def checkpoints(self, car):
        s = self.status
        w, h = self.winfo_width(), self.winfo_height()
        reserved = [(*self.screen(*p), 21) for p in self.drafts]
        if car:
            reserved.append((*car, 25))
        if s['goal']:
            reserved.append((*self.screen(*s['goal']), 18))
        for i, point in enumerate(s['patrol_points']):
            x, y = self.screen(*point)
            if not (0 <= x < w and 0 <= y < h):
                continue
            color = TEAL if i < s['patrol_index'] else BLUE if i == s['patrol_index'] else SLATE
            # Offset labels near the car, goal or another label on a small map.
            for dx, dy in [(0, 0), (26, 0), (-26, 0), (0, -26), (0, 26),
                           (20, -20), (-20, -20), (20, 20), (-20, 20),
                           (40, 0), (-40, 0), (40, 20), (-40, 20), (40, -20), (-40, -20)]:
                a, b = x+dx, y+dy
                if (9 <= a <= w-9 and 9 <= b <= h-9 and
                        all((a-u)**2+(b-v)**2 >= d*d for u, v, d in reserved)):
                    break
            else:
                continue
            reserved.append((a, b, 19))
            if dx or dy:
                self.create_line(x, y, a, b, fill=color, tags='live')
            self.create_oval(a-9, b-9, a+9, b+9, fill=color, outline=PAPER, tags='live')
            self.create_text(a, b, text=str(i+1), font=font(12, True), fill=PAPER,
                             tags=('live', 'checkpoint'))

    def flame(self, x, y, r, index):
        pulse = math.sin(time.monotonic()*8+index*2)
        self.create_oval(x-r, y-r, x+r, y+r, fill='#ba1625', stipple='gray50',
                         outline='#9c1221', width=2, tags=('live', 'fire'))
        halo = r+3+2*pulse
        self.create_oval(x-halo, y-halo, x+halo, y+halo, outline='#ff671c',
                         dash=(5, 3), width=2, tags='live')
        for size, rise, color, edge in [(1, 0, '#ff5a12', '#94152a'), (.57, 5, '#ffe264', '#ff9a23')]:
            pts = [(x+u*size, y+v*size+rise) for u, v in [(-11, 2), (-7, -10), (-4, -5),
                   (pulse*3, -19-3*pulse), (6, -6), (9, -9), (11, 3), (6, 11), (0, 13), (-7, 10)]]
            self.create_polygon(pts, fill=color, outline=edge, width=2, tags='live')


class Console:
    def __init__(self, root, send, session_send=None):
        self.root, self.send = root, send
        self.session_send = session_send
        self.session = dict(phase='connecting', scene='', notice='', epoch=None, locked=False)
        self.session_at = self.request_at = 0.
        self.request = None
        self.lobby = session_send is not None
        self.s = EMPTY.copy()
        self.last_status = 0.
        self.online = False
        self.mode, self.drafts = None, []
        self.confirm = None
        self.feedback, self.until = '', 0.
        self.hold = {}
        self.space_down = False
        self.space_release = None
        self.expected = None
        self.layout_job = None
        self.result_window = self.last_result = None
        self.buttons, self.labels = {}, {}
        self.button_styles = {}
        self.expanded = False
        self.compact = False
        root.title(TITLE)
        sw, sh = root.winfo_screenwidth(), root.winfo_screenheight()
        width, height = min(583, sw-20), max(470, min(954, sh-126))
        root.geometry(f'{width}x{height}+{max(0, sw-width-26)}+38')
        root.minsize(410, 470)
        root.configure(bg=SOFT)
        root.option_add('*Font', font())
        self.build()
        if self.session_send:
            self.build_lobby()
        self.root.bind('<Configure>', self.resize)
        for key, action in [('Return', self.primary), ('KP_Enter', self.primary),
                            ('Escape', self.cancel)]:
            root.bind('<'+key+'>', lambda e, fn=action: self.shortcut(e, fn))
        root.bind('<space>', self.stop_key)
        root.bind('<KeyRelease-space>', self.release_space)
        root.bind('<FocusOut>', self.release_space, add='+')
        root.bind('<ButtonPress-1>', self.focus_panel, add='+')
        self.refresh()
        self.root.after(120, self.tick)

    def cancel_layout(self):
        if self.layout_job is not None:
            self.root.after_cancel(self.layout_job)
            self.layout_job = None

    def schedule_layout(self):
        # The supervisor starts us before Gazebo. Wait for live pose feedback, not
        # merely an X11 window (Gazebo can subsequently restore its saved size).
        self.cancel_layout()
        if os.environ.get('CAR_WS'):
            self.layout_job = self.root.after(3000, self.arrange)

    def arrange(self, retries=5, proc=None):
        self.layout_job = None
        script = Path('/project/wsl_scripts/window_layout.py')
        if not os.environ.get('CAR_WS') or not script.is_file():
            return
        if proc is None:
            proc = subprocess.Popen(['python3', '-I', str(script)], stdout=subprocess.DEVNULL,
                                    stderr=subprocess.DEVNULL)
        if proc.poll() is None:
            self.layout_job = self.root.after(150, self.arrange, retries, proc)
        elif proc.returncode and retries:
            self.layout_job = self.root.after(1300, self.arrange, retries-1)

    def label(self, parent, key, text='', color=INK, size=14, bold=False, **kw):
        obj = tk.Label(parent, text=text, font=font(size, bold), fg=color, bg=parent['bg'],
                       padx=0, pady=0, bd=0, **kw)
        self.labels[key] = obj
        return obj

    def button(self, parent, key, text, fn=None):
        obj = tk.Button(parent, text=text, command=fn or (lambda: self.command(key)),
                        font=font(14, True), relief='flat', overrelief='flat', bd=0,
                        highlightthickness=0, padx=1, pady=3, takefocus=0, width=1,
                        disabledforeground='#889daf', activeforeground=PAPER, activebackground=BLUE)
        # Tk's Button class otherwise invokes the focused action before the stop binding.
        obj.bind('<space>', self.stop_key)
        self.buttons[key] = obj
        return obj

    def row(self, parent, items, pad=1):
        for i, spec in enumerate(items):
            parent.columnconfigure(i, weight=1, uniform='row')
            self.button(parent, *spec).grid(row=0, column=i, sticky='nsew', padx=pad)

    def segment(self, parent, name, options):
        frame = tk.Frame(parent, bg=parent['bg'])
        self.row(frame, [((name, v), text, lambda n=name, k=v: self.command(n, value=k))
                         for v, text in options.items()])
        return frame

    def build(self):
        root = self.root
        self.top = top = tk.Frame(root, bg=NAVY, padx=9, pady=7)
        top.pack(fill='x')
        self.button(top, 'emergency', '紧急制动').pack(side='right', fill='y', ipadx=37, padx=(5, 0))
        self.label(top, 'title', 'ATK  /  演练', '#62e0cf', 17, True).pack(side='left', padx=(0, 8))
        for key in ['sim', 'board', 'map']:
            self.label(top, key, size=13).pack(side='left', expand=True)
        self.selectors = controls = tk.Frame(root, bg=PAPER, padx=7, pady=5)
        controls.pack(fill='x')
        self.segment(controls, 'scene', SCENES).pack(fill='x', pady=1)
        self.segment(controls, 'source', SOURCES).pack(fill='x', pady=1)
        row = tk.Frame(controls, bg=PAPER)
        row.pack(fill='x', pady=1)
        self.segment(row, 'speed', {v: f'{v:g}×' for v in (.5, 1, 1.5, 2)}).pack(
            side='left', fill='x', expand=True, padx=(0, 5))
        self.segment(row, 'view', VIEWS).pack(side='left', fill='x', expand=True)

        self.footer = foot = tk.Frame(root, bg=PAPER, padx=7, pady=6)
        foot.pack(side='bottom', fill='x')
        fire = tk.Frame(foot, bg=PAPER)
        fire.pack(side='bottom', fill='x', pady=(4, 0))
        self.row(fire, [('ignite', '立即起火'), ('clear_fire', '解除火警'),
                        ('mute', '静音', lambda: self.command('mute', value=not self.s['muted'])),
                        ('settings', '火源设置 ▴', self.toggle_settings)])
        self.settings = tk.Frame(foot, bg='#fff2e7', padx=4, pady=3)
        self.build_settings()
        nav = tk.Frame(foot, bg=PAPER)
        nav.pack(side='bottom', fill='x')
        self.row(nav, [('start', '确认出发', self.primary), ('pause', '暂停', self.pause),
                       ('stop', '停止'), ('home', '复位'), ('unlock', '解锁')])
        patrol = tk.Frame(foot, bg=SOFT)
        patrol.pack(fill='x', pady=(0, 3))
        self.button(patrol, 'patrol', '纯巡检').pack(side='left', ipadx=31)
        self.button(patrol, 'evac', '立即撤离')
        self.button(patrol, 'clear_trace', '清除轨迹').pack(side='right', ipadx=31)
        self.label(patrol, 'progress', size=13, bold=True, width=1).pack(fill='both', expand=True)
        self.coverage_bar = tk.Frame(self.labels['progress'], bg=TEAL, height=3)
        self.info = bar = tk.Frame(foot, bg=PAPER)
        bar.pack(fill='x', pady=(0, 5))
        self.label(bar, 'state', size=16, bold=True).pack(side='left', padx=(3, 10))
        self.label(bar, 'telemetry', color=TEAL, size=12, anchor='w', width=1)
        self.info_fonts = {}
        self.label(bar, 'notice', anchor='w', width=1).pack(fill='x', expand=True)
        self.label(bar, 'hint', color=SLATE, size=13, anchor='w', width=1).pack(fill='x', expand=True)

        self.stage = stage = tk.Frame(root, bg=FIELD)
        stage.pack(fill='both', expand=True)
        self.left = left = tk.Frame(stage, bg=FIELD)
        self.right = right = tk.Frame(stage, bg=FIELD)
        for side, anchor in [(left, 'left'), (right, 'right')]:
            side.pack(side=anchor, fill='y', padx=6, pady=7)
            side.configure(width=88)
            side.pack_propagate(False)
        self.map = MapView(stage, Atlas(config_dir()), self.pick, self.cancel)
        self.map.pack(fill='both', expand=True)
        stage.bind('<Configure>', lambda e: self.adapt_stage(e.height))
        self.label(left, 'north', '↑  +Y  北', TEAL, 14, True).pack(fill='x')
        self.metrics = []
        for key, text in [('remaining', '剩余 / 米'), ('elapsed', '用时 / 秒'), ('replans', '重规划 / 次')]:
            card = tk.Frame(left, bg='#f4f8fb', pady=5)
            card.pack(fill='x', pady=(5, 0))
            self.metrics.append(card)
            self.label(card, key+'Label', text, SLATE, 12).pack(fill='x')
            self.label(card, key, '—', INK, 18, True).pack(fill='x')
        self.coords = tk.Frame(left, bg=FIELD)
        self.label(self.coords, 'location', size=12, justify='left', color=INK).pack(fill='x')
        self.legend = tk.Frame(left, bg=FIELD)
        self.legend.pack(side='bottom', fill='x')
        for key, text, color in [('solid', '实体', NAVY), ('mask', '安全边界', '#bacedE'),
                                 ('free', '可选区域', PAPER), ('history', '已走轨迹', TRACE),
                                 ('line', '剩余路线', BLUE), ('preview', '巡检预览', PREVIEW),
                                 ('range', '观测范围', OBSERVE)]:
            line = tk.Frame(self.legend, bg=FIELD)
            line.pack(fill='x', pady=1)
            tk.Frame(line, width=10, height=10, bg=color).pack(side='left', padx=(3, 5))
            self.label(line, key, text, SLATE, 12).pack(side='left')
        self.survey_legend = tk.Frame(left, bg=FIELD)
        for text, color in [*CLASSES, ('当前可见', VISIBLE)]:
            line = tk.Frame(self.survey_legend, bg=FIELD)
            line.pack(fill='x')
            tk.Frame(line, width=9, height=9, bg=color).pack(side='left', padx=(0, 2))
            self.label(line, 'legend'+text, text, SLATE, 11).pack(side='left')
        for key, text, fn in [('imu', '体感驾驶', None), ('exit', '选出口', lambda: self.pick(list(EXIT))),
                              ('cancel', '取消选点', self.cancel), ('debug', '调试起点', self.debug),
                              ('result', '演练记录', self.show_result)]:
            self.button(right, key, text, fn).pack(fill='x', pady=(0, 4))
        self.zoom_box = zoom = tk.Frame(right, bg=FIELD)
        zoom.pack(side='bottom', fill='x')
        self.button(zoom, 'fit', '全图', self.map.reset).pack(fill='x', pady=(0, 3))
        pair = tk.Frame(zoom, bg=FIELD)
        pair.pack(fill='x')
        self.row(pair, [('minus', '−', lambda: self.map.magnify(.8)),
                        ('plus', '+', lambda: self.map.magnify(1.25))])
        self.help = self.label(right, 'help', '滚轮缩放\n中键平移\n双击全图', SLATE, 12, justify='center')
        self.help.pack(side='bottom', pady=8)

    def build_lobby(self):
        # Same window and variables as the live console. No second Tk loop or
        # hidden controller. Use the scene row for a permanent exit in live mode.
        row = self.buttons['scene', 'warehouse'].master
        row.columnconfigure(4, weight=1, uniform='row')
        self.button(row, 'standby', '退出仿真', self.leave_scene).grid(row=0, column=4, sticky='nsew', padx=1)
        self.paint('standby', True, 'stop')
        self.landing = page = tk.Frame(self.root, bg=SOFT)
        page.place(x=0, y=0, relwidth=1, relheight=1)
        header = tk.Frame(page, bg=NAVY, padx=16, pady=10)
        header.pack(fill='x')
        self.label(header, 'session_phase', color='#72e1cc', size=14, bold=True).pack(side='right')
        self.label(header, 'brand', 'ATK  /  小车控制台', PAPER, 19, True).pack(side='left')
        status = tk.Frame(page, bg=PAPER, padx=14, pady=7)
        status.pack(fill='x')
        self.label(status, 'session_link', size=15, bold=True, anchor='w').pack(fill='x')
        self.label(status, 'session_map', color=SLATE, size=13, anchor='w').pack(fill='x', pady=(3, 0))
        footer = tk.Frame(page, bg=SOFT, padx=12, pady=6)
        footer.pack(side='bottom', fill='x')
        self.button(footer, 'abort', '取消启动', self.lobby_action).pack(fill='x')
        self.label(footer, 'session_notice', color=SLATE, size=13).pack(fill='x', pady=(5, 0))
        panel = tk.Frame(page, bg=PAPER, padx=8, pady=6)
        panel.pack(side='bottom', fill='x', padx=12)
        self.label(panel, 'policy', '火灾巡检策略  /  启动后自动巡检、定时起火', ORANGE, 13, True).pack(anchor='w')
        self.policy_choices = choices = tk.Frame(panel, bg=PAPER)
        choices.pack(fill='x', pady=(4, 0))
        for value, text in STRATEGIES.items():
            tk.Radiobutton(choices, text=text, variable=self.fields['strategy'], value=value,
                           font=font(13), fg=INK, bg=PAPER, activebackground=SOFT,
                           highlightthickness=0, bd=0, takefocus=0).pack(side='left', expand=True)
        tk.Entry(choices, textvariable=self.fields['budget'], width=5, justify='center', bg=SOFT,
                 relief='flat', highlightthickness=1, highlightbackground=FIELD).pack(side='left')
        self.label(choices, 'seconds', '秒', size=13).pack(side='left', padx=3)
        self.label(page, 'choose', '选择场景', INK, 17, True).pack(anchor='w', padx=15, pady=(9, 2))
        cards = tk.Frame(page, bg=SOFT)
        cards.pack(fill='both', expand=True, padx=9, pady=(0, 6))
        for i in range(2):
            cards.columnconfigure(i, weight=1, uniform='card')
            cards.rowconfigure(i, weight=1, uniform='card')
        descriptions = {'warehouse': '地图选点 · 规划路线', 'race': '弯道竞速 · 终点停车',
                        'oval': '环形跑圈 · 体感驾驶', 'fire': '启动巡检 · 自动发车'}
        for i, (scene, name) in enumerate(SCENES.items()):
            card = self.button(cards, ('launch', scene), name+'\n'+descriptions[scene],
                               lambda s=scene: self.launch_scene(s))
            card.grid(row=i//2, column=i%2, sticky='nsew', padx=4, pady=4)

    def launch_scene(self, scene):
        if not self.can_launch():
            return
        data = dict(action='launch', value=scene, epoch=self.session['epoch'])
        if scene == 'fire':
            try:
                data['config'] = self.config()
            except ValueError as exc:
                self.message(str(exc))
                return
        self.request, self.request_at = 'launch', time.monotonic()
        self.until = 0
        self.session_send(data)
        self.refresh()

    def leave_scene(self):
        if not self.session_send or self.request == 'standby':
            return
        self.request, self.request_at = 'standby', time.monotonic()
        self.session_send(dict(action='standby', epoch=self.session['epoch']))
        self.send(dict(action='stop'))
        self.show_lobby()
        self.refresh()

    def lobby_action(self):
        if self.session['phase'] == 'standby' and self.session['locked']:
            if self.confirm != 'unlock' or time.monotonic() >= self.until:
                self.confirm = 'unlock'
                self.message('确认安全后，3 秒内再点一次解锁', 3)
                return
            self.confirm, self.until = None, 0
            self.session_send(dict(action='unlock', epoch=self.session['epoch']))
        else:
            self.leave_scene()

    def show_lobby(self):
        self.lobby = True
        self.cancel_layout()
        self.clear_mode()
        self.close_result()
        self.expected = self.last_result = None
        self.online, self.last_status, self.until = False, 0., 0.
        self.s = EMPTY.copy()
        self.hold.clear()
        if self.expanded:
            self.expanded = False
            self.settings.pack_forget()
        self.map.update_state(self.s, [], None)
        self.map.reset()
        self.landing.place(x=0, y=0, relwidth=1, relheight=1)
        self.landing.lift()
        self.root.focus_set()

    def session_status(self, data):
        phase = data.get('phase')
        if (phase not in ('standby', 'confirming', 'starting', 'running', 'stopping')
                or not isinstance(data.get('epoch'), int) or data.get('map') not in ('match', 'unknown', 'mismatch')
                or not all(isinstance(data.get(k), str) for k in ('scene', 'port', 'notice'))
                or not all(isinstance(data.get(k), bool) for k in ('locked', 'board', 'proxy'))):
            return
        changed = data['epoch'] != self.session['epoch']
        self.session, self.session_at = data, time.monotonic()
        if changed or (self.request == 'launch' and phase != 'standby'):
            self.request = None
        if phase != 'running' and not self.lobby:
            self.show_lobby()
        if phase == 'running' and self.lobby and not self.request:
            self.lobby = False
            self.landing.place_forget()
            self.root.focus_set()
            self.refresh()
        elif self.lobby:
            self.refresh_lobby()

    def can_launch(self):
        s = self.session
        return (self.lobby and s['phase'] == 'standby' and not s['locked'] and not self.request
                and (s['port'] == 'NONE' or s['proxy']) and time.monotonic()-self.session_at < 2)

    def refresh_lobby(self):
        s = self.session
        phase = s['phase']
        name = SCENES.get(s['scene'], '')
        pc = s.get('port') == 'NONE'
        lost = self.session_at and time.monotonic()-self.session_at >= 2
        if lost or phase == 'connecting':
            link, detail = '正在连接会话管理器', '连接后可选择场景'
        elif pc:
            link, detail = 'PC 模式  ·  未使用实板', '串口未打开，使用电脑控制仿真车'
        else:
            link = f"{s['port']}  ·  CH340  /  " + ('DRILL2 握手通过' if s['board'] else '等待 DRILL2 握手')
            detail = {'unknown': '等待实板地图版本', 'match': '实板与本机地图一致',
                      'mismatch': '地图版本不符，无法启动'}[s['map']]
            detail += '  ·  ' + ('场景需由实板确认' if s['proxy'] else '请检查连接或用 --pc 重启')
        title = {'standby': '待机', 'confirming': '实板确认中', 'starting': '启动中',
                 'running': '运行中', 'stopping': '退出中', 'connecting': '连接中'}[phase]
        notice = s['notice'] or '选择场景后才会打开 Gazebo'
        if phase == 'standby' and s['locked']:
            title, notice = '紧停锁定', '解锁不会自动恢复任务'
        if self.request:
            notice = '已请求退出，正在停车…' if self.request == 'standby' else '正在提交启动请求…'
        if self.until:
            notice = self.feedback
        self.labels['session_phase'].configure(text='连接中断' if lost else title)
        self.labels['session_link'].configure(text=link, fg=TEAL if (pc or s.get('proxy')) and not lost else ORANGE)
        self.labels['session_map'].configure(text=detail)
        self.labels['choose'].configure(text=f'{name}  /  {title}' if name else '选择场景')
        self.labels['session_notice'].configure(text=notice, fg=ORANGE if self.until or s['notice'] else SLATE)
        for scene in SCENES:
            self.paint(('launch', scene), self.can_launch(), 'orange' if scene == 'fire' else 'blue')
        for widget in self.policy_choices.winfo_children():
            if isinstance(widget, (tk.Radiobutton, tk.Entry)):
                widget.configure(state='normal' if phase == 'standby' and not self.request else 'disabled')
        unlock = phase == 'standby' and s['locked']
        cancel = phase in ('starting', 'confirming') or self.request == 'launch'
        text = ('确认解锁' if self.confirm == 'unlock' else '解除紧停') if unlock else '取消启动' if cancel else (
            '正在退出仿真' if phase == 'stopping' or self.request == 'standby' else '未启动仿真')
        self.paint('abort', (unlock or cancel) and self.request != 'standby', 'stop', text)

    def build_settings(self):
        panel = self.settings
        self.fields = {}
        row = tk.Frame(panel, bg=panel['bg'])
        row.pack(fill='x')
        for name, title, default in [('count', '火源', '1'), ('radius', '半径 m', '1.2'),
                                     ('minimum', '定时 s', '10'), ('maximum', '至', '30')]:
            var = self.fields[name] = tk.StringVar(row, default)
            self.label(row, 'field'+name, title, INK, 13).pack(side='left', expand=True)
            entry = tk.Entry(row, textvariable=var, width=3 if name == 'count' else 5, justify='center',
                             bg=PAPER, fg=INK, relief='flat', highlightthickness=1,
                             highlightbackground='#debfa3', highlightcolor=ORANGE)
            entry.bind('<space>', self.stop_key)
            entry.pack(side='left', expand=True)
        strategy = tk.Frame(panel, bg=panel['bg'])
        strategy.pack(fill='x', pady=1)
        choice = self.fields['strategy'] = tk.StringVar(strategy, 'scout')
        self.strategy_buttons = {}
        for value, text in STRATEGIES.items():
            option = tk.Radiobutton(strategy, variable=choice, value=value, text=text,
                                    bg=panel['bg'], fg=INK, activebackground=SOFT,
                                    font=font(13), takefocus=0, highlightthickness=0, bd=0, pady=0)
            option.bind('<space>', self.stop_key)
            option.pack(side='left', expand=True)
            self.strategy_buttons[value] = option
        budget = self.fields['budget'] = tk.StringVar(strategy, '120')
        entry = tk.Entry(strategy, textvariable=budget, width=5, justify='center', relief='flat',
                         highlightthickness=1, highlightbackground='#debfa3', highlightcolor=ORANGE)
        entry.bind('<space>', self.stop_key)
        entry.pack(side='left')
        self.label(strategy, 'fieldbudget', '秒', size=13).pack(side='left', padx=3)
        flags = tk.Frame(panel, bg=panel['bg'])
        flags.pack(fill='x')
        for name, title, default in [('auto', '自动启动应急', True), ('spread', '火势蔓延', False), ('alarm', '警报声', True)]:
            var = self.fields[name] = tk.BooleanVar(flags, default)
            tk.Checkbutton(flags, variable=var, text=title, font=font(13), fg=INK, bg=panel['bg'],
                           activebackground=panel['bg'], takefocus=0, highlightthickness=0,
                           bd=0, pady=1).pack(side='left', expand=True)
        tools = tk.Frame(panel, bg=panel['bg'])
        tools.pack(fill='x')
        self.row(tools, [('arm', '定时起火'), ('specify', '地图指定火点', self.specify)])
        for var in self.fields.values():
            var.trace_add('write', self.field_changed)

    def resize(self, event):
        if event.widget is not self.root:
            return
        compact = event.height < 690 or event.width < 490
        if compact != self.compact:
            self.compact = compact
            for b in self.buttons.values():
                b.configure(font=font(13 if compact else 14, True), pady=1 if compact else 3)
            self.top.configure(pady=3 if compact else 7)
            self.selectors.configure(pady=2 if compact else 5)
            self.footer.configure(pady=3 if compact else 6)
            for side in (self.left, self.right):
                side.configure(width=72 if compact else 88)
                side.pack_configure(padx=3 if compact else 6, pady=3 if compact else 7)
            for card in self.metrics:
                card.configure(pady=1 if compact else 5)
            self.labels['title'].configure(text='ATK' if compact else 'ATK  /  演练')
        self.adapt_stage()
        self.update_info()

    def adapt_stage(self, height=None):
        h = (height or self.stage.winfo_height()) - (6 if self.compact else 14)
        right = sum(self.buttons[k].winfo_reqheight()+4 for k in ('imu', 'exit', 'cancel', 'debug', 'result'))
        zoom = right + self.zoom_box.winfo_reqheight()
        survey = self.map.survey is not None
        room = h - self.labels['north'].winfo_reqheight()
        if survey:
            room -= self.survey_legend.winfo_reqheight()
        for card in self.metrics:
            room -= card.winfo_reqheight()+5
            if room < 0 and card.winfo_manager():
                card.pack_forget()
            elif room >= 0 and not card.winfo_manager():
                card.pack(fill='x', pady=(5, 0))
        legend = h-room + (0 if survey else self.legend.winfo_reqheight())
        for obj, threshold, opts in [(self.coords, legend+245, dict(side='top', fill='x', pady=9)),
                                     (self.legend, h+1 if survey else legend, dict(side='bottom', fill='x')),
                                     (self.survey_legend, 0 if survey else h+1, dict(side='bottom', fill='x')),
                                     (self.help, zoom+self.help.winfo_reqheight()+16, dict(side='bottom', pady=8)),
                                     (self.zoom_box, zoom, dict(side='bottom', fill='x'))]:
            if h < threshold and obj.winfo_manager():
                obj.pack_forget()
            elif h >= threshold and not obj.winfo_manager():
                obj.pack(**opts)

    def focus_panel(self, event):
        if not isinstance(event.widget, tk.Entry):
            self.root.focus_set()

    def stop_key(self, event):
        # X11 autorepeat can interleave a synthetic release with each keypress.
        if self.space_release is not None:
            self.root.after_cancel(self.space_release)
            self.space_release = None
        if not self.space_down:
            self.space_down = True
            self.command('stop')
        return 'break'

    def release_space(self, event):
        if self.space_release is None:
            self.space_release = self.root.after_idle(self._space_up)

    def _space_up(self):
        self.space_release = None
        self.space_down = False

    def restart_escape(self):
        return self.s['state'] == 'stopped' and bool(self.s['fires']) and self.s['result'] is None

    def shortcut(self, event, fn):
        if isinstance(event.widget, tk.Entry) and event.keysym not in ('space', 'Escape'):
            self.root.focus_set()
        else:
            fn()
        return 'break'

    def toggle_settings(self):
        self.expanded = not self.expanded
        if self.expanded:
            # Place above the pinned action rows; the map is the only elastic area.
            self.settings.pack(fill='x', pady=(0, 4), before=self.info)
        else:
            self.settings.pack_forget()
        self.adapt_stage()
        self.refresh()

    def field_changed(self, *_):
        self.confirm = None
        if self.mode == 'points':
            self.clear_mode()
            self.message('参数已更改，请重新指定火点')
        self.refresh()

    def config(self):
        return fire_config({k: v.get() for k, v in self.fields.items()})

    def message(self, text, seconds=2.6):
        self.feedback, self.until = text, time.monotonic()+seconds
        self.refresh()

    def clear_mode(self):
        self.mode, self.drafts, self.confirm = None, [], None
        self.map.cancel_click()

    def debug(self):
        if self.allowed('debug'):
            self.clear_mode()
            self.mode = 'debug'
            self.until = 0
            self.refresh()

    def specify(self):
        if not self.allowed('specify'):
            return
        try:
            self.target_count = self.config()['count']
        except ValueError as exc:
            self.message(str(exc))
            return
        self.clear_mode()
        self.mode = 'points'
        self.until = 0
        if self.expanded:
            self.toggle_settings()
        self.refresh()

    def pick(self, point):
        self.map.cancel_click()
        if self.mode is None and not self.allowed('select'):
            self.message(self.guidance())
            return
        if point is None:
            self.message('请点白色通行区，避开实体与安全边界')
            return
        self.until = 0
        if self.mode == 'debug':
            self.drafts = [point]
        elif self.mode == 'points':
            if len(self.drafts) >= self.target_count:
                self.message('火点已选齐，按 Enter 确认或右键取消')
                return
            radius = self.config()['radius']
            pose = self.s['pose']
            if abs(point[0]) >= 6.9 or not -10.25 < point[1] < 10.2:
                self.message('火点须在仓库内部，不能放在出口通道或安全室')
                return
            if pose and math.dist(point, pose[:2]) < max(1.5, radius+.55):
                self.message('火点距离车辆太近，请选择更远的白色区域')
                return
            if any(math.dist(p, point) <= 2*radius+.15 for p in self.drafts):
                self.message('两处危险圈之间须留出超过 0.15 米的距离')
                return
            self.drafts.append(point)
        else:
            self.command('select', point=point)
            return
        self.refresh()

    def cancel(self):
        self.map.cancel_click()
        if self.mode or self.confirm:
            self.clear_mode()
            self.message('已取消本次操作')
        elif self.allowed('cancel'):
            self.command('cancel')
        elif self.expanded:
            self.toggle_settings()

    def primary(self):
        if self.mode == 'debug' and self.drafts:
            self.command('debug_start', point=self.drafts[0])
        elif self.mode == 'points' and len(self.drafts) == self.target_count:
            self.command('ignite', points=self.drafts.copy())
        elif not self.mode:
            self.command('start')

    def pause(self):
        self.command('resume' if self.s['state'] == 'paused' else 'pause')

    @property
    def burning(self):
        return detected(self.s)

    def ready_source(self, source):
        s = self.s
        return source == 'pc' or (s['board'] and s['map'] == 'match' and
                                  (source == 'board' or (source == 'proxy' and s['proxy'])))

    def allowed(self, action, value=None):
        s = self.s
        state = s['state']
        if action in ('emergency', 'stop'):
            return True
        if self.lobby or not self.online or action in self.hold:
            return False
        if action == 'mute':
            return True
        timed = s['countdown'] is not None
        if action == 'clear_fire':
            return self.burning or timed or s['pending_fire']
        if action == 'clear_trace':
            return True
        if action == 'dismiss':
            return s['result'] is not None
        if state == 'switching':
            return False
        if action == 'unlock':
            return s['locked']
        if s['locked'] or 'emergency' in self.hold:
            return False
        circuit = track(s['scene'])
        busy = state in ('running', 'patrol', 'paused', 'planning', 'scouting', 'escaping')
        if action == 'imu':
            return (s['sim'] and s['board'] and s['imu_online'] and not self.burning and
                    (s['source'] != 'proxy' or s['proxy']) and not s['calibrating'] and 'scene' not in self.hold)
        if (s['driving'] or s['calibrating'] or 'imu' in self.hold) and action in (
                'start', 'patrol', 'pause', 'resume', 'evac', 'select', 'home', 'debug', 'debug_start', 'scene', 'source'):
            return False
        if action in ('start', 'patrol', 'pause', 'resume', 'evac', 'home', 'scene', 'speed'):
            if s['source'] == 'board' or not self.ready_source(s['source']) or 'source' in self.hold:
                return False
        if action == 'scene':
            if value == 'warehouse' and (self.burning or s['pending_fire'] or s['scene'] == 'fire'):
                return state != 'planning'
            return (not self.burning and not busy and not self.mode and not timed and not s['pending_fire'] and
                    (value != s['scene'] or value == 'fire' or not s['sim']))
        if action == 'source':
            return (not busy and not self.burning and not self.mode and
                    value != s['source'] and self.ready_source(value))
        if not s['sim'] or 'scene' in self.hold:
            return False
        if action in ('speed', 'view'):
            return s[action] != value or value == 'overview'
        if self.burning and action in ('evac', 'pause', 'resume', 'start'):
            if circuit or s['result'] is not None or any(k in self.hold for k in ('clear_fire', 'evac', 'pause', 'resume')):
                return False
        if action == 'evac':
            return (s['can_evac'] is True and s['phase'] == 'scout' and
                    state in ('scouting', 'paused', 'planning', 'fire'))
        if action == 'start' and (state == 'fire' or self.restart_escape()):
            return True  # Start the selected response or explicitly restart evacuation.
        if action == 'pause':
            return (state in ('running', 'patrol', 'scouting', 'escaping') or
                    (state == 'planning' and s['phase'] in ('scout', 'escape')))
        if action == 'resume':
            return state == 'paused'
        if action == 'retry':
            return s['result'] is not None and not busy
        if action in ('ignite', 'arm', 'specify'):
            return (not circuit and not self.burning and not s['pending_fire'] and
                    (state != 'planning' or s['patrol']) and 'ignite' not in self.hold and
                    'arm' not in self.hold and (not timed or action != 'arm'))
        if self.burning or busy or any(k in self.hold for k in ('ignite', 'start', 'patrol')):
            return False
        if action == 'patrol':
            return not circuit and not self.mode and 'source' not in self.hold and (not timed or s['patrol'])
        if action == 'home':
            return not self.mode and not s['pending_fire']
        if action == 'cancel':
            return not circuit and not s['patrol'] and (s['goal'] is not None or self.expected is not None)
        if not self.ready_source(s['source']) or 'source' in self.hold:
            return False
        if action == 'start' and circuit:
            return True
        if circuit or s['source'] == 'board':
            return False
        if action in ('debug', 'debug_start'):
            return s['source'] == 'pc' and not s['pending_fire']
        if action == 'start':
            return (not s['patrol'] and s['goal'] is not None and len(s['path']) >= 2 and self.expected is None
                    and state not in ('error', 'blocked', 'arrived', 'safe') and 'cancel' not in self.hold)
        return action == 'select' and not s['patrol']

    def command(self, action, **payload):
        if not self.allowed(action, payload.get('value')):
            return
        if action in ('ignite', 'arm') or (action == 'scene' and payload['value'] == 'fire'):
            try:
                payload['config'] = self.config()
            except ValueError as exc:
                if not self.expanded:
                    self.toggle_settings()
                self.message(str(exc))
                return
            if 'points' in payload and len(payload['points']) != payload['config']['count']:
                self.message('指定火点数量不符，请重新选择')
                return
        now = time.monotonic()
        key = (action, payload.get('value'))
        if action in ('unlock', 'home'):
            if self.confirm != key or now >= self.until:
                self.confirm = key
                self.message('请在 3 秒内再次点击确认' + {'unlock': '解锁', 'home': '复位'}[action], 3)
                return
        self.confirm = None
        self.send({'action': action, **payload})
        if action not in ('view', 'speed', 'mute', 'dismiss', 'clear_trace'):
            self.clear_mode()
        if action == 'select':
            self.expected = payload['point'], now+3
        elif action in ('cancel', 'home', 'stop', 'emergency', 'source', 'scene', 'ignite',
                        'debug_start', 'imu', 'patrol'):
            self.expected = None
        if action in ('stop', 'emergency'):
            for k in ('start', 'patrol', 'imu', 'scene', 'arm', 'ignite', 'pause', 'resume', 'evac'):
                self.hold.pop(k, None)
        if action not in ('select', 'stop'):
            self.hold[action] = now+(.95 if action in ('scene', 'ignite', 'start', 'patrol', 'emergency') else .45)
        self.until = 0
        self.refresh()

    def receive(self, status):
        if self.lobby:
            return  # Never revive a dead scene with a queued status frame.
        old, self.s = self.s, {**EMPTY, **status}
        s = self.s
        was_ready = self.online and old['sim'] and old['state'] != 'switching'
        ready = s['sim'] and s['state'] != 'switching'
        self.last_status = time.monotonic()
        self.online = True
        changed = s['scene'] != old['scene']
        if not ready:
            self.cancel_layout()
        elif not was_ready or (changed and (track(s['scene']) or track(old['scene']))):
            self.schedule_layout()
        if changed or (not old['patrol'] and s['patrol']):
            self.hold.pop('scene', None)
        if s['phase'] == 'escape':
            self.hold.pop('evac', None)
        if s['state'] == 'paused':
            self.hold.pop('pause', None)
        elif old['state'] == 'paused':
            self.hold.pop('resume', None)
        if (changed or old['source'] != s['source'] or old['locked'] != s['locked']
                or s['state'] == 'switching' or (detected(s) and not detected(old))
                or (s['pending_fire'] and not old['pending_fire'])):
            self.clear_mode()
            self.until = 0
            self.expected = None
        if self.mode and not self.allowed('debug' if self.mode == 'debug' else 'specify'):
            self.clear_mode()
        # A proxy target is snapped to a 150 × 160 LCD cell, then rounded to cm.
        if self.expected and s['goal'] and math.dist(self.expected[0], s['goal']) <= .15:
            self.expected = None
        if s['result'] != old['result']:
            self.close_result()
            if s['result'] is not None:
                self.last_result = s['result']
                self.show_result()
        self.refresh()

    def tick(self):
        now = time.monotonic()
        if self.lobby:
            if self.request and now-self.request_at > 3 and now-self.session_at < 2:
                self.request = None
                self.message('请求未确认，请核对状态后重试')
            if self.until and now >= self.until:
                self.until, self.confirm = 0, None
            self.refresh_lobby()
            self.root.after(120, self.tick)
            return
        was_online = self.online
        self.online = self.last_status > 0 and now-self.last_status < 2
        expired = [k for k, expiry in self.hold.items() if now >= expiry]
        for k in expired:
            del self.hold[k]
        if was_online and not self.online:
            self.cancel_layout()
            self.clear_mode()
            self.expected = None
        if self.expected and now >= self.expected[1]:
            self.expected = None
            self.message('未收到目标预览，请核对后重新选点')
        if self.until and now >= self.until:
            self.until = 0
            self.confirm = None
            self.refresh()
        elif expired or self.online != was_online:
            self.refresh()
        elif self.burning:
            self.map.overlay()
        self.root.after(120, self.tick)

    def guidance(self):
        s = self.s
        if not self.online:
            return '等待演练中心连接，停止与紧停仍可用'
        if s['locked']:
            return '紧停已锁定，请确认安全后解锁'
        if self.burning:
            if self.restart_escape():
                return '已停车，点重新疏散从当前位置重算' if s['source'] != 'board' else '已停车，解除火警后重新巡检'
            if s['state'] == 'fire':
                return '请用实板启动应急，或解除火警' if s['source'] == 'board' else '按启动应急执行所选策略，或解除火警'
            if s['phase'] and s['state'] in ('scouting', 'escaping', 'paused', 'planning'):
                if s['source'] == 'board':
                    return '请在实板操作 · 空格停止'
                if s['state'] == 'paused':
                    if self.allowed('evac'):
                        return '撤离仅切换任务，点继续才发车 · 空格停止'
                    return '已暂停 · 点继续才发车 · 空格停止'
                if self.allowed('evac'):
                    return '立即撤离结束侦察 · 蓝线为规划 · 空格停止'
                return '粉：已走 · 蓝：规划 · 空格停止'
            return '体感已禁用 · 空格停止 · 解除后可继续巡检'
        if s['state'] == 'switching' or not s['sim']:
            return '等待仿真就绪'
        if self.mode == 'points':
            return f'火点 {len(self.drafts)}/{self.target_count} · 左键选白区 · Enter 起火 · 右键取消'
        if self.mode == 'debug':
            return '左键选调试起点 · Enter 确认瞬移，右键取消'
        if s['calibrating']:
            return '握稳传感器，校准后自动接管 · 空格停止'
        if s['driving']:
            return '倾斜操控 · 回正停车 · 空格退出体感'
        if s['pending_fire']:
            return '待观测 · 紫圈内无遮挡才能发现 · 空格停止'
        if not self.ready_source(s['source']):
            return '实板或地图未就绪，可切换至 PC 调试'
        if s['state'] in ('running', 'patrol', 'paused', 'planning'):
            takeover = '可体感接管' if self.allowed('imu') else '滚轮缩放'
            return f'粉：已走 · 蓝：剩余 · {takeover} · 空格停止'
        if s['patrol'] and s['source'] != 'board':
            return '点继续巡检从中断处恢复，或切换场景'
        if track(s['scene']):
            return 'Enter 自动行驶 · 空格停止'
        if s['source'] == 'board':
            return '请在实板上选点与出发 · 空格停止'
        return '左键点白区 · 右键取消 · Enter 出发 · 空格停止'

    def paint(self, key, enabled=True, tone='normal', text=None):
        # Leave hover/press state alone when only telemetry changed.
        style = enabled, tone, text
        if self.button_styles.get(key) == style:
            return
        self.button_styles[key] = style
        b = self.buttons[key]
        bg, fg = {'normal': (SOFT, INK), 'selected': (INK, PAPER), 'blue': (BLUE, PAPER),
                  'red': (RED, PAPER), 'green': (TEAL, PAPER), 'orange': (ORANGE, PAPER),
                  'stop': ('#ffe4e3', '#a81f30'), 'warm': ('#ffdfc8', '#933309'),
                  'map': ('#f6fafc', INK)}[tone]
        if not enabled and tone != 'selected':
            bg, fg = '#eaf0f4', '#869bac'
        b.configure(state='normal' if enabled else 'disabled', bg=bg, fg=fg, disabledforeground=fg,
                    activebackground=INK if enabled else bg, cursor='hand2' if enabled else '')
        if text is not None:
            b.configure(text=text)

    def refresh(self):
        if self.lobby:
            self.refresh_lobby()
            return
        s = self.s
        ready = self.online
        for key, ok, text in [('sim', s['sim'], '仿真在线' if s['sim'] else '仿真离线'),
                              ('board', s['board'], s['port'] or '实板在线' if s['board'] else '实板离线'),
                              ('map', s['map'] == 'match', {'match': '地图一致', 'mismatch': '地图不符',
                                                         'unknown': '地图待核'}[s['map']])]:
            self.labels[key].configure(text='● '+text if ready else {'sim': '仿真 —', 'board': '实板 —', 'map': '地图 —'}[key],
                                       fg=('#74e1bc' if ok else '#ffbc89') if ready else '#adbfcd')
        for key in self.buttons:
            if isinstance(key, tuple) and key[0] != 'launch':
                name, value = key
                current = ready and value == s[name]
                danger = key == ('scene', 'fire')
                tone = ('red' if danger and self.burning else 'selected') if current else ('warm' if danger else 'normal')
                self.paint(key, self.allowed(name, value), tone)
        for key in ('remaining', 'elapsed', 'replans'):
            val = s[key]
            self.labels[key].configure(text='—' if val is None or not ready else
                                       (f'{val:.1f}' if key != 'replans' else str(val)))
        lines = []
        for title, value in [('车位 / m', s['pose']), ('目标 / m', s['goal'])]:
            if value:
                lines.append(f'{title}\nX {value[0]:.2f}\nY {value[1]:.2f}')
        if s['fires']:
            x, y, r = s['fires'][0]
            lines.append(f'火点 1 / m\nX {x:.2f}\nY {y:.2f}\nR {r:.1f}')
        self.labels['location'].configure(text='\n\n'.join(lines))
        self.paint('emergency', True, 'red', '紧停锁定' if s['locked'] else '紧急停止')
        self.paint('stop', True, 'stop')
        self.paint('clear_trace', self.allowed('clear_trace'), 'map')
        # Reuse the patrol slot during an alarm. Enter stays bound to explicit start,
        # never to an in-motion evacuation or a resume from pause.
        visible, hidden = ('evac', 'patrol') if self.burning else ('patrol', 'evac')
        if not self.buttons[visible].winfo_manager():
            self.buttons[hidden].pack_forget()
            self.buttons[visible].pack(side='left', ipadx=31, before=self.labels['progress'])
        self.paint('evac', self.allowed('evac'), 'red')
        self.paint('patrol', self.allowed('patrol'), 'green',
                   '巡检中' if s['state'] == 'patrol' else '继续巡检' if s['patrol'] else '纯巡检')
        self.paint('home', self.allowed('home'), 'warm' if self.confirm == ('home', None) else 'normal',
                   '确认复位' if self.confirm == ('home', None) else '复位')
        self.paint('unlock', self.allowed('unlock'), 'orange', '确认解锁' if self.confirm == ('unlock', None) else '解锁')
        paused = s['state'] == 'paused'
        self.paint('pause', self.allowed('resume' if paused else 'pause'), 'green' if paused else 'normal',
                   '继续' if paused else '暂停')
        if self.mode == 'debug':
            self.paint('start', bool(self.drafts), 'orange', '确认瞬移')
        elif self.mode == 'points':
            self.paint('start', len(self.drafts) == self.target_count, 'orange', '确认起火')
        elif s['state'] == 'fire' or self.restart_escape():
            self.paint('start', self.allowed('start'), 'orange', '重新疏散' if self.restart_escape() else '启动应急')
        else:
            self.paint('start', self.allowed('start'), 'blue', '自动行驶' if track(s['scene']) else '确认出发')
        self.paint('ignite', self.allowed('ignite') and not self.mode, 'orange')
        self.paint('arm', self.allowed('arm'), 'warm')
        self.paint('specify', self.allowed('specify'), 'warm')
        self.paint('clear_fire', self.allowed('clear_fire'), 'green',
                   '解除火警' if self.burning else '清除火源' if s['pending_fire'] else
                   '取消定时' if s['countdown'] is not None else '解除火警')
        self.paint('mute', self.allowed('mute'), 'warm' if s['muted'] else 'normal', '恢复声音' if s['muted'] else '静音')
        self.paint('settings', True, 'warm', '收起设置 ▾' if self.expanded else '火灾设置 ▴')
        self.paint('imu', self.allowed('imu'), 'green' if s['driving'] else 'blue',
                   '校准中' if s['calibrating'] else '重新归零' if s['driving'] else '体感驾驶' if s['imu_online'] else '体感离线')
        self.paint('exit', self.allowed('select') and not self.mode, 'map')
        self.paint('debug', self.allowed('debug') and not self.mode, 'map')
        self.paint('cancel', bool(self.mode or self.confirm or self.allowed('cancel')), 'map')
        self.paint('result', self.last_result is not None, 'map')
        for key in ('plus', 'minus', 'fit'):
            self.paint(key, True, 'map')
        self.update_info()
        had_survey = self.map.survey is not None
        self.map.update_state(s, self.drafts, self.mode)
        if had_survey != (self.map.survey is not None):
            self.adapt_stage()
        if self.result_window:
            self.retry_button.configure(state='normal' if self.allowed('retry') else 'disabled')

    def fit_text(self, key, text, width):
        # A long controller notice must not displace the speed or safety controls.
        if key not in self.info_fonts:
            self.info_fonts[key] = tkinter.font.Font(root=self.root, font=self.labels[key]['font'])
        measure = self.info_fonts[key].measure
        if measure(text) <= width:
            return text
        lo, hi = 0, len(text)
        while hi-lo > 1:
            mid = (lo+hi)//2
            if measure(text[:mid]+'…') <= width:
                lo = mid
            else:
                hi = mid
        return text[:lo]+'…'

    def update_info(self):
        s = self.s
        state = STATES[s['state']]
        color = TEAL
        if s['calibrating']:
            state, color = '静止归零', ORANGE
        elif s['driving']:
            state, color = '体感驾驶', TEAL
        if s['state'] in ('error', 'blocked', 'stopped'):
            color = RED
        if self.burning:
            if s['state'] == 'safe':
                state, color = STATES['safe'], TEAL
            else:
                state, color = (f"火警 {len(s['fires'])} 处" if s['fires'] else '火警'), RED
        if s['locked']:
            state, color = '紧停锁定', RED
        if not self.online:
            state, color = ('连接中断' if self.last_status else '连接中'), SLATE
        progress = '火灾巡检：先巡检，按设置定时起火'
        notice = s['notice'] or '请选择终点或开始巡检'
        if track(s['scene']):
            progress = '粉：已走轨迹 · 空格停止'
            notice = s['notice'] or '跑道自动驾驶'
        elif show_patrol(s):
            index, total = s['patrol_index'], len(s['patrol_points'])
            progress = f"已到{index}/{total} · 完成{s['laps']} 圈"
            if s['observe_radius']:
                progress += f" · 紫圈{s['observe_radius']:g}m"
            if index < total and s['state'] == 'patrol':
                name = s['patrol_labels'][index] if index < len(s['patrol_labels']) else ''
                if not s['notice'] or s['notice'].startswith('巡检 '):
                    notice = f'下一站 {index+1} · {name}'.strip(' ·')
            elif not s['notice']:
                notice = '可继续巡检或切换场景' if s['patrol'] else '可开始纯巡检或切回仓库'
        elif self.burning:
            strategy = STRATEGIES.get(s['strategy'], '应急')
            limit = f"/{s['budget']}" if s['strategy'] == 'timed' else ''
            progress = f"{strategy}  覆盖{math.floor(s['coverage']*10)/10:.1f}%"
            if s['strategy'] != 'direct':
                progress += f"  {s['scout_time']:.0f}{limit}s"
        elif s['observe_radius'] and (s['countdown'] is not None or s['pending_fire']):
            progress = f"紫圈：观测半径 {s['observe_radius']:g} m"
        if s['driving'] and not self.burning:
            pitch, roll = s['tilt']
            linear, turn = s['velocity']
            notice = f'前后 {pitch:+.1f}°  左右 {roll:+.1f}°  {linear:+.2f} m/s  {turn:+.2f} rad/s'
        if self.expected:
            notice = '正在等待目标预览…'
        if self.burning:
            phase = {'scout': '侦察', 'escape': '撤离'}.get(s['phase'], '')
            task = STATES[s['state']]
            if s['state'] in ('planning', 'paused'):
                task = phase + task
            notice = task+' · '+(s['notice'] or '请确认现场安全')
        elif s['pending_fire']:
            notice = '待观测 · '+notice
        elif s['countdown'] is not None:
            notice = f"定时起火 {max(0, math.ceil(s['countdown']))} s · "+notice
        width = max(410, self.root.winfo_width()) - 14
        self.labels['progress'].configure(text=self.fit_text('progress', progress, width-152) if self.online else '等待连接')
        if self.online and self.burning and s['strategy'] != 'direct':
            self.coverage_bar.place(x=0, rely=1, anchor='sw', relwidth=s['coverage']/100.)
        else:
            self.coverage_bar.place_forget()
        if not self.online:
            notice = '状态已过期，地图为最后一帧' if self.last_status else '等待演练中心状态'
        if self.until:
            notice = self.feedback
        self.labels['state'].configure(text=state, fg=color)
        width -= self.labels['state'].winfo_reqwidth()+14
        telemetry = self.labels['telemetry']
        if self.burning and self.online:
            speed = (f"实速 {s['actual_speed']:.2f}" if s['actual_speed'] is not None else
                     f"指令 {s['velocity'][0]:.2f}")
            target = '—' if s['pace'] is None else f"{s['pace']:.2f}"
            retreat = s['retreat'] or '待评估'
            text = f'{speed} / 目标{target} m/s  退路：{retreat}'
            telemetry.configure(text=self.fit_text('telemetry', text, width))
            if not telemetry.winfo_manager():
                telemetry.pack(fill='x', before=self.labels['hint'])
        elif telemetry.winfo_manager():
            telemetry.pack_forget()
        self.labels['notice'].configure(text=self.fit_text('notice', notice.replace('\n', ' '), width),
                                        fg=ORANGE if self.until else INK)
        self.labels['hint'].configure(text=self.fit_text('hint', self.guidance(), width),
                                      fg=RED if self.burning else SLATE)

    def show_result(self):
        if self.result_window:
            self.result_window.lift()
            return
        data = self.last_result
        if not data:
            return
        win = self.result_window = tk.Toplevel(self.root)
        win.title('演练统计 · ATK')
        win.transient(self.root)
        win.resizable(False, False)
        win.configure(bg=PAPER)
        win.protocol('WM_DELETE_WINDOW', self.dismiss)
        win.bind('<Escape>', lambda e: self.dismiss())
        win.bind('<space>', self.stop_key)
        win.bind('<KeyRelease-space>', self.release_space)
        win.bind('<FocusOut>', self.release_space, add='+')
        color = TEAL if data['success'] else RED
        title = '演练成功' if data['success'] else '演练未完成'
        if data['success'] and 'coverage' in data:
            title = '安全撤离 · 全区已查' if data['coverage'] == 100 else '安全撤离 · 部分区域未查'
        tk.Label(win, text=title, font=font(21, True),
                 fg=PAPER, bg=color, pady=5).pack(fill='x')
        tk.Label(win, text=data['reason'], wraplength=370, font=font(15, True),
                 fg=INK, bg=PAPER, pady=5).pack(fill='x')
        if 'coverage' in data:
            strategy = STRATEGIES.get(data.get('strategy'), '应急侦察')
            if data.get('strategy') == 'timed' and 'budget' in data:
                strategy += f" {data['budget']} 秒"
            summary = ' · '.join(filter(None, [strategy, data.get('scout_reason'), data.get('retreat')]))
            tk.Label(win, text=summary, wraplength=370, font=font(13),
                     fg=SLATE, bg=PAPER, pady=3).pack(fill='x')
        grid = tk.Frame(win, bg=PAPER)
        grid.pack(fill='x', padx=12)
        collisions = data['collisions']
        items = [('用时', f"{data['time']:.1f} 秒"), ('行程', f"{data['length']:.2f} 米"),
                 ('重规划', f"{data['replans']} 次"), ('碰撞', '未统计' if collisions is None else f'{collisions} 次'),
                 ('已发现火源', f"{len(data['fires'])} 处"), ('进入已知危险区', '是' if data['danger'] else '否')]
        if 'coverage' in data:
            items += [('侦察用时', f"{data['scout_time']:.1f} 秒"), ('撤离用时', f"{data['escape_time']:.1f} 秒"),
                      ('火源总数', f"{data['total_fires']} 处"), ('漏报', f"{data['missed_fires']} 处"),
                      ('覆盖率', f"{math.floor(data['coverage']*10)/10:.1f}%"), ('实际进入危险区', '是' if data['actual_danger'] else '否')]
            if 'peak_speed' in data:
                items.append(('峰值速度', f"{data['peak_speed']:.2f} m/s"))
            for key, label, unit in [('scout_length', '侦察行程', ' m'), ('repeat_pct', '复行估计', '%'),
                                     ('tail_length', '99% 后行程', ' m'), ('max_plan_ms', '最慢选路', ' ms')]:
                if key in data:
                    value = data[key]
                    items.append((label, '未达到' if value is None else f'{value:.1f}{unit}'))
            items += [(name, f"{data[key+'_area']:.2f} m²") for key, name in (
                ('covered', '已观测'), ('unknown', '未知'), ('danger', '危险'),
                ('warning', '警戒'), ('stale', '过期'))]
        for i, (label, value) in enumerate(items):
            grid.columnconfigure(i % 2, weight=1, uniform='stat')
            tk.Label(grid, text=f'{label}  {value}', font=font(13), bg=SOFT, fg=INK,
                     pady=0).grid(row=i//2, column=i%2, padx=2, pady=1, sticky='ew')
        if data['fires']:
            points = [f'{i}·({x:.2f},{y:.2f})/R{r:g}' for i, (x, y, r) in enumerate(data['fires'], 1)]
            tk.Label(win, text='火点 / m    '+'    '.join(points), wraplength=372,
                     font=font(12), bg=PAPER, fg=ORANGE, pady=0).pack()
        actions = tk.Frame(win, bg=PAPER)
        actions.pack(fill='x', padx=12, pady=6)
        for text, fn, bg in [('关闭', self.dismiss, SLATE), ('再演一次', self.retry, BLUE)]:
            b = tk.Button(actions, text=text, command=fn, fg=PAPER, bg=bg, relief='flat',
                          font=font(14, True), takefocus=0, pady=4)
            b.bind('<space>', self.stop_key)
            b.pack(side='left', expand=True, fill='x', padx=2)
            self.retry_button = b
        self.retry_button.configure(state='normal' if self.allowed('retry') else 'disabled')
        win.update_idletasks()
        w, h = 400, win.winfo_reqheight()
        x = min(win.winfo_screenwidth()-w, self.root.winfo_rootx()+(self.root.winfo_width()-w)//2)
        y = min(win.winfo_screenheight()-h-40, self.root.winfo_rooty()+max(40, (self.root.winfo_height()-h)//2))
        win.geometry(f'{w}x{h}+{max(0, x)}+{max(0, y)}')

    def close_result(self):
        if self.result_window:
            self.result_window.destroy()
            self.result_window = None

    def dismiss(self):
        self.close_result()
        self.command('dismiss')

    def retry(self):
        if self.allowed('retry'):
            self.close_result()
            self.command('retry')


def main():
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String

    rclpy.init()
    node = rclpy.create_node('warehouse_ui', enable_rosout=False, start_parameter_services=False)
    try:
        root = tk.Tk()
        pub = node.create_publisher(String, '/drill/command', 10)
        session_send = None
        if os.environ.get('ATK_SESSION') == '1':
            session_pub = node.create_publisher(String, '/drill/session_command', 10)

            def session_send(payload):
                session_pub.publish(String(data=json.dumps(payload, allow_nan=False)))

        ui = Console(root, lambda payload: pub.publish(String(data=json.dumps(payload, allow_nan=False))),
                     session_send)
        if session_send:
            def session(msg):
                try:
                    data = json.loads(msg.data)
                except ValueError:
                    return
                if isinstance(data, dict):
                    ui.session_status(data)

            node.create_subscription(String, '/drill/session', session, 1)

        def status(msg):
            try:
                data = json.loads(msg.data)
            except ValueError:
                return
            if (isinstance(data, dict) and data.get('scene') in SCENES and
                    data.get('state') in STATES and data.get('source') in SOURCES):
                ui.receive(data)

        node.create_subscription(String, '/drill/status', status,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))

        def poll():
            if not rclpy.ok():
                root.destroy()
                return
            rclpy.spin_once(node, timeout_sec=0.)
            root.after(25, poll)

        root.after(0, poll)
        root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

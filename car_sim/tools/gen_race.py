# -*- coding: utf-8 -*-
"""Generate the point-to-point race scene and its centerline path.

The race scene now fills the rectangular arena with a vertical serpentine:
five up/down lanes joined by U-turns at alternating ends, with a few
obstacles near the lane edges.  The centerline is written to
config/race_path.txt so auto_lap.py can follow the exact same geometry.
"""
import math
import os

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WORLD_OUT = os.path.join(ROOT, 'worlds', 'racetrack.sdf')
PATH_OUT = os.path.join(ROOT, 'config', 'race_path.txt')

LANE_X = (-4.8, -2.4, 0.0, 2.4, 4.8)
Y_START = -3.7
Y_END = 3.7
TURN_R = 1.2
LANE_WIDTH = 2.0
N = 160
SEG_LEN = 0.80


def build_centerline():
    dense = []
    for j, x in enumerate(LANE_X):
        up = (j % 2 == 0)
        y0, y1 = (Y_START, Y_END) if up else (Y_END, Y_START)
        for k in range(120):
            dense.append((x, y0 + (y1 - y0) * k / 119.0))
        if j < len(LANE_X) - 1:
            cx = x + TURN_R
            cy = Y_END if up else Y_START
            for k in range(1, 80):
                if up:
                    ang = math.pi - math.pi * k / 80.0
                else:
                    ang = math.pi + math.pi * k / 80.0
                dense.append((cx + TURN_R * math.cos(ang),
                              cy + TURN_R * math.sin(ang)))

    cum = [0.0]
    for a, b in zip(dense, dense[1:]):
        cum.append(cum[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
    total = cum[-1]

    out = []
    for i in range(N):
        target = total * i / (N - 1)
        j = 0
        while j < len(cum) - 2 and cum[j + 1] < target:
            j += 1
        span = cum[j + 1] - cum[j]
        f = 0.0 if span <= 1e-12 else (target - cum[j]) / span
        a, b = dense[j], dense[j + 1]
        out.append((a[0] + (b[0] - a[0]) * f,
                    a[1] + (b[1] - a[1]) * f))
    return out, total


def tangent_at(path, i):
    a = path[max(0, i - 1)]
    b = path[min(len(path) - 1, i + 1)]
    return math.atan2(b[1] - a[1], b[0] - a[0])


def normal_at(path, i):
    yaw = tangent_at(path, i)
    return (-math.sin(yaw), math.cos(yaw)), yaw


def visual_pose(x, y, z, yaw):
    return '%.5f %.5f %.5f 0 0 %.6f' % (x, y, z, yaw)


def add_box(parts, name, x, y, z, yaw, size, color, collision=False):
    parts.append('        <visual name="%s">' % name)
    parts.append('          <pose>%s</pose>' % visual_pose(x, y, z, yaw))
    parts.append('          <geometry><box><size>%s</size></box></geometry>' %
                 ' '.join('%.4f' % v for v in size))
    parts.append('          <material><ambient>%s 1</ambient><diffuse>%s 1</diffuse></material>' %
                 (color, color))
    parts.append('        </visual>')
    if collision:
        parts.append('        <collision name="%s_c">' % name)
        parts.append('          <pose>%s</pose>' % visual_pose(x, y, z, yaw))
        parts.append('          <geometry><box><size>%s</size></box></geometry>' %
                     ' '.join('%.4f' % v for v in size))
        parts.append('        </collision>')


def main():
    path, total = build_centerline()
    with open(PATH_OUT, 'w', encoding='utf-8') as f:
        for x, y in path:
            f.write('%.6f %.6f\n' % (x, y))

    parts = []
    parts.append('<?xml version="1.0" ?>')
    parts.append('<sdf version="1.9">')
    parts.append('  <world name="arena">')
    parts.append('')
    parts.append('    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>')
    parts.append('    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>')
    parts.append('    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>')
    parts.append('')
    parts.append('    <gravity>0 0 -9.8</gravity>')
    parts.append('    <scene>')
    parts.append('      <ambient>0.55 0.55 0.58 1</ambient>')
    parts.append('      <background>0.62 0.72 0.82 1</background>')
    parts.append('      <grid>false</grid>')
    parts.append('      <shadows>false</shadows>')
    parts.append('    </scene>')
    parts.append('')
    parts.append('    <light type="directional" name="sun">')
    parts.append('      <cast_shadows>false</cast_shadows>')
    parts.append('      <pose>0 0 12 0 0 0</pose>')
    parts.append('      <diffuse>0.95 0.95 0.9 1</diffuse>')
    parts.append('      <specular>0.2 0.2 0.2 1</specular>')
    parts.append('      <direction>-0.4 0.2 -0.9</direction>')
    parts.append('    </light>')
    parts.append('')
    parts.append('    <model name="ground_plane">')
    parts.append('      <static>true</static>')
    parts.append('      <link name="link">')
    parts.append('        <collision name="collision">')
    parts.append('          <geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>')
    parts.append('        </collision>')
    parts.append('        <visual name="visual">')
    parts.append('          <geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>')
    parts.append('          <material>')
    parts.append('            <ambient>0.30 0.36 0.28 1</ambient>')
    parts.append('            <diffuse>0.34 0.42 0.32 1</diffuse>')
    parts.append('          </material>')
    parts.append('        </visual>')
    parts.append('      </link>')
    parts.append('    </model>')
    parts.append('')
    for name, pose, size in [
        ('wall_north', '0 6.2 0.5 0 0 0', '12.8 0.2 1.0'),
        ('wall_south', '0 -6.2 0.5 0 0 0', '12.8 0.2 1.0'),
        ('wall_east', '6.2 0 0.5 0 0 0', '0.2 12.6 1.0'),
        ('wall_west', '-6.2 0 0.5 0 0 0', '0.2 12.6 1.0'),
    ]:
        parts.append('    <model name="%s">' % name)
        parts.append('      <static>true</static>')
        parts.append('      <pose>%s</pose>' % pose)
        parts.append('      <link name="link">')
        parts.append('        <collision name="c"><geometry><box><size>%s</size></box></geometry></collision>' % size)
        parts.append('        <visual name="v">')
        parts.append('          <geometry><box><size>%s</size></box></geometry>' % size)
        parts.append('          <material><ambient>0.8 0.8 0.82 1</ambient><diffuse>0.85 0.85 0.88 1</diffuse></material>')
        parts.append('        </visual>')
        parts.append('      </link>')
        parts.append('    </model>')
        parts.append('')

    # Invisible target for the fixed top-down map camera.
    parts.append('    <model name="map_anchor">')
    parts.append('      <static>true</static>')
    parts.append('      <pose>0 0 0.1 0 0 0</pose>')
    parts.append('      <link name="link">')
    parts.append('        <visual name="v">')
    parts.append('          <geometry><sphere><radius>0.01</radius></sphere></geometry>')
    parts.append('          <material><ambient>0.1 0.1 0.1 0</ambient><diffuse>0.1 0.1 0.1 0</diffuse></material>')
    parts.append('        </visual>')
    parts.append('      </link>')
    parts.append('    </model>')
    parts.append('')

    # Road ribbon.
    parts.append('    <model name="race_track">')
    parts.append('      <static>true</static>')
    parts.append('      <link name="link">')
    for i in range(N):
        x, y = path[i]
        yaw = tangent_at(path, i)
        add_box(parts, 'seg_%02d' % i, x, y, 0.005, yaw,
                (SEG_LEN, LANE_WIDTH, 0.01), '0.16 0.16 0.18')
        if i % 3 == 0 and i not in (0, N - 1):
            add_box(parts, 'dash_%02d' % i, x, y, 0.016, yaw,
                    (0.16, 0.07, 0.004), '0.95 0.95 0.95')
    parts.append('      </link>')
    parts.append('    </model>')
    parts.append('')

    # Checkered start/finish bands made of short squares, raised above road.
    for label, idx in (('start', 0), ('finish', N - 1)):
        x, y = path[idx]
        yaw = tangent_at(path, idx)
        tx, ty = math.cos(yaw), math.sin(yaw)
        nx, ny = -ty, tx
        parts.append('    <model name="%s_line">' % label)
        parts.append('      <static>true</static>')
        parts.append('      <link name="link">')
        ncols = int(round(LANE_WIDTH / 0.25))
        for row in range(2):
            along = (row - 0.5) * 0.25
            for col in range(ncols):
                across = (col - (ncols - 1) / 2.0) * 0.25
                px = x + tx * along + nx * across
                py = y + ty * along + ny * across
                color = '0.95 0.95 0.95' if (row + col) % 2 == 0 else '0.06 0.06 0.06'
                add_box(parts, 'chk_%d_%d' % (row, col), px, py, 0.018, yaw,
                        (0.23, 0.23, 0.004), color)
        parts.append('      </link>')
        parts.append('    </model>')
        parts.append('')

    # Traffic cones near the lane edges.
    cone_specs = [(10, 0.65), (18, -0.65), (42, 0.65), (50, -0.65),
                  (80, 0.65), (88, -0.65), (115, 0.65), (122, -0.65),
                  (148, 0.65)]
    for k, (idx, lateral) in enumerate(cone_specs):
        x, y = path[idx]
        n, yaw = normal_at(path, idx)
        px = x + n[0] * lateral
        py = y + n[1] * lateral
        parts.append('    <model name="cone_%d">' % (k + 1))
        parts.append('      <static>true</static>')
        parts.append('      <pose>%.4f %.4f 0.17 0 0 %.5f</pose>' % (px, py, yaw))
        parts.append('      <link name="link">')
        parts.append('        <collision name="c"><geometry><cylinder><radius>0.10</radius><length>0.34</length></cylinder></geometry></collision>')
        parts.append('        <visual name="v">')
        parts.append('          <geometry><cylinder><radius>0.10</radius><length>0.34</length></cylinder></geometry>')
        parts.append('          <material><ambient>0.95 0.45 0.10 1</ambient><diffuse>0.95 0.45 0.10 1</diffuse></material>')
        parts.append('        </visual>')
        parts.append('      </link>')
        parts.append('    </model>')
        parts.append('')

    # Two striped barriers near the lane edges.
    barrier_specs = [(72, 0.65), (105, -0.65)]
    for k, (idx, lateral) in enumerate(barrier_specs):
        x, y = path[idx]
        n, yaw = normal_at(path, idx)
        px = x + n[0] * lateral
        py = y + n[1] * lateral
        parts.append('    <model name="barrier_%d">' % (k + 1))
        parts.append('      <static>true</static>')
        parts.append('      <pose>%.4f %.4f 0.20 0 0 %.5f</pose>' % (px, py, yaw))
        parts.append('      <link name="link">')
        parts.append('        <collision name="c"><geometry><box><size>0.50 0.16 0.40</size></box></geometry></collision>')
        parts.append('        <visual name="v">')
        parts.append('          <pose>0 0 0 0 0 0</pose>')
        parts.append('          <geometry><box><size>0.50 0.16 0.40</size></box></geometry>')
        parts.append('          <material><ambient>0.85 0.10 0.10 1</ambient><diffuse>0.85 0.10 0.10 1</diffuse></material>')
        parts.append('        </visual>')
        for j in range(2):
            parts.append('        <visual name="stripe_%d">' % j)
            parts.append('          <pose>%.3f 0 0 0 0 0</pose>' % (-0.12 + 0.24 * j))
            parts.append('          <geometry><box><size>0.06 0.165 0.405</size></box></geometry>')
            parts.append('          <material><ambient>0.95 0.95 0.95 1</ambient><diffuse>0.95 0.95 0.95 1</diffuse></material>')
            parts.append('        </visual>')
        parts.append('      </link>')
        parts.append('    </model>')
        parts.append('')

    parts.append('  </world>')
    parts.append('</sdf>')
    text = '\n'.join(parts) + '\n'
    with open(WORLD_OUT, 'w', encoding='utf-8') as f:
        f.write(text)

    # Rough min turning radius from sampled tangents.
    radii = []
    for i in range(1, N - 1):
        a, b, c = path[i - 1], path[i], path[i + 1]
        ab = math.hypot(b[0] - a[0], b[1] - a[1])
        bc = math.hypot(c[0] - b[0], c[1] - b[1])
        ac = math.hypot(c[0] - a[0], c[1] - a[1])
        area = abs((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])) * 0.5
        if area > 1e-9:
            radii.append((ab * bc * ac) / (4.0 * area))
    print('written:', WORLD_OUT)
    print('written:', PATH_OUT)
    print('path points:', len(path), 'length: %.2f m' % total)
    print('min turning radius: %.2f m' % (min(radii) if radii else 0.0))


if __name__ == '__main__':
    main()

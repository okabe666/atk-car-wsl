# -*- coding: utf-8 -*-
"""生成带椭圆跑道的 Gazebo 世界文件 arena.sdf。

赛道：中心线椭圆 a=4.2m b=2.6m，路宽 1.2m，用 72 段小方块拼出。
小车出生点设在 (0, -2.6)，车头朝 +x，正好在赛道中心线上。
"""
import math
import os

A = 4.2      # 椭圆长半轴
B = 2.6      # 椭圆短半轴
WIDTH = 1.2  # 赛道宽度
N = 72       # 分段数

OUT = os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
    'worlds', 'arena.sdf')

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

# ---------- 地面 ----------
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

# ---------- 围墙 ----------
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

# ---------- 赛道路面（视觉，无碰撞） ----------
parts.append('    <!-- ===== 赛道：椭圆环 ===== -->')
parts.append('    <model name="race_track">')
parts.append('      <static>true</static>')
parts.append('      <link name="link">')
for i in range(N):
    t = 2 * math.pi * i / N
    x = A * math.cos(t)
    y = B * math.sin(t)
    # 切线方向
    tx = -A * math.sin(t)
    ty = B * math.cos(t)
    yaw = math.atan2(ty, tx)
    seg_len = 0.34
    parts.append('        <visual name="seg_%02d">' % i)
    parts.append('          <pose>%.4f %.4f 0.005 0 0 %.5f</pose>' % (x, y, yaw))
    parts.append('          <geometry><box><size>%.3f %.3f 0.01</size></box></geometry>' % (seg_len, WIDTH))
    parts.append('          <material><ambient>0.16 0.16 0.18 1</ambient><diffuse>0.20 0.20 0.22 1</diffuse></material>')
    parts.append('        </visual>')
    # 车道中心虚线（每隔一段画一条）
    if i % 3 == 0:
        parts.append('        <visual name="dash_%02d">' % i)
        parts.append('          <pose>%.4f %.4f 0.016 0 0 %.5f</pose>' % (x, y, yaw))
        parts.append('          <geometry><box><size>0.16 0.07 0.004</size></box></geometry>')
        parts.append('          <material><ambient>0.95 0.95 0.95 1</ambient><diffuse>1 1 1 1</diffuse></material>')
        parts.append('        </visual>')
parts.append('      </link>')
parts.append('    </model>')
parts.append('')

# ---------- 起跑线 ----------
# The start/finish marker is intentionally left to the regular centerline
# dashes.  A separate decorative start bar had a different spacing and looked
# like a long white strip.
parts.append('')

# ---------- 场地中心装饰（在赛道内圈，不影响行驶） ----------
for name, pose, r, h, color in [
    ('cone_1', '0 0.6 0.15 0 0 0', 0.10, 0.30, '0.95 0.45 0.10'),
    ('cone_2', '-0.8 -0.6 0.15 0 0 0', 0.10, 0.30, '0.95 0.45 0.10'),
    ('cone_3', '0.9 -0.9 0.15 0 0 0', 0.10, 0.30, '0.95 0.45 0.10'),
]:
    parts.append('    <model name="%s">' % name)
    parts.append('      <static>true</static>')
    parts.append('      <pose>%s</pose>' % pose)
    parts.append('      <link name="link">')
    parts.append('        <visual name="v">')
    parts.append('          <geometry><cylinder><radius>%.2f</radius><length>%.2f</length></cylinder></geometry>' % (r, h))
    parts.append('          <material><ambient>%s 1</ambient><diffuse>%s 1</diffuse></material>' % (color, color))
    parts.append('        </visual>')
    parts.append('      </link>')
    parts.append('    </model>')
    parts.append('')

# ---------- 全局视角相机锚点（不可见） ----------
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

parts.append('  </world>')
parts.append('</sdf>')

text = '\n'.join(parts) + '\n'
os.makedirs(os.path.dirname(OUT), exist_ok=True)
with open(OUT, 'w', encoding='utf-8') as f:
    f.write(text)

print('written:', OUT)
print('size:', len(text), 'bytes')
print('track segments:', N)

#!/usr/bin/env python3
"""Add a fire-exit door and an outside escape corridor to the warehouse.

The original bcr_bot warehouse wall is one large mesh with no opening.  Replace
it with matching perimeter walls that have a 2.2 m door in the +Y wall, then add
an open exit corridor, open door leaves, a green EXIT sign and a map corridor.
"""
import re
from pathlib import Path

import numpy as np
from PIL import Image

# Historical generator: never point at the live warehouse by default.
ROOT = Path(__file__).resolve().parent / 'scratch'
WORLD = ROOT / 'worlds' / 'warehouse.sdf'
MAP = ROOT / 'config' / 'warehouse_map.pgm'


def box_link(name, size, pose, color, collision=True):
    sx, sy, sz = size
    x, y, z, roll, pitch, yaw = pose
    col = ''
    if collision:
        col = f'''      <collision name="collision">
        <geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
      </collision>
'''
    return f'''    <link name="{name}">
      <pose>{x} {y} {z} {roll} {pitch} {yaw}</pose>
{col}      <visual name="visual">
        <geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
        <material>
          <ambient>{color[0]} {color[1]} {color[2]} 1</ambient>
          <diffuse>{color[0]} {color[1]} {color[2]} 1</diffuse>
          <specular>0.2 0.2 0.2 1</specular>
        </material>
      </visual>
    </link>
'''


def sign_letters(prefix, y, zc, scale=1.0):
    """Small white EXIT lettering on the green sign, facing -Y."""
    links = []
    s = scale
    def add(name, x, z, sx, sz, pitch=0.0):
        links.append(box_link(f'{prefix}_{name}', (sx*s, 0.025, sz*s),
                              (x*s, y, zc + z*s, 0, pitch, 0), (0.98, 0.98, 0.98),
                              collision=False))
    # E
    add('E_v', -0.58, 0.0, 0.055, 0.30)
    for n, dz in enumerate((0.15, 0.0, -0.15)):
        add(f'E_{n}', -0.50, dz, 0.16, 0.05)
    # X
    add('X_a', -0.18, 0.0, 0.06, 0.42, 0.72)
    add('X_b', -0.18, 0.0, 0.06, 0.42, -0.72)
    # I
    add('I', 0.12, 0.0, 0.055, 0.30)
    # T
    add('T_v', 0.45, -0.02, 0.055, 0.30)
    add('T_top', 0.45, 0.15, 0.20, 0.05)
    return ''.join(links)


def build_world():
    text = WORLD.read_text(encoding='utf-8')
    # Remove the original unbroken perimeter wall so the new wall has a door.
    text = re.sub(r'\s*<model name="aws_robomaker_warehouse_WallB_01_001">.*?</model>',
                  '', text, flags=re.S)
    # Clear the small props that sit directly in front of the new exit door.
    for prop in ('aws_robomaker_warehouse_Bucket_01_020',
                 'aws_robomaker_warehouse_Bucket_01_022'):
        text = re.sub(r'\s*<model name="' + re.escape(prop) + r'">.*?</model>',
                      '', text, flags=re.S)
    # Remove any previous fire-exit model (idempotent).
    text = re.sub(r'\s*<model name="fire_exit">.*?</model>', '', text, flags=re.S)

    gray = (0.73, 0.74, 0.76)
    frame = (0.10, 0.14, 0.20)
    door = (0.92, 0.48, 0.05)
    corridor = (0.62, 0.64, 0.66)
    green = (0.02, 0.48, 0.18)
    links = []
    # Perimeter, door is 2.2 m wide in the +Y wall at x in [-1.1, 1.1].
    links.append(box_link('wall_south', (14.0, 0.22, 9.0), (0, -10.45, 4.5, 0, 0, 0), gray))
    links.append(box_link('wall_west', (0.22, 21.12, 9.0), (-7, 0, 4.5, 0, 0, 0), gray))
    links.append(box_link('wall_east', (0.22, 21.12, 9.0), (7, 0, 4.5, 0, 0, 0), gray))
    links.append(box_link('wall_north_left', (5.9, 0.22, 9.0), (-4.05, 10.45, 4.5, 0, 0, 0), gray))
    links.append(box_link('wall_north_right', (5.9, 0.22, 9.0), (4.05, 10.45, 4.5, 0, 0, 0), gray))
    links.append(box_link('wall_north_header', (2.2, 0.22, 5.2), (0, 10.45, 6.4, 0, 0, 0), gray))
    # Door frame.
    links.append(box_link('door_post_l', (0.14, 0.30, 3.7), (-1.15, 10.45, 1.85, 0, 0, 0), frame))
    links.append(box_link('door_post_r', (0.14, 0.30, 3.7), (1.15, 10.45, 1.85, 0, 0, 0), frame))
    links.append(box_link('door_lintel', (2.44, 0.30, 0.16), (0, 10.45, 3.76, 0, 0, 0), frame))
    # Open double door leaves, swung out along the corridor.
    links.append(box_link('door_leaf_l', (0.07, 1.0, 2.9), (-1.02, 11.0, 1.45, 0, 0, 0), door))
    links.append(box_link('door_leaf_r', (0.07, 1.0, 2.9), (1.02, 11.0, 1.45, 0, 0, 0), door))
    # Exit corridor floor and side walls, then a separate safe room.
    links.append(box_link('corridor_floor', (2.4, 1.75, 0.04), (0, 11.325, 0.02, 0, 0, 0), corridor, collision=False))
    links.append(box_link('corridor_wall_l', (0.15, 1.75, 2.8), (-1.2, 11.325, 1.4, 0, 0, 0), gray))
    links.append(box_link('corridor_wall_r', (0.15, 1.75, 2.8), (1.2, 11.325, 1.4, 0, 0, 0), gray))
    # Safe room: 5.0 m x 3.0 m, opening to the corridor at its south side.
    links.append(box_link('safe_room_floor', (5.0, 3.0, 0.04), (0, 13.7, 0.02, 0, 0, 0), corridor, collision=False))
    links.append(box_link('safe_room_wall_l', (0.15, 3.0, 2.8), (-2.5, 13.7, 1.4, 0, 0, 0), gray))
    links.append(box_link('safe_room_wall_r', (0.15, 3.0, 2.8), (2.5, 13.7, 1.4, 0, 0, 0), gray))
    links.append(box_link('safe_room_wall_n', (5.15, 0.15, 2.8), (0, 15.2, 1.4, 0, 0, 0), gray))
    links.append(box_link('safe_room_wall_sl', (1.3, 0.15, 2.8), (-1.85, 12.2, 1.4, 0, 0, 0), gray))
    links.append(box_link('safe_room_wall_sr', (1.3, 0.15, 2.8), (1.85, 12.2, 1.4, 0, 0, 0), gray))
    # Exit sign board and threshold stripe at the far side of the safe room.
    links.append(box_link('exit_sign', (1.8, 0.07, 0.55), (0, 15.10, 2.9, 0, 0, 0), green, collision=False))
    links.append(sign_letters('exit', 15.06, 2.9))
    links.append(box_link('exit_stripe', (1.9, 0.22, 0.02), (0, 14.80, 0.05, 0, 0, 0), green, collision=False))
    snippet = '\n    <model name="fire_exit">\n      <static>true</static>\n' + ''.join(links) + '    </model>\n'
    text = text.replace('  </world>', snippet + '  </world>', 1)
    WORLD.write_text(text, encoding='utf-8')
    print('world updated', WORLD)


def build_map():
    arr = np.array(Image.open(MAP).convert('L'))
    h, w = arr.shape
    res = 0.05
    ox, oy = -14.3, -15.5
    for row in range(h):
        y = oy + (row + 0.5) * res
        if y < 9.8 or y > 14.9:
            continue
        for col in range(w):
            x = ox + (col + 0.5) * res
            if -1.0 <= x <= 1.0 and y <= 12.2:
                arr[row, col] = 254
            elif -2.2 <= x <= 2.2 and 12.2 <= y <= 15.0:
                arr[row, col] = 254
    Image.fromarray(arr).save(MAP)
    print('map updated', MAP)


if __name__ == '__main__':
    if not WORLD.is_file() or not MAP.is_file():
        raise SystemExit('Legacy only: supply copies under scratch/worlds and scratch/config first')
    build_world()
    build_map()

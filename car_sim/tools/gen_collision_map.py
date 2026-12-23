#!/usr/bin/env python3
"""Generate a separate warehouse occupancy grid from this project's static Gazebo collisions."""
import argparse
import json
import math
import subprocess
import xml.etree.ElementTree as ET
from itertools import product
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

PACKAGE = Path(__file__).resolve().parents[1]
MODELS = PACKAGE.parent / 'models'
WORLD = PACKAGE / 'worlds/warehouse.sdf'
ORIGIN = np.array([-14.3, -15.5])
RES = 0.05
W, H = 587, 624  # warehouse_ui: row 0 is south; do not flip for display
FREE, WALL, UNKNOWN = 254, 0, 205


def numbers(text):
    return np.array([float(s) for s in text.split()])


def pose(node):
    p = node.find('pose')
    if p is None:
        return np.eye(4)
    if p.get('relative_to') or p.get('frame') or p.get('degrees'):
        raise ValueError(f'Unsupported pose reference: {p.attrib}')
    x, y, z, roll, pitch, yaw = numbers(p.text)
    cr, cp, cy = np.cos([roll, pitch, yaw])
    sr, sp, sy = np.sin([roll, pitch, yaw])
    return np.array([[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr, x],
                     [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr, y],
                     [-sp, cp*sr, cp*cr, z], [0, 0, 0, 1]])


def transform(xyz, matrix):
    return xyz @ matrix[:3, :3].T + matrix[:3, 3]


def dae_triangles(mesh):
    # The AWS collision meshes use one Z_UP node, with translation in the last column.
    uri = mesh.findtext('uri')
    if not uri.startswith('file://models/'):
        raise ValueError(uri)
    file = (MODELS / uri.removeprefix('file://models/')).resolve()
    file.relative_to(MODELS.resolve())
    root = ET.parse(file).getroot()
    for elem in root.iter():
        elem.tag = elem.tag.split('}')[-1]
    if root.findtext('asset/up_axis') != 'Z_UP':
        raise ValueError(f'Expected Z_UP: {file}')
    unit = float(root.find('asset/unit').get('meter'))
    node, = root.findall('.//visual_scene//node')
    matrix = numbers(node.findtext('matrix')).reshape(4, 4)
    instance, = node.findall('instance_geometry')
    geometry, = root.findall('library_geometries/geometry')
    if instance.get('url') != '#' + geometry.get('id'):
        raise ValueError(f'Unexpected geometry: {file}')
    data = geometry.find('mesh')
    pos = data.find("vertices/input[@semantic='POSITION']").get('source')[1:]
    source = data.find(f"source[@id='{pos}']")
    stride = int(source.find('technique_common/accessor').get('stride'))
    xyz = numbers(source.findtext('float_array')).reshape(-1, stride)[:, :3]
    xyz = transform(xyz, matrix) * unit * numbers(mesh.findtext('scale', '1 1 1'))
    faces, = data.findall('triangles')
    width = 1 + max(int(i.get('offset')) for i in faces.findall('input'))
    offset = int(faces.find("input[@semantic='VERTEX']").get('offset'))
    index = np.fromstring(faces.findtext('p'), dtype=int, sep=' ')
    index = index.reshape(int(faces.get('count')), 3, width)[:, :, offset]
    return xyz[index]


def box_triangles(size):
    pts = np.array(list(product((-0.5, 0.5), repeat=3))) * size
    quads = [[0, 1, 3, 2], [4, 6, 7, 5], [0, 4, 5, 1],
             [2, 3, 7, 6], [0, 2, 6, 4], [1, 5, 7, 3]]
    return pts[np.array(quads)[:, [[0, 1, 2], [0, 2, 3]]].reshape(-1, 3)]


def collisions(world):
    for model in world.findall('model'):
        name = model.get('name')
        parent = pose(model)
        include = model.find('include')
        if include is not None:
            uri = include.findtext('uri')
            folder = (MODELS / uri.removeprefix('model://')).resolve()
            folder.relative_to(MODELS.resolve())
            model = ET.parse(folder / 'model.sdf').find('model')
            parent = parent @ pose(include) @ pose(model)
        for link in model.findall('link'):
            for col in link.findall('collision'):
                geom = col.find('geometry')
                if name == 'ground_plane' and geom.find('plane') is not None:
                    continue
                if geom.find('mesh') is not None:
                    tri = dae_triangles(geom.find('mesh'))
                elif geom.find('box') is not None:
                    tri = box_triangles(numbers(geom.findtext('box/size')))
                else:
                    raise ValueError(f'Unsupported collision: {name}/{link.get("name")}')
                yield name, link.get('name'), transform(tri, parent @ pose(link) @ pose(col))


def clip(poly, axis, limit, sign):
    """Clip a convex polygon against one horizontal slab or raster row boundary."""
    result = []
    for i, b in enumerate(poly):
        a = poly[i - 1]
        inside = (b[axis] - limit) * sign >= 0
        if inside != ((a[axis] - limit) * sign >= 0):
            result.append(a + (b - a) * ((limit - a[axis]) / (b[axis] - a[axis])))
        if inside:
            result.append(b)
    return result


def rasterize(triangles, low, high):
    """Union of surface footprints in the car's height band and solid interiors.

    A vertical ray through a solid either crosses its boundary inside the band,
    or stays inside over the entire band. One interior scan therefore suffices.
    """
    grid = np.zeros((H, W), dtype=bool)
    z = low + (high - low) * 0.473
    crossings = {}
    for tri in triangles:
        if tri[:, 2].max() < low or tri[:, 2].min() > high:
            continue
        poly = clip(clip(tri, 2, low, 1), 2, high, -1)
        if not poly:
            continue
        # Conservative coverage of thin plates: cover each touched cell, not just its centre.
        xy = (np.array(poly)[:, :2] - ORIGIN) / RES
        for r in range(max(0, math.floor(min(xy[:, 1]))), min(H, math.floor(max(xy[:, 1])) + 1)):
            strip = clip(clip(xy, 1, r, 1), 1, r + 1, -1)
            if strip:
                xs = [p[0] for p in strip]
                grid[r, max(0, math.floor(min(xs))):max(0, math.floor(max(xs)) + 1)] = True
        segment = []
        for k, b in enumerate(tri):
            a = tri[k-1]
            if (a[2] > z) != (b[2] > z):
                segment.append(a + (b-a) * ((z-a[2]) / (b[2]-a[2])))
        if len(segment) != 2:
            continue
        (x0, y0), (x1, y1) = (np.array(segment)[:, :2] - ORIGIN) / RES
        if y0 == y1:
            continue
        normal_x = np.cross(tri[1]-tri[0], tri[2]-tri[0])[0]
        for r in range(math.ceil(min(y0, y1)-0.5), math.ceil(max(y0, y1)-0.5)):
            x = x0 + (r + 0.5 - y0) * (x1 - x0) / (y1 - y0)
            crossings.setdefault(r, []).append((x, 1 if normal_x > 0 else -1))
    for r, hits in crossings.items():
        winding = 0
        for x, direction in sorted(hits):
            if not winding:
                start = math.floor(x)
            winding += direction
            if not winding and 0 <= r < H:
                grid[r, max(start, 0):max(0, math.floor(x) + 1)] = True
        if winding:
            raise ValueError(f'Open collision slice at row {r}')
    return grid


def car_height():
    robot = ET.parse(PACKAGE / 'urdf/car.urdf')
    wheel_z = numbers(robot.find("joint[@name='rear_left_wheel_joint']/origin").get('xyz'))[2]
    radius = float(robot.find("link[@name='rear_left_wheel']/collision/geometry/cylinder").get('radius'))
    body = robot.find("link[@name='base_link']/collision")
    return radius - wheel_z + numbers(body.find('geometry/box').get('size'))[2] / 2


def generate(world):
    parts = list(collisions(world))
    floor, = [tri for name, _, tri in parts if 'warehouse_GroundB_' in name]
    top = floor[:, :, 2].max()
    height = car_height()
    occupied = np.zeros((H, W), dtype=bool)
    for name, link, tri in parts:
        if tri is floor:
            continue
        # Warehouse objects stand on GroundB; exterior walls span both floor levels.
        low = 0.0 if name == 'fire_exit' else top
        occupied |= rasterize(tri, low + 1e-6, top + height)
    # Pillow floodfill silently skips read-only numpy-backed images.
    image = Image.fromarray(np.where(occupied, WALL, FREE).astype(np.uint8)).copy()
    ImageDraw.floodfill(image, (0, 0), UNKNOWN)
    if image.getpixel((0, 0)) != UNKNOWN or image.getpixel((286, 310)) != FREE:
        raise ValueError('Check warehouse enclosure and outside flood fill')
    return np.array(image)


def verify_live(world):
    raw = subprocess.check_output(['gz', 'topic', '-t', '/world/default/pose/info',
                                   '-n', '1', '-e', '--json-output'], timeout=12)
    online = {p['name']: p for p in json.loads(raw)['pose']}
    checked = 0
    for m in world.findall('model'):
        if m.find('include') is None and m.get('name') != 'fire_exit':
            continue
        msg = online[m.get('name')]
        xyz = [msg.get('position', {}).get(k, 0) for k in 'xyz']
        x, y, z, w = [msg.get('orientation', {}).get(k, 0) for k in 'xyzw']
        skew = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
        rotation = np.eye(3) + 2 * (w * skew + skew @ skew)
        if not np.allclose(pose(m)[:3], np.column_stack((rotation, xyz)), atol=1e-5, rtol=0):
            raise ValueError(f'Live pose differs: {m.get("name")}')
        checked += 1
    print(f'Gazebo matched {checked} static world poses')


def comparison(grid, old, path):
    canvas = Image.new('RGB', (1490, 956), '#f3f6fa')
    label = ImageDraw.Draw(canvas)
    font = Path('/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc')
    def text(x, y, cn, en, size=22):
        if font.exists():
            label.text((x, y), cn, fill='#152e47', font=ImageFont.truetype(str(font), size))
        else:
            label.text((x, y), en, fill='#152e47')
    text(28, 14, '仓库地图    /    Gazebo 碰撞几何核对', 'Warehouse collision map', 31)
    text(28, 62, '世界坐标：向右 +X，向下 +Y。三图同尺度裁切，未加入车身安全距离。',
         'Right +X, down +Y; same crop, no safety inflation.')
    for k, (cn, en) in enumerate([('01   原规划地图', 'Old'), ('02   碰撞体生成图', 'New'), ('03   占用变化', 'Difference')]):
        x = 28 + 486*k
        text(x, 114, cn, en, 24)
        data = old if k == 0 else grid
        rgb = np.empty((H, W, 3), dtype=np.uint8)
        rgb[data == UNKNOWN] = [205, 214, 226]
        rgb[data == WALL] = [34, 53, 76]
        rgb[data == FREE] = 255
        if k == 2:
            rgb[(old == FREE) & (grid == WALL)] = [211, 62, 35]
            rgb[(old != FREE) & (grid == FREE)] = [23, 159, 144]
        im = Image.fromarray(rgb).crop((116, 80, 456, 624)).resize((455, 728), 0)
        canvas.paste(im, (x, 158))
    text(28, 902, '深蓝：障碍    白：空地    灰：未知或墙外    红：原空地现为障碍    青：原非空地现为空地',
         'Navy: wall   White: free   Gray: unknown   Red: free to wall   Teal: blocked to free')
    canvas.save(path)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out', type=Path, required=True, help='new, empty output directory')
    ap.add_argument('--check-live', action='store_true', help='verify poses in running warehouse')
    args = ap.parse_args()
    world = ET.parse(WORLD).find('world')
    if args.check_live:
        verify_live(world)
    grid = generate(world)
    old = np.asarray(Image.open(PACKAGE / 'tests/fixtures/maps/warehouse_before.pgm'))
    dest = args.out
    dest.mkdir(parents=True, exist_ok=False)
    Image.fromarray(grid).save(dest / 'warehouse_collision.pgm')
    (dest / 'warehouse_collision.yaml').write_text(
        '# Project coordinates: row 0 is south; row increases with world +Y.\n'
        'image: warehouse_collision.pgm\nmode: trinary\n'
        f'resolution: {RES}\norigin: [{ORIGIN[0]}, {ORIGIN[1]}, 0]\n'
        'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n', encoding='utf-8')
    comparison(grid, old, dest / 'comparison.png')
    print('Grid:', grid.shape, 'occupied:', (grid == WALL).sum(), 'free:', (grid == FREE).sum(),
          'old free -> wall:', ((old == FREE) & (grid == WALL)).sum())


if __name__ == '__main__':
    main()

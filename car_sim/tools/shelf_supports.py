#!/usr/bin/env python3
"""Rebuild the lower collisions of the three AWS shelf assets from their visual meshes."""
from pathlib import Path
import re
import sys
import xml.etree.ElementTree as ET

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from gen_collision_map import MODELS, clip, transform

# GroundB is 34 mm above zero; the car's top is 210 mm above that floor.
CUT = 0.25


def geometry(file):
    root = ET.parse(file).getroot()
    for n in root.iter():
        n.tag = n.tag.split('}')[-1]
    mesh, = root.findall('.//mesh')
    pos = mesh.find("vertices/input[@semantic='POSITION']").get('source')[1:]
    xyz = np.fromstring(mesh.findtext(f"source[@id='{pos}']/float_array"), sep=' ').reshape(-1, 3)
    mat = np.fromstring(root.findtext('.//node/matrix'), sep=' ').reshape(4, 4)
    assert root.findtext('asset/up_axis') == 'Z_UP' and float(root.find('asset/unit').get('meter')) == 0.01
    return mesh, transform(xyz, mat) * 0.01, mat


def feet(file, expected):
    mesh, xyz, _ = geometry(file)
    # Cluster low triangles by their overlapping XY bounds. A sloping brace
    # must be clipped before computing the bounds, not projected from the top.
    groups = []
    for faces in mesh.findall('triangles'):
        if not int(faces.get('count')):
            continue
        stride = 1 + max(int(k.get('offset')) for k in faces.findall('input'))
        offset = int(faces.find("input[@semantic='VERTEX']").get('offset'))
        idx = np.fromstring(faces.findtext('p'), sep=' ', dtype=int).reshape(-1, 3, stride)
        for tri in xyz[idx[:, :, offset]]:
            poly = clip(tri, 2, CUT, -1)
            if not poly:
                continue
            lo, hi = np.min(poly, axis=0), np.max(poly, axis=0)
            for i in reversed(range(len(groups))):
                a, b = groups[i]
                if np.all(lo[:2] <= b[:2] + .003) and np.all(hi[:2] >= a[:2] - .003):
                    lo, hi = np.minimum(a, lo), np.maximum(b, hi)
                    groups.pop(i)
            groups.append((lo, hi))
    groups.sort(key=lambda g: tuple(g[0][:2].round(3)))
    if len(groups) != expected:
        raise ValueError(f'{file.name}: expected {expected} supports, got {len(groups)}')
    for lo, hi in groups:
        hi[2] = CUT
        yield np.floor(lo*1000)/1000, np.ceil(hi*1000)/1000


def upper(file):
    # Only shorten the vertical panels. All upper vertices and original axes stay intact.
    _, xyz, matrix = geometry(file)
    assert not np.any((xyz[:, 2] > .04) & (xyz[:, 2] < CUT))
    xyz[:, 2] = np.maximum(xyz[:, 2], CUT)
    pts = transform(xyz * 100, np.linalg.inv(matrix))
    text = file.read_text(encoding='utf-8')
    coords = '\n'.join(' '.join(f'{x:.6f}' for x in p) for p in pts)
    out, count = re.subn(r'(<float_array [^>]*-POSITION-array[^>]*>).*?(</float_array>)',
                         lambda m: m[1]+'\n'+coords+'\n'+m[2], text, flags=re.S)
    assert count == 1
    return out


def rebuild(model, dest):
    dest.mkdir()
    (dest/'meshes').mkdir()
    stem = model.name
    src = model/'meshes'/f'{stem}_collision.DAE'
    upper_name = f'{stem}_upper.DAE'
    (dest/'meshes'/upper_name).write_text(upper(src), encoding='utf-8')
    text = (model/'model.sdf').read_text(encoding='utf-8')
    text = re.sub(r'\s*<!-- ATK supports -->.*?<!-- end ATK supports -->', '', text, flags=re.S)
    text = text.replace(src.name, upper_name)
    expected = 10 if 'ShelfF' in stem else 6
    blocks = ['      <!-- ATK supports -->']
    for i, (lo, hi) in enumerate(feet(model/'meshes'/f'{stem}_visual.DAE', expected)):
        pose = ' '.join(f'{v:.5f}' for v in (lo+hi)/2)
        size = ' '.join(f'{v:.5f}' for v in hi-lo)
        print(stem, i, pose, size)
        blocks.append(f'''      <collision name="support_{i}">
        <pose>{pose} 0 0 0</pose>
        <geometry><box><size>{size}</size></box></geometry>
      </collision>''')
    blocks.append('      <!-- end ATK supports -->')
    text = text.replace('</collision>', '</collision>\n'+'\n'.join(blocks), 1)
    assert len(ET.fromstring(text).findall('.//collision')) == expected + 1
    (dest/'model.sdf').write_text(text, encoding='utf-8')


if __name__ == '__main__':
    out = Path(sys.argv[1])
    out.mkdir()
    for folder in sorted(MODELS.glob('aws_robomaker_warehouse_Shelf[DEF]_01')):
        rebuild(folder, out/folder.name)

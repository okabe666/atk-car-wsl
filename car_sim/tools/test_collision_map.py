#!/usr/bin/env python3
"""Run inside the WSL ROS environment. Does not initialize ROS or access serial devices."""
import os
import sys
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from PIL import Image, ImageDraw

TOOLS = Path(__file__).resolve().parent
sys.path.insert(0, str(TOOLS))
sys.path.insert(0, str(TOOLS.parent / 'scripts'))
sys.path.extend(p for p in os.environ.get('PYTHONPATH', '').split(':') if p.startswith('/opt/ros/'))
import gen_collision_map as gen
from fire_sim import FireSim
from warehouse_ui import PlannerWindow


def cell(x, y):
    return tuple(int(round((v-o)/gen.RES - 0.5)) for v, o in zip((x, y), gen.ORIGIN))


class WarehouseMap(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.world = ET.parse(gen.WORLD).find('world')
        cls.parts = list(gen.collisions(cls.world))
        cls.grid = gen.generate(cls.world)

    def test_grid(self):
        self.assertEqual(self.grid.shape, (624, 587))
        self.assertEqual(set(np.unique(self.grid)), {0, 205, 254})
        self.assertAlmostEqual(gen.car_height(), 0.21)
        self.assertEqual(len(self.parts), 20+18+46)  # 6 short shelves x 6 feet + 10 long-shelf feet
        self.assertEqual(cell(0, 14.5), (286, 600))
        self.assertEqual(self.grid[0, 0], gen.UNKNOWN)
        self.assertEqual(self.grid[600, 286], gen.FREE)
        for x, y in [(0, -10.45), (-7, 0), (7, 0), (-0.45, 10), (1.02, 11), (0, 15.2)]:
            self.assertEqual(self.grid[cell(x, y)[::-1]], gen.WALL, (x, y))
        self.assertEqual(self.grid[cell(0, 10.45)[::-1]], gen.FREE)
        for pgm in ('candidate/warehouse_collision.pgm', 'config/warehouse_map.pgm'):
            np.testing.assert_array_equal(np.asarray(Image.open(gen.PACKAGE / pgm)), self.grid)

    def test_model_transforms(self):
        for name, _, tri in self.parts:
            if 'GroundB' in name:
                self.assertAlmostEqual(tri[:, :, 2].max(), 0.03423, places=4)
            if 'Lamp' in name:
                self.assertGreater(tri[:, :, 2].min(), 8)

    def test_shelf_feet_and_gaps(self):
        for model in self.world.findall('model'):
            name = model.get('name')
            if 'Shelf' not in name:
                continue
            geometry = [tri for obj, _, tri in self.parts if obj == name]
            self.assertEqual(len(geometry), 11 if 'ShelfF' in name else 7)
            self.assertGreaterEqual(geometry[0][:, :, 2].min(), .2499)
            for tri in geometry[1:]:
                center = (tri.min(axis=(0, 1)) + tri.max(axis=(0, 1))) / 2
                self.assertEqual(self.grid[cell(*center[:2])[::-1]], gen.WALL, name)
            # Former solid collision panels must have open spaces at car height.
            x, y = gen.pose(model)[:2, 3]
            self.assertEqual(self.grid[cell(x, y)[::-1]], gen.FREE, name)
        old = np.asarray(Image.open(gen.PACKAGE / 'candidate/warehouse_before_supports.pgm'))
        self.assertEqual(old[cell(-5.8, -1.06)[::-1]], gen.WALL)
        self.assertEqual(self.grid[cell(-5.8, -1.06)[::-1]], gen.FREE)
        # Long shelf accessible in the longitudinal direction after inflation.
        blocked = FireSim._inflate(SimpleNamespace(h=gen.H,w=gen.W), self.grid != gen.FREE, 9)
        self.assertFalse(any(blocked[cell(-5.8, y)[::-1]] for y in np.arange(-8,7,.025)))
        self.assertTrue(blocked[cell(4.73, -1.15)[::-1]])  # narrow gap, not a wall

    def test_six_boxes(self):
        # Independent analytic test at all 150x160 board target coordinates (cm rounding).
        r, c = np.indices((160, 150))
        x = (-1430 + ((2*c+1)*2935+150)//300) / 100
        y = (-1550 + ((2*r+1)*3120+160)//320) / 100
        col = np.rint((x+14.3)/0.05 - 0.5).astype(int)
        row = np.rint((y+15.5)/0.05 - 0.5).astype(int)
        total = 0
        for m in self.world.findall('model'):
            if 'ClutteringC_' not in m.get('name'):
                continue
            cx, cy, _, _, _, yaw = gen.numbers(m.findtext('pose'))
            co, si = np.cos(yaw), np.sin(yaw)
            mask = ((abs(co*(x-cx)+si*(y-cy)) < 0.88666687) &
                    (abs(-si*(x-cx)+co*(y-cy)) < 1.02994263))
            total += mask.sum()
            self.assertTrue((self.grid[row[mask], col[mask]] == gen.WALL).all(), m.get('name'))
        self.assertEqual(total, 571)

    def test_routes(self):
        goal = cell(0, 14.5)
        for radius, planner in [(9, PlannerWindow), (6, FireSim)]:
            obj = SimpleNamespace(h=gen.H, w=gen.W)
            walk = ~FireSim._inflate(obj, self.grid != gen.FREE, radius)
            obj.walk = obj.walkable = walk
            obj.line_clear = lambda a, b: PlannerWindow.line_clear(obj, a, b)
            # A four-connected path verifies the doorway without A* diagonal corner shortcuts.
            reachable = Image.fromarray(walk.astype(np.uint8)).copy()
            ImageDraw.floodfill(reachable, goal, 2)
            self.assertTrue(walk[goal[::-1]])
            for start in [cell(0, 0), cell(0, -2.6)]:
                with self.subTest(radius=radius, start=start):
                    self.assertEqual(reachable.getpixel(start), 2)
                    raw = planner.astar(obj, start, goal)
                    self.assertTrue(raw)
                    self.assertEqual((raw[0], raw[-1]), (start, goal))
                    self.assertTrue(any(y == cell(0, 10.45)[1] and abs(x-286) < 22 for x,y in raw))
                    route = planner.simplify(obj, raw)
                    print(f'{radius} cells: {start} -> {goal}: {len(raw)} cells, {len(route)} waypoints')
                    for a, b in zip(route, route[1:]):
                        self.assertTrue(obj.line_clear(a, b))
                        pts = np.rint(np.linspace(a, b, 1 + 20*max(abs(a[0]-b[0]), abs(a[1]-b[1])))).astype(int)
                        self.assertTrue(np.all(self.grid[pts[:, 1], pts[:, 0]] == gen.FREE))
                        if not np.all(walk[pts[:, 1], pts[:, 0]]):
                            print(f'  warning: simplified segment grazes inflation margin: {a} -> {b}')


if __name__ == '__main__':
    unittest.main(verbosity=2)

#!/usr/bin/env python3
"""Deterministic checks of random placement and the board/PC coordinate contract."""
import math
from pathlib import Path
import random
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'scripts'))
from drill_rules import settings, point, EXIT, board_target, choose_fires, compact_path
from route_grid import RouteGrid


class DrillRulesTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.grid = RouteGrid(ROOT/'config/warehouse_map.pgm')

    def test_sampling_and_clearance(self):
        current = (0., 0.)
        path = self.grid.plan(current, EXIT)
        for seed in range(9):
            count = seed % 3 + 1
            fires = choose_fires(self.grid, current, settings({'count':count}), route=path,
                                 rng=random.Random(seed))
            self.assertEqual(len(fires), count)
            for i,(x,y,r) in enumerate(fires):
                self.assertTrue(-10.25 < y < 10.2 and abs(x)<6.9)
                self.assertGreaterEqual(math.hypot(x,y), max(1.5,r+.55))
                self.assertTrue(self.grid.valid((x,y)))
                for f in fires[:i]:
                    self.assertGreater(math.dist(f[:2], (x,y)), r+f[2])
            route = self.grid.plan(current, EXIT, fires)
            self.assertTrue(self.grid.path_clear(route, fires))

    def test_no_invalid_fallback(self):
        for bad in [[(0,0)], [(1,13)], [(-1.57,2.3)], [(8,0)], []]:
            with self.assertRaises(ValueError):
                choose_fires(self.grid, (0,0), settings({}), bad)
        with self.assertRaises(ValueError):
            choose_fires(self.grid, EXIT, settings({}))
        fires = choose_fires(self.grid, (0,0), settings({}), [(0.36,9.9)])
        self.assertIsNone(self.grid.plan((0,0), EXIT, fires))

    def test_bounds(self):
        for data in [{'radius':0}, {'count':4}, {'auto':1}, {'minimum':10,'maximum':1}]:
            with self.assertRaises(ValueError):
                settings(data)
        with self.assertRaises(ValueError):
            point([float('nan'),0])

    def test_lcd_grid(self):
        self.assertEqual(board_target(self.grid, (-3.44,3.32)), (-3.44,3.32))
        self.assertEqual(board_target(self.grid, (0.08,14.43)), (0.08,14.43))
        with self.assertRaises(ValueError):
            board_target(self.grid, (-1.57,2.3))

    def test_compact_path(self):
        pts = [(i,0) for i in range(15)] + [(14,i) for i in range(1,12)]
        reduced = compact_path(pts)
        self.assertEqual(len(reduced),12)
        self.assertEqual((reduced[0], reduced[-1]),(pts[0],pts[-1]))
        self.assertIn((14,0),reduced)


if __name__ == '__main__':
    unittest.main(verbosity=2)

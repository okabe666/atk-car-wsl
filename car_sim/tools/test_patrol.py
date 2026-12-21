#!/usr/bin/env python3
"""Read-only patrol checks on the real warehouse PGM; no ROS, serial or simulator."""
import math
from pathlib import Path
import sys
import unittest

import numpy as np

sys.dont_write_bytecode = True
PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / 'scripts'))
from patrol import Patrol
from route_grid import RouteGrid


HOME = (0.0, 0.0)
DOOR_Y = 10.45  # fire_exit door plane, not the more restrictive fire spawn limit


class PatrolTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.grid = RouteGrid(PACKAGE / 'config/warehouse_map.pgm')
        cls.patrol = Patrol(cls.grid)

    def test_ordered_loop(self):
        g, p = self.grid, self.patrol
        self.assertEqual(p.radius, 4.0)
        self.assertEqual(p.points[-1], HOME)
        self.assertEqual(len(p.points), len(p.labels))
        self.assertTrue(all(isinstance(label, str) and label for label in p.labels))
        self.assertEqual(len(set(p.points)), len(p.points))
        expected = [HOME]
        for point in p.points:
            self.assertTrue(g.valid(point), point)
            c, r = g.cell(*point)
            # Keep stops in wide areas, even where the route crosses a narrow gap.
            self.assertTrue(g.walkable[r-5:r+6, c-5:c+6].all(), point)
            leg = g.plan(expected[-1], point)
            self.assertTrue(g.path_clear(leg), point)
            expected.extend(leg[1:])
        self.assertEqual(p.route, expected)
        self.assertTrue(g.path_clear(p.route[::-1]))
        self.assertLess(max(y for x, y in p.route), DOOR_Y)
        length = sum(map(math.dist, p.route, p.route[1:]))
        self.assertLess(length, 65.0)
        print(f'\n{len(p.points)} stops, {len(p.route)} vertices, {length:.3f} m: {p.points}')

    def test_sight(self):
        g, p = self.grid, self.patrol
        self.assertTrue(p.visible(HOME, (-4, 0)))
        self.assertFalse(p.visible(HOME, (0, 4.01)))
        self.assertFalse(p.visible(HOME, (math.nan, 0)))
        self.assertFalse(p.visible((20, 0), (20, 0)))
        self.assertFalse(p.visible(HOME, (-1.4, 2.0)))  # inside cargo
        self.assertFalse(g.valid((-1.4, 1.2)))  # inside vehicle margin, not cargo
        self.assertTrue(p.visible(HOME, (-1.4, 1.2)))
        for a, b in [((0.25, 2.3), (-3.5, 2.3)),       # cargo
                     ((-5.8, 3.45), (-3.8, 3.45)),     # west support
                     ((3.85, 0.2), (5.65, 0.2))]:      # east support
            self.assertTrue(g.valid(a) and g.valid(b))
            self.assertLess(math.dist(a, b), p.radius)
            self.assertFalse(p.visible(a, b))
            self.assertFalse(p.visible(b, a))
        self.assertTrue(p.visible((0.85, 9.35), (0.5, 13.2)))
        self.assertFalse(p.observable((0.5, 13.2)))  # fleeting view at maximum range
        self.assertFalse(p.observable((-1.4, 2.0)))

    def test_warehouse_coverage(self):
        g, p = self.grid, self.patrol
        # Use all 5 cm origin-connected white cell centres, not a downsampled
        # display, the candidate fire pool or the sensor's own visibility mask.
        _, northing = g.world(0, np.arange(g.walkable.shape[0]))
        cells = np.argwhere(g.walkable & (northing[:, None] < DOOR_Y))
        self.assertEqual(len(cells), 66831)
        blind = []
        for row, col in cells:
            target = g.world(int(col), int(row))
            if not p.observable(target):
                blind.append(target)
        covered = len(cells) - len(blind)
        print(f'\nStable coverage: {covered}/{len(cells)} ({covered/len(cells):.4%}), '
              f'{len(blind)} blind cells')
        self.assertFalse(blind, f'First blind cells: {blind[:10]}')

    def test_designated_fires(self):
        g, p = self.grid, self.patrol
        # Independent 2 cm replay: 0.30 m of sustained sight on one leg,
        # then a feasible escape for a single 1.2 m exclusion disk.
        for fire in [(0.8, 5.0), (-4.0, 2.0), (5.75, -3.7), (0.9, -4.7)]:
            self.assertTrue(g.valid(fire) and p.observable(fire))
            self.assertFalse(p.visible(HOME, fire))
            pose = None
            for a, b in zip(p.route, p.route[1:]):
                start = None
                for xy in np.linspace(a, b, 1 + math.ceil(math.dist(a, b)/0.02)):
                    sample = tuple(map(float, xy))
                    if not p.visible(sample, fire):
                        start = None
                    elif start is None:
                        start = sample
                    elif math.dist(start, sample) >= 0.30:
                        pose = sample
                        break
                if pose:
                    break
            self.assertIsNotNone(pose, fire)
            hazards = [(*fire, 1.2)]
            escape = g.plan(pose, (0.0, 14.5), hazards)
            self.assertTrue(g.path_clear(escape, hazards), (fire, pose))
            print(f'\nFire {fire}: observed from ({pose[0]:.2f}, {pose[1]:.2f}), escape clear')


if __name__ == '__main__':
    unittest.main(testRunner=unittest.TextTestRunner(stream=sys.stdout, verbosity=2))

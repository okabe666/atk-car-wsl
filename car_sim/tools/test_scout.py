#!/usr/bin/env python3
"""Read-only, offline scout regression and timing checks on the real fire map."""
import math
from pathlib import Path
import sys
from time import perf_counter
import unittest

import numpy as np

sys.dont_write_bytecode = True
PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / 'scripts'))
from drill_rules import EXIT
from patrol import Patrol
from route_grid import RouteGrid
from scout import Scout


HOME = (0., 0.)


class ScoutTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.grid = RouteGrid(PACKAGE / 'config/warehouse_map.pgm')
        cls.patrol = Patrol(cls.grid)
        _, y = cls.grid.world(0, np.arange(cls.grid.arr.shape[0]))
        cls.targets = cls.grid.walkable & (y[:, None] < 10.45)

    def test_confirmation(self):
        s = Scout(self.patrol)
        empty = s.snapshot()
        self.assertFalse(empty.flags.writeable)
        self.assertEqual(np.count_nonzero(self.targets), 66831)
        self.assertTrue(np.array_equal(s.layer([]), self.targets))
        for t in [0., .2, .2, .66, .95]:
            s.sample(HOME, t)
            self.assertFalse(s.snapshot().any())
        s.sample(HOME, .96)
        self.assertFalse(empty.any())
        self.assertTrue(s.snapshot().any())
        self.assertAlmostEqual(s.summary([])['covered_area']+s.summary([])['unknown_area'], 66831*.0025)
        s.sample((-4., 2.), 301.)
        stats = s.summary([])
        self.assertEqual(stats['stale_area'], stats['covered_area'])
        s.finish()
        labels = s.layer([]) & 127
        self.assertTrue(np.all(np.isin(labels[self.targets], [3, 4])))
        fires = [(0., 0., 1.2), (1., 0., 1.2)]
        stats = s.summary(fires*2)
        self.assertEqual(stats, s.summary(fires))
        layer = s.layer(fires)
        self.assertEqual(layer.dtype, np.uint8)
        for label, name in [(5, 'danger_area'), (6, 'warning_area')]:
            self.assertAlmostEqual(stats[name], np.count_nonzero((layer & 127) == label)*.0025)
        self.assertFalse(layer[~self.targets].any())

    def test_pause_and_view_only(self):
        s = Scout(self.patrol)
        s.sample(HOME, 0.)
        s.sample(HOME, .2)
        s.reset_window()
        s.sample(HOME, .35)
        self.assertFalse(s.snapshot().any())
        s.sample(HOME, .65)
        before, stats = s.snapshot(), s.summary([])
        s.view_only((-4., 2.))
        self.assertEqual(stats, s.summary([]))
        np.testing.assert_array_equal(before, s.snapshot())
        c, r = self.grid.cell(-4., 2.)
        self.assertEqual(s.layer([])[r, c], 129)

    def test_blind_cell_and_cancelled_choice(self):
        # This cell behind the east supports is not covered by the safe
        # regular net with a 2.5 m disk; a closer custom viewpoint is needed.
        s = Scout(self.patrol)
        fires = [(5.75, -3.7, 2.5)]
        target = (5.375, -4.575)
        c, r = self.grid.cell(*target)
        snap = np.ones_like(s.snapshot())
        snap[s._index[r, c]] = False
        snap.setflags(write=False)
        route, retreat, reason = s.choose(HOME, fires, snap, fires)
        self.assertTrue(self.grid.path_clear(route, fires), reason)
        self.assertTrue(self.grid.path_clear(retreat, fires))
        self.assertEqual(route[-1], retreat[0])
        # Simulate discarding the first plan during a pause, before moving.
        again, _, _ = s.choose(HOME, fires, snap, fires)
        self.assertEqual(again, route)
        self.assertFalse(s.snapshot().any())
        for angle in np.linspace(0., math.tau, 16, endpoint=False):
            pos = (route[-1][0]+.07*math.cos(angle), route[-1][1]+.07*math.sin(angle))
            self.assertTrue(self.grid.valid(pos, fires))
            self.assertTrue(self.patrol.visible(pos, target), pos)
        snap = np.ones_like(snap)
        route, retreat, _ = s.choose(route[-1], fires, snap, fires)
        self.assertIsNone(route)
        self.assertTrue(self.grid.path_clear(retreat, fires))

    def test_gain_is_read_only_and_counts_one_cell(self):
        s = Scout(self.patrol)
        old = s.snapshot()
        self.assertFalse(s.has_gain(None))
        self.assertTrue(s.has_gain(HOME))
        one = np.ones_like(old)
        one[s._visible(HOME, .08)[0]] = False
        self.assertTrue(s.has_gain(HOME, one))
        self.assertFalse(s.snapshot().any())
        s.sample(HOME, 0.)
        s.sample(HOME, .3)
        self.assertFalse(s.has_gain(HOME))
        self.assertTrue(s.has_gain(HOME, old))

    def test_forecast_isolates_routes_and_predictions(self):
        s = Scout(self.patrol)
        start = (.45, 2.)
        s.sample(start, 0.)
        s.sample(start, .3)
        snap = s.snapshot()
        current = ((.8, 5., 1.2),)
        first, retreat, reason = s.choose(start, current, snap, current)
        self.assertTrue(first, reason)
        before = s._roads
        changed = current + ((*first[-1], .6),)
        route, retreat, reason = s.choose(start, changed, snap, changed)
        self.assertTrue(route, reason)
        self.assertIsNot(before, s._roads)
        self.assertNotEqual(route[-1], first[-1])
        self.assertTrue(self.grid.path_clear(route, changed))
        self.assertTrue(self.grid.path_clear(retreat, changed))
        self.assertTrue(s.has_gain(route[-1], snap))
        np.testing.assert_array_equal(s.snapshot(), snap)
        self.assertFalse(s._used)

    def test_occlusion(self):
        s = Scout(self.patrol)
        g = self.grid
        rows, cols = np.nonzero(self.targets)
        xs, ys = g.world(cols, rows)
        for i, pos in enumerate([HOME, (-5.8, 3.45), (3.85, .2), (.25, 2.3), g.world(354, 210)]):
            s.sample(pos, float(i))
            actual = (s.layer([])[rows, cols] & 128) != 0
            expected = np.zeros(len(rows), bool)
            for j in np.flatnonzero((xs-pos[0])**2 + (ys-pos[1])**2 <= self.patrol.radius**2+.001):
                target = g.world(int(cols[j]), int(rows[j]))
                expected[j] = self.patrol.visible(pos, target)
            np.testing.assert_array_equal(actual, expected, err_msg=str(pos))

    def test_blocked_and_forecast(self):
        s = Scout(self.patrol)
        closed = [(0., 9.9, 2.5)]
        route, retreat, reason = s.choose(HOME, closed, s.snapshot(), closed)
        self.assertIsNone(route)
        self.assertIsNone(retreat)
        fires = [(1.5, 8., .6)]
        forecast = [(1.5, 8., 2.5)]
        route, retreat, reason = s.choose(HOME, fires, s.snapshot(), forecast)
        self.assertIsNone(route, reason)
        self.assertTrue(self.grid.path_clear(retreat, fires))
        self.assertFalse(self.grid.path_clear(retreat, forecast))

    def replay(self, fires):
        start = perf_counter()
        s = Scout(self.patrol)
        init = perf_counter()-start
        pos, stamp = HOME, 0.
        planning, sampling, length = [], [], 0.
        def sample(p):
            nonlocal stamp
            t = perf_counter()
            s.sample(p, stamp)
            sampling.append(perf_counter()-t)
            stamp += .1
        for _ in range(5):
            sample(pos)
        stops = set()
        for _ in range(40):
            snap = s.snapshot()
            t = perf_counter()
            route, retreat, reason = s.choose(pos, fires, snap, fires)
            planning.append(perf_counter()-t)
            self.assertTrue(self.grid.path_clear(retreat, fires), reason)
            self.assertEqual(retreat[-1], EXIT)
            self.assertEqual(retreat[0], route[-1] if route else pos)
            if not route:
                break
            self.assertNotIn(route[-1], stops)
            stops.add(route[-1])
            self.assertEqual(route[0], pos)
            self.assertTrue(self.grid.path_clear(route, fires))
            for j, (a, b) in enumerate(zip(route, route[1:])):
                dist = math.dist(a, b)
                if not dist:
                    continue
                # Execute the routed bends, but stop 7 cm short at the waypoint.
                travel = max(0., dist - (.07 if j == len(route)-2 else 0.))
                length += travel
                n = max(1, math.ceil(travel/.1))
                for i in range(1, n+1):
                    pos = tuple(u+(v-u)*travel*i/(dist*n) for u, v in zip(a, b))
                    sample(pos)
            for _ in range(5):
                sample(pos)
            self.assertGreater(s.snapshot().sum(), snap.sum(), (pos, route[-1]))
        else:
            self.fail('Scout did not terminate')
        stats = s.summary(fires)
        print(f'\n{len(fires)} fire(s), {len(stops)} stops, {length:.1f} m, '
              f'{stats["coverage"]:.3f}% covered, {stats["unknown_area"]:.3f} m² unknown; '
              f'init {init*1000:.1f} ms, {len(sampling)} samples mean {np.mean(sampling)*1000:.2f} ms, '
              f'choose mean/max {np.mean(planning)*1000:.0f}/{max(planning)*1000:.0f} ms, '
              f'total {perf_counter()-start:.2f} s', flush=True)
        self.assertEqual(stats['coverage'], 100.)
        self.assertEqual(stats['unknown_area'], 0.)

    def test_single(self):
        self.replay([(0.8, 5., 1.2)])

    def test_multiple(self):
        self.replay([(-4., 2., 1.2), (5.75, -3.7, 1.2), (.9, -4.7, 1.2)])


if __name__ == '__main__':
    unittest.main(testRunner=unittest.TextTestRunner(stream=sys.stdout, verbosity=2))

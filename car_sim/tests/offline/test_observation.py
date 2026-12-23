#!/usr/bin/env python3
"""No ROS or serial I/O. Check discovery against the actual warehouse, not a mock."""
import math
import random
from pathlib import Path
import sys
import unittest

PKG=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(PKG/'scripts'))
from route_grid import RouteGrid
from patrol import Patrol
from observation import Observer, Trace
from drill_rules import choose_fires, settings


class ObservationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.grid = RouteGrid(PKG/'config/warehouse_map.pgm')
        cls.p = Patrol(cls.grid)

    def test_range_occlusion_and_single_detection(self):
        eye = Observer(self.p)
        distant = (-3.65, 3.78, 1.2)
        occluded = (-3., 2., 1.0)
        self.assertLess(math.hypot(*occluded[:2]), self.p.radius)
        self.assertFalse(self.p.visible((0,0), occluded[:2]))
        eye.place([distant, occluded])
        for i in range(40):
            self.assertFalse(eye.sample((0,0), i/10))
        self.assertTrue(eye.pending)
        self.assertEqual(eye.detected, [])
        # Stand west of the box, where just the nearer fire is visible.
        pos=(-3.4,-1.2)
        self.assertTrue(self.grid.valid(pos))
        self.assertFalse(eye.sample(pos, 4))
        self.assertFalse(eye.sample(pos, 4.1))
        self.assertFalse(eye.sample((0,0),4.2))
        for t in (4.3, 4.5, 5.2, 5.3, 5.4):
            self.assertFalse(eye.sample(pos,t))
        self.assertTrue(eye.sample(pos,5.55))
        self.assertEqual(eye.detected,[occluded]);self.assertTrue(eye.pending)
        self.assertFalse(eye.sample(pos,5.6))
        self.assertFalse(eye.sample((-3.4,1.),5.7))
        self.assertTrue(eye.sample((-3.4,1.),6.05))
        self.assertFalse(eye.pending)
        self.assertIn(distant, eye.detected)
        eye.reset();self.assertEqual(eye.detected,[])

    def test_fixed_stops_not_skipped(self):
        i = 0
        for pos in self.p.route:
            if i < len(self.p.points) and pos == self.p.points[i]:
                i += 1
        self.assertEqual(i,len(self.p.points));self.assertEqual(self.p.route[-1],(0.,0.))
        self.assertTrue(self.grid.path_clear(self.p.route))
        self.assertEqual(self.p.route,Patrol(self.grid).route)

    def test_random_fires_can_be_seen(self):
        for seed in range(12):
            fires=choose_fires(self.grid,(0,0),settings({'count':1+seed%3}),
                               rng=random.Random(seed),observable=self.p.observable)
            for fire in fires:
                self.assertTrue(self.p.observable(fire[:2]))

    def test_trace(self):
        t=Trace(); t.append((0,0));t.append((.001,.001));t.append((.22,.3))
        self.assertEqual(len(t.samples),2)
        t.append((9.,3.));self.assertEqual(list(t.samples),[(9.,3.)])
        for i in range(2000):t.append((i*.12,0))
        self.assertEqual(len(t.samples),1200)


if __name__ == '__main__':unittest.main(verbosity=2)

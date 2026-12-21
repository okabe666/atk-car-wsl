#!/usr/bin/env python3
"""Paired offline replays. Only the observer has access to the incident truth."""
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
from observation import Observer
from patrol import Patrol
from route_grid import RouteGrid
from scout import NO_VIEWPOINT, Scout


# First report pose, initially visible fire indices, world (not planner input).
CASES = {
    'field': ((.4392462461, 2.6356422024), {0, 1},
              [(3.57, 2.12, 1.2), (.18, 5.58, 1.2), (6.12, -1.07, 1.2)]),
    'single': ((.45, 2.), {0}, [(.8, 5., 1.2)]),
    'other': ((0., -1.5), {2}, [(-4., 2., 1.2), (5.75, -3.7, 1.2), (.9, -4.7, 1.2)]),
}


class Baseline(Scout):
    """7b5eb29 policy; share the unchanged sensor, stop net and safety checks."""
    def _prepare(self, forecast):
        if forecast != self._forecast:
            super()._prepare(forecast)
            self._weights = 1./np.sqrt(np.maximum(self._hits, 1))

    def _rank(self, pos, snapshot):
        weights = np.where(snapshot, 0., self._weights)
        ranked = []
        for point, view in self._views.items():
            dist = math.dist(pos, point)
            if point in self._used or dist < .18:
                continue
            gain = weights[view].sum()
            if gain:
                cost = 2.5 + dist + .4*max(0., math.dist(pos, EXIT)-math.dist(point, EXIT))
                ranked.append((-gain / cost**1.8, point))
        return sorted(ranked)

    def choose(self, pos, fires, snapshot, forecast):
        pos = tuple(pos)
        fires, forecast = tuple(map(tuple, fires)), tuple(map(tuple, forecast))
        escape = self._retreat(pos, fires)
        if not escape:
            return None, None, '当前退路已被阻断'
        if forecast != fires and not self.grid.path_clear(escape, forecast):
            return None, escape, '预计火势会截断退路，立即撤离'
        if snapshot.all():
            return None, escape, '仓内已全部确认'
        self._prepare(forecast)
        ranked = self._rank(pos, snapshot)
        if not ranked:
            self._fill_blind(pos, snapshot)
            ranked = self._rank(pos, snapshot)
        for _, point in ranked:
            route = self.grid.plan(pos, point, forecast)
            if not route:
                continue
            retreat = self.grid.plan(point, EXIT, forecast)
            if retreat:
                self._escape = retreat
                return route, retreat, '前往安全观测点补盲'
        return None, escape, NO_VIEWPOINT


def repeated_metres(track):
    """Count travel within 25 cm of track at least 1 m older, either direction."""
    xy = np.array(track)
    step = np.linalg.norm(np.diff(xy, axis=0), axis=1)
    mid = (xy[1:] + xy[:-1]) * .5
    along = step.cumsum() - .5*step
    total = 0.
    for i, p in enumerate(mid):
        older = mid[:along.searchsorted(along[i]-1.)]
        if np.any(np.sum((older-p)**2, axis=1) <= .25**2):
            total += step[i]
    return total


class RouteTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.grid = RouteGrid(PACKAGE / 'config/warehouse_map.pgm')
        cls.patrol = Patrol(cls.grid)

    def replay(self, policy, case, verbose=False):
        pos, initial, fires = CASES[case]
        observer = Observer(self.patrol)
        observer.place(fires)
        # Establish the initial report through the actual detector, before
        # creating Scout. No patrol history is credited to emergency coverage.
        for tick in range(4):
            observer.sample(pos, tick/10)
        self.assertEqual(observer.known, initial)
        s = policy(self.patrol)
        self.assertFalse(s.snapshot().any())
        track, planning, reveals = [pos], [], []
        length, stops, at99, at100 = 0., 0, None, None

        def sample(p, scouting=True):
            nonlocal tick, pos, length, at99, at100
            tick += 1
            if p != pos:
                track.append(p)
                length += math.dist(pos, p)
            pos = p
            observer.audit_position(p)
            changed = observer.sample(p, tick/10)
            if changed:
                reveals.append(round(length, 2))
            if scouting:
                s.sample(p, tick/10)
                snap = s.snapshot()
                if at99 is None and snap.mean() >= .99:
                    at99 = length
                if at100 is None and snap.all():
                    at100 = length
            return changed

        for _ in range(5):
            sample(pos)
        for _ in range(45):
            known, snap = tuple(observer.detected), s.snapshot()
            t = perf_counter()
            route, retreat, reason = s.choose(pos, known, snap, known)
            planning.append((perf_counter()-t)*1000)
            self.assertTrue(self.grid.path_clear(retreat, known), (pos, reason))
            self.assertEqual(retreat[-1], EXIT)
            self.assertEqual(retreat[0], route[-1] if route else pos)
            if route:
                self.assertEqual(route[0], pos)
                self.assertTrue(self.grid.path_clear(route, known))
                self.assertTrue(s.has_gain(route[-1], snap))
            else:
                self.assertTrue(snap.all(), (reason, np.count_nonzero(~snap)))
                self.assertFalse(observer.pending)
                scout_m = length
            if verbose:
                print(f'{length:5.1f}m {100*snap.mean():7.3f}% {len(known)} known',
                      tuple(round(v, 2) for v in pos), '->',
                      tuple(round(v, 2) for v in route[-1]) if route else 'EXIT',
                      f'{planning[-1]:.0f}ms')
            # 10 Hz, <=1 m/s, drive every bend. Interrupt the current leg on
            # the very frame of a new detection, just like plan_incident().
            path = route or retreat
            interrupted = False
            for j, (a, b) in enumerate(zip(path, path[1:])):
                dist = math.dist(a, b)
                if not dist:
                    continue
                travel = max(0., dist-(.07 if route and j == len(path)-2 else 0.))
                n = max(1, math.ceil(travel/.10))
                for i in range(1, n+1):
                    p = tuple(u+(v-u)*travel*i/(dist*n) for u, v in zip(a, b))
                    if sample(p, bool(route)):
                        interrupted = True
                        break
                if interrupted:
                    break
            if not route:
                self.assertLess(math.dist(pos, EXIT), 1e-8)
                break
            if not interrupted:
                stops += 1
                for _ in range(5):
                    if sample(pos):
                        break
                self.assertGreater(s.snapshot().sum(), snap.sum())
        else:
            self.fail('did not evacuate')
        self.assertFalse(observer.assessment()['actual_danger'])
        self.assertEqual(s.summary(observer.detected)['unknown_area'], 0.)
        self.assertEqual(len(observer.detected), len(fires))
        self.assertEqual(len(snap), 66831)
        repeat = repeated_metres(track)
        print(f'\n{case:6s} {"7b5eb29" if policy is Baseline else "V2":7s} '
              f'{len(fires)} detected (new @ {reveals} m), 100%, {stops} stops, '
              f'{length:.2f} m incl. EXIT ({length-scout_m:.2f}), repeat {repeat:.2f} m, '
              f'99->100% {at100-at99:.2f} m, choose mean/max '
              f'{np.mean(planning):.1f}/{max(planning):.1f} ms', flush=True)
        return length, stops, repeat, at100-at99

    def test_routes(self):
        for case in CASES:
            with self.subTest(case=case):
                baseline = self.replay(Baseline, case)
                result = self.replay(Scout, case)
                self.assertLess(result[0], baseline[0])
                self.assertLess(result[1], baseline[1])
                if case == 'field':
                    self.assertLess(result[2], baseline[2])
                    self.assertLess(result[3], baseline[3])


if __name__ == '__main__':
    unittest.main(verbosity=2)

#!/usr/bin/env python3
"""Read-only WSL checks. No node initialization, simulation or serial access."""
import math
import os
from pathlib import Path
import re
import sys
from time import perf_counter
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

import numpy as np

PACKAGE = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(PACKAGE / 'scripts'))
sys.path.extend(p for p in os.environ.get('PYTHONPATH', '').split(':') if p.startswith('/opt/ros/'))
from route_grid import RouteGrid
from auto_lap import AutoLap, PoseStamped, RosPath
from fire_sim import Controller
from rclpy.time import Time


HOME = (0.0, 0.0)
EXIT = (0.0, 14.5)


class RouteTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.grid = RouteGrid(PACKAGE / 'config/warehouse_map.pgm')

    def check_route(self, a, b, fires=()):
        start = perf_counter()
        path = self.grid.plan(a, b, fires)
        ms = (perf_counter() - start) * 1000
        self.assertTrue(path, (a, b, fires))
        self.assertEqual((path[0], path[-1]), (a, b))
        self.assertTrue(self.grid.path_clear(path, fires))
        self.assertTrue(self.grid.path_clear(path[::-1], fires))
        # Independent dense check in world coordinates, including off-centre endpoints.
        for p, q in zip(path, path[1:]):
            xy = np.linspace(p, q, 2 + math.ceil(math.dist(p, q) / 0.001))
            cols, rows = np.rint((xy + (14.3, 15.5)) / 0.05 - 0.5).astype(int).T
            self.assertTrue(self.grid.mask(fires)[rows, cols].all(), (p, q))
            for x, y, radius in fires:
                self.assertGreater(np.hypot(xy[:, 0]-x, xy[:, 1]-y).min(), radius + 0.45)
        print(f'{a} -> {b}, fires={fires}: {len(path)} points, {ms:.1f} ms')
        return path

    def test_exit(self):
        grid = self.grid
        self.assertEqual(grid.arr.dtype, np.uint8)
        self.assertEqual(grid.arr.shape, (624, 587))
        self.assertEqual(grid.walkable.dtype, np.bool_)
        self.assertEqual(grid.cell(*HOME), (286, 310))
        self.assertEqual(grid.cell(*EXIT), (286, 600))
        self.assertEqual(grid.cell(*grid.world(180, 113)), (180, 113))
        self.assertEqual(grid.walkable.sum(), 70840)
        self.assertFalse(grid.path_clear([HOME, EXIT]))
        for start in (HOME, (0.0, -2.6), (-5.8, -8.0)):
            self.check_route(start, EXIT)

    def test_board(self):
        # Compare every bit of the actual generated firmware table, not a new
        # table computed by the planner. The board sends north-first integer cm.
        source = PACKAGE.parent / 'atk_car_app/firmware/gen/ui_map.c'
        if not source.is_file():
            self.skipTest('Board bitmap is only distributed with the full firmware source')
        table = source.read_text().split('ui_map_selectable', 1)[1].split('};', 1)[0]
        data = [int(s, 16) for s in re.findall(r'0x([0-9a-fA-F]{2})', table)]
        bits = np.unpackbits(np.array(data, dtype=np.uint8).reshape(160, 19), axis=1)[:, :150]
        self.assertEqual(bits.sum(), 4682)
        boundary = []
        for row, col in np.ndindex(bits.shape):
            x = (-1430 + ((2*col+1)*2935+150)//300) / 100
            y = (-1550 + ((319-2*row)*3120+160)//320) / 100
            self.assertEqual(self.grid.valid((x, y)), bool(bits[row, col]), (row, col))
            if bits[row, col]:
                c, r = self.grid.cell(x, y)
                if not self.grid.walkable[r-1:r+2, c-1:c+2].all():
                    boundary.append((x, y))
        for point in (boundary[0], boundary[len(boundary)//2], boundary[-1]):
            self.check_route(HOME, point)
        print(f'Board: {bits.size} checked, {bits.sum()} selectable, zero mismatches')

    def test_no_snapping(self):
        for p in ((0.0, 10.0), (7.0, 0.0), (-30.0, 0.0), (math.nan, 1.0)):
            self.assertFalse(self.grid.valid(p))
            self.assertIsNone(self.grid.plan(HOME, p))
            self.assertIsNone(self.grid.plan(p, EXIT))
        self.assertFalse(self.grid.path_clear([]))
        self.check_route((0.012, -0.033), (0.017, -0.032))

    def test_supercover(self):
        g = self.grid
        a, b = g.world(178, 113), g.world(179, 114)
        self.assertFalse(g.walkable[113, 179])
        # The diagonal touches the blocked neighbour only at its corner.
        self.assertFalse(g.path_clear([a, b]))
        self.assertFalse(g.path_clear([b, a]))
        self.assertEqual(len(self.check_route(a, b)), 3)
        # Move the endpoint slightly: a narrow sliver of the blocked cell
        # is crossed, even though the endpoint indices have not changed.
        self.assertFalse(g.path_clear([a, (b[0]+0.0001, b[1])]))
        self.assertTrue(g.path_clear([a, (b[0]-0.0001, b[1])]))

    def test_fire(self):
        g = self.grid
        a, b = (-3.0, -3.0), (2.0, -3.0)
        self.assertEqual(g.plan(a, b), [a, b])
        fires = [(0, -3, 0.35), (-2, -5, 0.3)]
        self.assertFalse(g.valid((0.7, -3), fires))  # outside danger, inside car margin
        self.assertIsNone(g.plan(a, (0.7, -3), fires))
        self.assertFalse(g.path_clear([a, b], fires))
        self.check_route(a, b, fires)
        soft = [(0, -4, 0.35)]
        self.assertTrue(g.path_clear([a, b], soft))
        self.assertGreater(len(self.check_route(a, b, soft)), 2)
        self.check_route((0, -2.6), EXIT, [(0, 1, 0.5)])
        sealed = [(0, 11, 0.35)]
        start = perf_counter()
        self.assertIsNone(g.plan(HOME, EXIT, sealed))
        print(f'Exit sealed: no route, {(perf_counter()-start)*1000:.1f} ms')
        self.assertTrue(g.valid((0.7, -3)))  # no stale fires after changing layers


class HandoffTests(unittest.TestCase):
    def test_no_cutting_a_blocked_connector(self):
        c = SimpleNamespace(live=True, locked=False, grid=Mock(), fires=[], pose=(.08,0,0),
                            drive=Mock(), navigate=Mock(), goal=EXIT, retries=0, replans=0,
                            say=Mock(), stop=Mock(), transition=Mock(), notice='blocked')
        c.grid.path_clear.return_value = False
        for _ in range(3):
            Controller.handoff(c, [HOME,(0.,1.),EXIT])
        c.drive.assert_not_called()
        self.assertEqual(c.navigate.call_count, 2)
        c.stop.assert_called_once()

    def test_stop_flood_and_emergency_upgrade(self):
        c = SimpleNamespace(state='escaping', mode='auto', route=[HOME,EXIT], goal=EXIT,
                            zero_token=None, pending=None, job=None, locked=False,
                            on_ready=False, grow_at=None, count_at=None, send=Mock(),
                            control=Mock(), pub_path=Mock(), say=Mock())
        c.control.side_effect = lambda m:setattr(c,'mode',m)
        c.clear_route = lambda:Controller.clear_route(c)
        c.transition = lambda state,text:Controller.transition(c,state,text)
        for _ in range(717):
            Controller.stop(c)
        self.assertEqual(c.send.call_count, 2)
        self.assertEqual(c.pub_path.publish.call_count, 1)
        Controller.stop(c, emergency=True)
        self.assertTrue(c.locked)
        self.assertEqual(c.control.call_count, 2)
        c.pending = ('new command',)
        Controller.stop(c)
        self.assertIsNone(c.pending)

    def test_oscillating_does_not_reset_watchdog(self):
        c = SimpleNamespace(state='escaping', track=False, job=None, route=[HOME,(0.,5.)],
                            goal=(0.,5.), fires=[], turn_progress=0., velocity=(0.,0.),
                            progress_at=0., progress_point=(0.,0.,0.), best_remaining=5.,
                            retries=0, replans=0, navigate=Mock(), say=Mock())
        for t in range(1,9):
            c.pose = (.09*(-1)**t,0.,0.)
            Controller.watch_motion(c, t)
            if c.navigate.called:
                break
        c.navigate.assert_called_once_with(c.goal)


class FollowerTests(unittest.TestCase):
    def setUp(self):
        # Use real message types and callbacks, with no rclpy.init or ROS node.
        self.car = SimpleNamespace(warehouse=True, x=0.0, y=0.0, yaw=0.0,
                                   pub=Mock(), pub_finished=Mock(), get_logger=Mock(),
                                   rt_scale=1.0, v_target=0.42, max_w=1.2, lookahead=0.55,
                                   have_odom=True, last_odom=Time(), odom_timeout=0.6,
                                   get_clock=lambda: SimpleNamespace(now=Time))
        self.car.warehouse_tick = lambda cmd: AutoLap.warehouse_tick(self.car, cmd)

    def send(self, *points):
        path = RosPath()
        for x, y in points:
            pose = PoseStamped()
            pose.pose.position.x, pose.pose.position.y = float(x), float(y)
            path.poses.append(pose)
        AutoLap.on_warehouse_path(self.car, path)

    def tick(self):
        AutoLap.tick(self.car)
        cmd = self.car.pub.publish.call_args.args[0]
        return cmd.linear.x, cmd.angular.z

    def test_sequence_and_braking(self):
        c = self.car
        self.send(HOME, (2, 0), (2, 1), (0, 0.01))
        self.assertFalse(c.pub_finished.publish.call_args.args[0].data)
        cruise, _ = self.tick()
        self.assertGreater(cruise, 0)
        c.x = 1.9  # nearest point is now the first corner, not the start
        slow, turn = self.tick()
        self.assertTrue(0 < slow < cruise)
        self.assertEqual((turn, c.prev_idx), (0, 1))
        c.x = 2.0
        speed, turn = self.tick()
        self.assertEqual(speed, 0)
        self.assertGreater(turn, 0)
        c.yaw = math.pi / 2
        self.assertGreater(self.tick()[0], 0)
        c.y = 1.0
        self.tick()
        self.assertEqual(c.prev_idx, 3)
        c.x, c.y = 0.0, 0.01
        self.assertEqual(self.tick(), (0, 0))
        self.assertEqual(self.tick(), (0, 0))
        self.assertEqual([call.args[0].data for call in c.pub_finished.publish.call_args_list],
                         [False, True])

    def test_east_rack_coasting(self):
        # First point at detection, then the car coasted 8.4 cm while braking.
        start = (3.8054718352, -6.9064954907)
        actual = (3.8552628697, -6.8385304126)
        fires = [(3.73, -3.17, 1.2)]
        grid = RouteGrid(PACKAGE / 'config/warehouse_map.pgm')
        route = grid.plan(start, EXIT, fires)
        ctl = SimpleNamespace(live=True, locked=False, grid=grid, fires=fires,
                              pose=(*actual, 1.1757), drive=Mock(), get_logger=Mock())
        Controller.handoff(ctl, route)
        ctl.drive.assert_called_once_with([actual, *route[1:]])
        c = self.car
        c.x, c.y, c.yaw = ctl.pose
        msg = RosPath()
        msg.header.frame_id = 'map'
        for x, y in route:
            m = PoseStamped()
            m.pose.position.x, m.pose.position.y = x, y
            msg.poses.append(m)
        AutoLap.on_warehouse_path(c, msg)
        speed, turn = self.tick()
        self.assertEqual(c.prev_idx, 1)  # never turn back to the old origin
        self.assertEqual(speed, 0)
        self.assertGreater(turn, 0)  # toward the bend, not back toward the old pose
        # Feed the actual handoff result to the follower. The steering law
        # projects onto this segment, not the uncorrected planner segment.
        checked = ctl.drive.call_args.args[0]
        msg.poses[0].pose.position.x, msg.poses[0].pose.position.y = checked[0]
        AutoLap.on_warehouse_path(c, msg)
        c.yaw = math.atan2(checked[1][1]-c.y, checked[1][0]-c.x)
        self.assertGreater(self.tick()[0], 0)

    def test_cancel_and_new_route(self):
        self.send(HOME, (2, 0))
        self.assertGreater(self.tick()[0], 0)
        self.send()
        cmd = self.car.pub.publish.call_args.args[0]
        self.assertEqual((cmd.linear.x, cmd.angular.z), (0, 0))
        self.assertFalse(self.car.path or self.car.have_path)
        self.assertEqual(self.tick(), (0, 0))
        self.send(HOME, (-1, 0))
        speed, turn = self.tick()
        self.assertEqual(speed, 0)
        self.assertNotEqual(turn, 0)
        self.car.have_odom = False
        self.assertEqual(self.tick(), (0, 0))


if __name__ == '__main__':
    unittest.main(testRunner=unittest.TextTestRunner(stream=sys.stdout, verbosity=2))

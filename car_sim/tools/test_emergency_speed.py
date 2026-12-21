#!/usr/bin/env python3
"""Offline ROS message replay. No node initialization, Gazebo or serial I/O."""
from collections import deque
import math
import os
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch
import xml.etree.ElementTree as ET

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / 'scripts'))
sys.path.extend(p for p in os.environ.get('PYTHONPATH', '').split(':') if p.startswith('/opt/ros/'))
from auto_lap import AutoLap, Float32, PoseStamped, RosPath, Twist
from cmd_mux import CmdMux
from rclpy.time import Time
from route_grid import RouteGrid


class SpeedTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.grid = RouteGrid(PACKAGE / 'config/warehouse_map.pgm')
        drive = ET.parse(PACKAGE / 'urdf/car.urdf').find('.//plugin[max_linear_velocity]')
        cls.drive_max = float(drive.findtext('max_linear_velocity'))
        cls.accel = float(drive.findtext('max_linear_acceleration'))

    def setUp(self):
        self.car = c = SimpleNamespace(
            warehouse=True, grid=self.grid, pub=Mock(), pub_finished=Mock(), get_logger=Mock(),
            have_odom=True, last_odom=Time(), odom_timeout=.6, get_clock=lambda: SimpleNamespace(now=Time),
            rt_scale=1., v_target=.42, max_w=1.2, lookahead=.55)
        c.warehouse_tick = lambda cmd: AutoLap.warehouse_tick(c, cmd)
        self.route((-4., -3.), (1., -3.))

    def route(self, *points):
        self.assertTrue(self.grid.path_clear(points))
        c = self.car
        c.x, c.y = points[0]
        c.yaw = math.atan2(points[1][1] - c.y, points[1][0] - c.x)
        msg = RosPath()
        msg.header.frame_id = 'map'
        for x, y in points:
            pose = PoseStamped()
            pose.pose.position.x, pose.pose.position.y = float(x), float(y)
            msg.poses.append(pose)
        AutoLap.on_warehouse_path(c, msg)
        self.assertEqual(c.prev_idx, 1)

    def speed(self, pace=None):
        if pace is not None:
            AutoLap.on_pace(self.car, Float32(data=float(pace)))
        AutoLap.tick(self.car)
        return self.car.pub.publish.call_args.args[0].linear.x

    def test_pace_is_absolute_and_expires(self):
        c = self.car
        c.rt_scale = .5
        self.assertAlmostEqual(self.speed(), .21)
        self.assertAlmostEqual(self.speed(1.1), 1.1)
        self.assertAlmostEqual(self.speed(1.3), 1.3)
        self.assertEqual(self.speed(2.), 1.3)
        self.assertAlmostEqual(self.speed(.45), .45)
        self.assertEqual(c.rt_scale, .5)
        for invalid in (0., -1., math.nan, math.inf):
            self.speed(1.3)
            self.assertAlmostEqual(self.speed(invalid), .21)
        with patch('auto_lap.time.monotonic', side_effect=[10., 10., 10.6]):
            self.assertAlmostEqual(self.speed(1.3), 1.3)
            self.assertAlmostEqual(self.speed(), .21)
        c.rt_scale = 2.
        self.assertEqual(self.speed(0.), .8)
        c.grid = None
        self.assertEqual(self.speed(1.3), .8)
        self.assertAlmostEqual(self.speed(.45), .45)
        c.rt_scale = 0.
        self.assertEqual(self.speed(1.3), 0.)

    def test_aisle_preview(self):
        self.route((0., -3.), (0., 3.))
        self.assertAlmostEqual(self.speed(1.3), 1.3)
        self.car.y = 0.  # still wide; rack entrance ahead
        approaching = self.speed()
        self.car.y = 1.
        inside = self.speed()
        self.assertTrue(inside < approaching < 1.3)
        self.assertLessEqual(inside, .8)
        self.assertAlmostEqual(self.speed(.45), .45)
        self.route((3.8, -6.), (3.8, 0.))
        self.assertLessEqual(self.speed(1.3), .8)

    def test_corner_and_steering_interlock(self):
        c = self.car
        c.x = 0.
        straight = self.speed(1.3)
        self.route((-4., -3.), (1., -3.), (1., 0.))
        c.x = 0.
        self.assertLess(self.speed(1.3), straight)
        self.assertEqual(c.pub.publish.call_args.args[0].angular.z, 0.)
        c.x = 1.
        self.assertEqual(self.speed(), 0.)
        self.assertGreater(c.pub.publish.call_args.args[0].angular.z, 0.)
        c.yaw = math.pi / 2 - .12
        self.assertEqual(self.speed(), 0.)
        c.yaw = math.pi / 2
        self.assertGreater(self.speed(), 0.)
        c.last_odom = Time()
        c.get_clock = lambda: SimpleNamespace(now=lambda: Time(seconds=1))
        self.assertEqual(self.speed(), 0.)

    def test_delayed_physical_braking(self):
        self.assertEqual((self.drive_max, self.accel), (1.3, 1.))
        for corner in (False, True):
            self.route((-4., -3.), (1., -3.), *([(1., 0.)] if corner else []))
            c = self.car
            dt = 1 / 30
            pending = deque([0.] * 4)  # 133 ms transport delay
            velocity = peak = 0.
            for _ in range(360):
                pending.append(self.speed(1.3))
                delta = pending.popleft() - velocity
                velocity += max(-self.accel * dt, min(self.accel * dt, delta))
                peak = max(peak, velocity)
                c.x += velocity * dt
                self.assertLessEqual(c.x, 1.)
                if (c.finished or c.prev_idx == 2) and velocity == 0. and not any(pending):
                    break
            else:
                self.fail('failed to settle before the waypoint')
            self.assertAlmostEqual(peak, self.drive_max)
            self.assertLessEqual(1. - c.x, .035 if corner else .07)
            self.assertEqual(c.finished, not corner)

    def test_non_emergency_limits(self):
        c = self.car
        c.warehouse = False
        c.rt_scale = 2.
        c.nearest_index = lambda: (0, 0.)
        c.lookahead_point = lambda idx: c.path[1]
        c.elapsed = 0.
        c.rate = 30.
        for c.closed in (True, False):
            self.assertEqual(self.speed(1.3), .8)
        mux = SimpleNamespace(mode='imu', imu_cmd=Twist(), imu_time=Time(),
                              fresh=lambda stamp: True, pub=Mock(), counter=0)
        for value in (-1., .25, 1.):
            mux.imu_cmd.linear.x = value
            mux.imu_cmd.angular.z = .72
            CmdMux.tick(mux)
            cmd = mux.pub.publish.call_args.args[0]
            self.assertEqual(cmd.linear.x, max(-.8, min(.8, value)))
            self.assertEqual(cmd.angular.z, .72)
            self.assertEqual(mux.imu_cmd.linear.x, value)


if __name__ == '__main__':
    unittest.main(verbosity=2)

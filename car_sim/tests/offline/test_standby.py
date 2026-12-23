#!/usr/bin/env python3
"""Offline session tests. Never start ROS, launch Gazebo or open a real port."""
import json
import os
from pathlib import Path
import runpy
import subprocess
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch

if os.environ.get('ROS_DOMAIN_ID') != '112' or 'CAR_WS' in os.environ:
    raise SystemExit('Set ROS_DOMAIN_ID=112 and unset CAR_WS before running offline tests.')

ROOT = Path(__file__).resolve().parents[3]
car = runpy.run_path(str(ROOT / 'wsl_scripts/car.py'))
supervisor = runpy.run_path(str(ROOT / 'wsl_scripts/supervisor.py'))
settings = runpy.run_path(str(ROOT / 'car_sim/scripts/drill_rules.py'))['settings']


class StandbyTest(unittest.TestCase):
    def setUp(self):
        self.frames = []
        self.session = supervisor['Session']('COM12', '38945f3d1bd97fd0', self.frames.append, settings)

    def handshake(self):
        self.session.receive('@READY DRILL2 SCOUT', 3.)
        self.session.receive('@MAP '+self.session.version, 3.1)

    def select(self, scene='fire', t=4., **kwargs):
        s = self.session
        s.command(dict(action='launch', value=scene, epoch=s.epoch, config=kwargs), t)

    def test_heartbeat_and_real_handshake(self):
        s = self.session
        for t in (0., .71, 1.42, 2.13):
            s.tick(t)
        self.assertEqual(self.frames.count(supervisor['PARK']), 4)
        for line in ('#HELLO', '#MAP?', '#SCOUT 1 off 0', '#FIRE 0', '#GOAL CLEAR', '#PATH 0'):
            self.assertIn(line, self.frames)
        for line in ('@CMD scene fire', '@CMD start', '@UI 99 OK scene race', '@READY DRILL1', '@MAP '+s.version):
            s.receive(line, 2.3)
        self.assertEqual(s.phase, 'standby')
        self.assertFalse(s.status(2.4)['proxy'])
        s.receive('@READY DRILL2', 2.5)
        s.receive('@MAP mismatch', 2.6)
        self.select(t=2.7)
        self.assertFalse(s.pending)
        self.assertFalse(any(f.startswith('#UI ') for f in self.frames))
        self.handshake()
        self.assertTrue(s.status(3.2)['proxy'])
        s.receive('@READY DRILL2', 10.)
        self.assertFalse(s.status(10.)['proxy'])
        self.assertEqual(s.status(10.)['map'], 'unknown')

    def test_matching_ack_and_controller_handoff(self):
        s = self.session
        self.handshake()
        self.select(strategy='timed', budget=31)
        self.assertEqual(self.frames, [f'#UI {s.seq} scene fire'])
        self.select('race')
        self.assertEqual(s.scene, 'fire')
        s.receive(f'@UI {s.seq+1} OK scene fire', 4.2)
        self.assertEqual(s.phase, 'confirming')
        s.receive(f'@UI {s.seq} OK scene fire', 4.3)
        self.assertTrue(s.pending)
        self.assertEqual(s.config['strategy'], 'timed')
        self.assertEqual(s.config['budget'], 31)
        s.pending = False
        s.controller(dict(scene='oval', sim=True), 5.)
        self.assertEqual(s.phase, 'starting')
        s.controller(dict(scene='warehouse', sim=False), 5.1)
        s.tick(5.3)
        self.assertEqual(len(self.frames), 1)  # Controller owns the heartbeat now.
        s.controller(dict(scene='fire', sim=True), 6.)
        self.assertEqual(s.phase, 'running')
        s.tick(13.)
        self.assertEqual(s.phase, 'stopping')

    def test_bad_and_late_ack_stop_or_lock(self):
        s = self.session
        self.handshake()
        self.select()
        s.receive(f'@UI {s.seq} OK scene oval', 4.2)
        self.assertEqual(s.phase, 'standby')
        self.select()
        s.receive(f'@UI {s.seq} OK scene fire', 7.)
        self.assertEqual(s.phase, 'standby')
        self.select()
        s.tick(7.)
        self.assertEqual(s.phase, 'standby')
        self.select()
        s.receive('@CMD emergency', 4.1)
        s.receive(f'@UI {s.seq} OK scene fire', 4.2)
        self.assertEqual(s.phase, 'stopping')
        s.idle()
        self.select()
        self.assertTrue(s.locked)
        self.assertFalse(s.pending)
        s.command(dict(action='unlock', epoch=s.epoch), 4.4)
        self.assertFalse(s.locked)
        self.assertEqual(s.phase, 'standby')
        self.select()
        s.receive('@CMD mode stop', 4.5)
        self.assertEqual(s.phase, 'stopping')

    def test_pc_repeated_launch_exit_and_expiry(self):
        s = self.session = supervisor['Session']('NONE', 'test', self.frames.append, settings)
        self.select(strategy='invalid')
        self.select(count=0)
        self.assertEqual(s.phase, 'standby')
        for scene in supervisor['SCENES']:
            epoch = s.epoch
            self.select(scene)
            self.select('race')
            self.assertEqual(s.scene, scene)
            self.assertTrue(s.pending)
            s.tick(4.1)
            s.command(dict(action='standby', epoch=epoch), 4.2)
            self.assertFalse(s.pending)
            self.assertEqual(s.phase, 'stopping')
            s.idle()
            s.command(dict(action='launch', value='fire', epoch=epoch), 4.3)
            self.assertFalse(s.pending)
        self.select('warehouse')
        s.tick(70.)
        self.assertEqual(s.phase, 'stopping')
        self.assertEqual(self.frames, [])

    def test_switch_file_and_old_requests(self):
        s = self.session
        read_switch = supervisor['read_switch']
        with TemporaryDirectory() as tmp:
            request = Path(tmp) / 'scene.request'
            with patch.dict(read_switch.__globals__, SWITCH=request):
                fire = json.dumps(dict(scene='fire', config=dict(strategy='direct')))
                request.write_text(fire)
                read_switch(s)
                self.assertFalse(request.exists())
                self.assertFalse(s.pending)
                s.phase = 'running'
                request.write_text(fire)
                read_switch(s)
                self.assertEqual(s.restart[1]['strategy'], 'direct')
                s.brake(False)
                self.assertIsNone(s.restart)
                s.idle()
                s.phase = 'running'
                request.write_text('{invalid')
                read_switch(s)
                self.assertEqual(s.phase, 'stopping')
                self.assertFalse(request.exists())

    def test_launch_parameters_without_processes(self):
        with patch.dict(os.environ, CAR_WS='/dummy workspace', ATK_SERIAL_PORT='COM12'), \
                patch.object(subprocess, 'Popen') as start:
            supervisor['launch']('fire', settings(dict(strategy='timed', budget=50)))
            args = start.call_args.args[0]
            self.assertIn('external_serial:=true', args)
            self.assertIn('external_console:=true', args)
            self.assertIn('use_serial:=true', args)
            self.assertIn('scene:=fire', args)
            self.assertTrue(start.call_args.kwargs['start_new_session'])
            cfg = json.loads(start.call_args.kwargs['env']['ATK_FIRE_CONFIG'])
            self.assertEqual((cfg['strategy'], cfg['budget']), ('timed', 50))
            os.environ['ATK_SERIAL_PORT'] = 'NONE'
            supervisor['launch']('oval', {})
            self.assertIn('use_serial:=false', start.call_args.args[0])

    def test_windows_cli_and_selection(self):
        choose = car['select_port']
        other = SimpleNamespace(device='COM12', vid=1, pid=2)
        ch = lambda port: SimpleNamespace(device=port, vid=0x1a86, pid=0x7523)
        self.assertEqual(choose([other], optional=True), 'NONE')
        self.assertEqual(choose([other, ch('COM2')]), 'COM2')
        self.assertEqual(choose([ch('COM12'), ch('COM2')]), 'COM12')
        self.assertEqual(choose([ch('COM12'), ch('COM2')], 'com2'), 'COM2')
        with self.assertRaises(SystemExit):
            choose([other], 'COM12')
        with self.assertRaises(SystemExit):
            choose([ch('COM2'), ch('COM3')], optional=True)
        with patch.object(sys, 'argv', ['car.py', 'console', '--pc']), \
                patch.dict(car['main'].__globals__, run=unittest.mock.Mock()):
            car['main']()
            car['main'].__globals__['run'].assert_called_once_with('console', True)


if __name__ == '__main__':
    unittest.main(verbosity=2)

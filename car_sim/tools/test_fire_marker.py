#!/usr/bin/env python3
"""Run with python3 -I. --gazebo starts only a private headless test world."""
import importlib.util
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import unittest
from unittest.mock import patch
import uuid
import xml.etree.ElementTree as ET


path = Path(__file__).resolve().parents[1] / 'scripts' / 'fire_marker.py'
spec = importlib.util.spec_from_file_location('fire_marker', path)
fm = importlib.util.module_from_spec(spec)
sys.dont_write_bytecode = True
spec.loader.exec_module(fm)

WORLD = """<sdf version='1.11'><world name='default'>
<plugin filename='gz-sim-physics-system' name='gz::sim::systems::Physics'/>
<plugin filename='gz-sim-user-commands-system' name='gz::sim::systems::UserCommands'/>
<plugin filename='gz-sim-scene-broadcaster-system' name='gz::sim::systems::SceneBroadcaster'/>
<model name='fire'><static>true</static><link name='untouched'/></model>
</world></sdf>"""


class MarkerTest(unittest.TestCase):
    def test_geometry(self):
        for radius in (.25, 1.2, 3.6):
            model = ET.fromstring(fm._sdf('test', radius)).find('model')
            self.assertEqual(model.findtext('static'), 'true')
            self.assertIsNone(model.find('.//collision'))
            visuals = model.findall('link/visual')
            poses = {v.get('name'): list(map(float, v.findtext('pose').split())) for v in visuals}
            self.assertEqual(len(visuals), len(poses))
            self.assertGreater(len(model.findall('.//cone')), 4)
            self.assertTrue(all(v.find('material/emissive') is not None for v in visuals))
            for i in range(32):
                x, y, z = poses[f'ring_{i}'][:3]
                self.assertAlmostEqual(math.hypot(x, y), radius)
                self.assertGreater(z + fm._BASE - .007, .07)
            self.assertGreater(poses['outline'][2] + fm._BASE - .84, 6.53)
            self.assertGreater(poses['top_bar'][2], poses['warning'][2] + .02)
            self.assertGreater(poses['top_bar'][1], poses['top_dot'][1])

    def test_validation(self):
        markers = fm.FireMarkers()
        with patch.object(fm, '_gz', side_effect=AssertionError('unexpected Gazebo access')):
            markers.clear()
            for bad in [None, [(1, 2)], [(0, 0, 1)] * 4, [(0, 0, -1)],
                        [(0, 0, 0)], [(math.nan, 1, 1)], [(1, 2, math.inf)]]:
                with self.assertRaises(RuntimeError):
                    markers.replace(bad)

    @unittest.skipUnless('--gazebo' in sys.argv, 'pass --gazebo for a private server')
    def test_gazebo(self):
        with tempfile.TemporaryDirectory() as tmp, patch.dict(os.environ, {
                'GZ_PARTITION': 'marker_test_' + uuid.uuid4().hex, 'GZ_IP': '127.0.0.1',
                'HOME': tmp, 'GZ_SIM_RESOURCE_PATH': tmp, 'SDF_PATH': tmp}):
            sdf = Path(tmp, 'test.sdf')
            sdf.write_text(fm._sdf('sample', 1.4))
            checked = subprocess.run([fm._GZ, 'sdf', '-k', str(sdf)], capture_output=True,
                                     text=True, timeout=10, check=True)
            self.assertIn('Valid.', checked.stdout + checked.stderr)
            world = Path(tmp, 'minimal.sdf')
            world.write_text(WORLD)
            server = subprocess.Popen([fm._GZ, 'sim', '-s', '-r', '--iterations', '90000', str(world)],
                                      start_new_session=True)
            try:
                for _ in range(4):
                    self.assertIsNone(server.poll())
                    try:
                        if 'fire' in fm._poses({'fire'}):
                            break
                    except RuntimeError:
                        time.sleep(.1)
                else:
                    self.fail('private server not ready')
                self.exercise_scene()
            finally:
                if server.poll() is None:
                    os.killpg(server.pid, signal.SIGINT)
                    try:
                        server.wait(timeout=6)
                    except subprocess.TimeoutExpired:
                        os.killpg(server.pid, signal.SIGKILL)
                        server.wait()

    def exercise_scene(self):
        def scene():
            return fm._gz('service', '-s', '/world/default/scene/info', '--reqtype',
                          'gz.msgs.Empty', '--reptype', 'gz.msgs.Scene', '--timeout', '2500', '--req', '')

        a, b = fm.FireMarkers(), fm.FireMarkers()
        first = [(0, 0, .6), (-2.45, 1.35, 1.1), (1.28, -3.2, 2.1)]
        a.replace(first)
        old = set(a._active)
        snapshot = scene()
        self.assertEqual(snapshot.count('name: "fire_marker_'), 3)
        for label in ('ring_31', 'flame_7', 'warning', 'top_bar', 'top_dot', 'side_dot_3'):
            self.assertEqual(snapshot.count(f'name: "{label}"'), 3)
        self.assertEqual(snapshot.count('type: CONE'), 24)
        a.replace(first[::-1])
        self.assertEqual(set(a._active), old)
        changed = [first[0], (-2.45, 1.35, 1.8)]
        a.replace(changed)
        self.assertEqual(len(old.intersection(a._active)), 1)
        self.assertEqual(scene().count('name: "fire_marker_'), 2)
        b.replace([(1, -1, .7)])
        before = dict(a._active)
        # A lost acknowledgement after creation must not leak the new model.
        create = a._create

        def lost_ack(markers):
            create(markers)
            raise RuntimeError('lost acknowledgement')

        with patch.object(a, '_create', lost_ack), self.assertRaisesRegex(RuntimeError, '^lost acknowledgement$'):
            a.replace([(1, 1, .8)])
        self.assertEqual(a._active, before)
        self.assertEqual(scene().count('name: "fire_marker_'), 3)
        # scene/info alone would miss this external displacement of a static model.
        name = next(iter(before))
        fm._command('set_pose', 'Pose', f'name: "{name}" position {{ z: -1 }} orientation {{ w: 1 }}')
        with self.assertRaisesRegex(RuntimeError, 'expected'):
            a.replace(changed)
        fm._verify(before)
        a.clear()
        a.clear()
        self.assertEqual(scene().count('name: "fire_marker_'), 1)
        fm._verify(b._active)
        b.replace([])
        final = scene()
        self.assertNotIn('fire_marker_', final)
        self.assertIn('name: "fire"', final)


if __name__ == '__main__':
    unittest.main(argv=[arg for arg in sys.argv if arg != '--gazebo'], verbosity=2)

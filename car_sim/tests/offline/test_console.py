#!/usr/bin/env python3
"""Offline UI checks. No ROS import, executor, published messages or visible windows."""
import base64
import json
import os
from pathlib import Path
import runpy
import tkinter as tk
import tkinter.font
import unittest
from unittest.mock import patch
import zlib

if os.environ.get('ROS_DOMAIN_ID') != '112' or 'CAR_WS' in os.environ:
    raise SystemExit('Set ROS_DOMAIN_ID=112 and unset CAR_WS before running offline tests.')

ui = runpy.run_path(str(Path(__file__).resolve().parents[2] / 'scripts/warehouse_ui.py'))


class HiddenPanel(tk.Frame):
    def title(self, name):
        self.caption = name

    def geometry(self, spec):
        self.spec = spec

    def minsize(self, *args):
        pass


class ConsoleTest(unittest.TestCase):
    def setUp(self):
        self.root = tk.Tk()
        self.root.withdraw()
        self.addCleanup(self.root.destroy)
        self.errors = []
        self.root.report_callback_exception = lambda *exc: self.errors.append(exc)
        self.out = []
        self.panel = HiddenPanel(self.root)
        self.app = ui['Console'](self.panel, self.out.append)
        self.map = self.app.map
        self.resize(583, 954)
        self.assertEqual(self.out, [])
        self.assertIsNone(self.app.layout_job)
        self.status()

    def tearDown(self):
        self.assertFalse(self.errors, self.errors)

    def layout(self, parent):
        # Withdrawn X11 windows do not receive normal ConfigureNotify for descendants.
        children = parent.winfo_children()
        if parent.pack_slaves():
            last = parent.pack_slaves()[-1]
            last.pack_configure(expand=last.pack_info()['expand'])
        if parent.grid_slaves():
            parent.grid_slaves()[0].grid_configure(sticky='nsew')
        for child in parent.place_slaves():
            child.place_configure(relwidth=child.place_info()['relwidth'])
        self.root.update_idletasks()
        for child in children:
            if child.winfo_children():
                self.layout(child)

    def resize(self, w, h):
        self.panel.place(x=0, y=0, width=w, height=h)
        self.root.update_idletasks()
        event = tk.Event()
        event.widget, event.width, event.height = self.panel, w, h
        self.app.resize(event)
        self.layout(self.panel)
        self.map.render()

    def status(self, **kwargs):
        s = dict(ui['EMPTY'], scene='warehouse', state='idle', source='pc', sim=True,
                 map='match', port='COM12', proxy=True, board=True, pose=[0, 0, 0], speed=1, view='third')
        self.app.hold.clear()
        self.app.receive({**s, **kwargs})
        self.root.update_idletasks()

    def patrol(self, **kwargs):
        config = json.loads((ui['config_dir']() / 'patrol.json').read_text(encoding='utf-8'))
        points = [p[1:] for p in config['checkpoints']]
        status = dict(scene='fire', state='patrol', patrol=True, patrol_points=points,
                      patrol_labels=[p[0] for p in config['checkpoints']], patrol_route=points,
                      patrol_index=1, laps=2, observe_radius=config['radius'], imu_online=True,
                      pose=[0.8, 5.0, 0], goal=points[1], path=[points[0], points[1]],
                      trail=[[0., 0.], points[0], [0.8, 5.0]])
        self.status(**{**status, **kwargs})

    def scout(self, **kwargs):
        status = dict(scene='fire', state='scouting', phase='scout', strategy='timed', can_evac=True,
                      fires=[[1., 2., 1.2]], budget=3600, scout_time=3241, coverage=96.7,
                      actual_speed=.24, velocity=(.63, 0), pace=.35, retreat='出口通道畅通',
                      path=[[-1., 0.], [0., 2.]], goal=[0., 2.], notice='到点观察')
        self.status(**{**status, **kwargs})

    @staticmethod
    def encode(data):
        return base64.b64encode(zlib.compress(data)).decode('ascii')

    def press(self, key):
        self.app.buttons[key].invoke()
        self.root.update_idletasks()

    def test_layout(self):
        self.assertEqual(self.panel.caption, '仓库路径规划 · ATK')
        self.patrol(countdown=3600, patrol_index=10, laps=12)
        for w, h in [(583, 954), (430, 524), (410, 470), (530, 710)]:
            self.resize(w, h)
            for expanded in (False, True):
                if expanded != self.app.expanded:
                    self.press('settings')
                self.layout(self.panel)
                self.app.adapt_stage()
                self.layout(self.panel)
                self.map.render()
                print('panel', w, h, 'expanded', expanded, 'map', self.map.winfo_geometry())
                for key in ('progress', 'hint', 'notice'):
                    label = self.app.labels[key]
                    with self.subTest(label=key, w=w, h=h):
                        length = tkinter.font.Font(root=self.root, font=label['font']).measure(label['text'])
                        self.assertGreaterEqual(label.winfo_width(), length, label['text'])
                self.assertEqual(len(self.map.find_withtag('checkpoint')), len(self.app.s['patrol_points']))
                self.assertGreater(self.map.winfo_height(), 100)
                for key, btn in self.app.buttons.items():
                    if key == 'evac':
                        self.assertFalse(btn.winfo_manager())
                        continue
                    if key in ('arm', 'specify') and not expanded:
                        continue
                    if key in ('plus', 'minus', 'fit') and not self.app.zoom_box.winfo_manager():
                        continue
                    with self.subTest(key=key, w=w, h=h, expanded=expanded):
                        self.assertGreater(btn.winfo_height(), 12)
                        length = tkinter.font.Font(root=self.root, font=btn['font']).measure(btn['text'])
                        self.assertGreaterEqual(btn.winfo_width(), length+2)
                        self.assertLessEqual(btn.winfo_rooty()+btn.winfo_height(), h)

    def test_first_ready_and_scene_layout(self):
        self.app.online = False
        with patch.object(self.app, 'schedule_layout') as schedule:
            self.status(sim=False)
            self.status(sim=False)
            schedule.assert_not_called()
            self.status(sim=True)
            self.status(sim=True)
            self.status(scene='fire', state='fire')
            schedule.assert_called_once_with()
            self.status(state='switching')
            self.status(scene='race', sim=False)
            schedule.assert_called_once_with()
            self.status(scene='race')
            self.status(scene='race')
            self.assertEqual(schedule.call_count, 2)
            self.status(scene='oval')
            self.status(scene='warehouse')
            self.assertEqual(schedule.call_count, 4)
        self.assertIsNone(self.app.layout_job)
        self.assertEqual(self.out, [])

    def test_map_and_preview(self):
        a = self.map.atlas
        self.assertEqual(a.crop, (136, 91, 436, 623))
        self.assertIsNone(a.selectable(0, -10.45))
        self.assertIsNone(a.selectable(4.73, -1.15))
        self.assertIsNotNone(a.selectable(*ui['EXIT']))
        self.assertLess(self.map.screen(*ui['EXIT'])[1], self.map.screen(0, 0)[1])
        for scale in [1.25, 2, .8]:
            self.map.magnify(scale, 150, 230)
            xy = self.map.world(*self.map.screen(1, -2))
            self.assertAlmostEqual(xy[0], 1)
            self.assertAlmostEqual(xy[1], -2)
        self.map.reset()
        self.press('exit')
        self.press('start')
        self.assertEqual(self.out, [dict(action='select', point=[0., 14.5])])
        self.status(goal=[0., 14.5], path=[[0, 0], [0, 14.5]])
        self.press('start')
        self.assertEqual(self.out[-1], dict(action='start'))
        self.status(state='running')
        self.press('pause')
        self.status(state='paused')
        self.press('pause')
        self.press('stop')
        self.assertEqual([d['action'] for d in self.out[-3:]], ['pause', 'resume', 'stop'])

    def test_modes(self):
        self.status(source='proxy', proxy=False)
        self.press('exit')
        self.assertEqual(self.out, [])
        self.press(('source', 'pc'))
        self.status(source='board')
        self.press('exit')
        self.press('debug')
        self.assertEqual(self.out, [dict(action='source', value='pc')])
        self.status()
        self.press('debug')
        self.app.pick([0., 0.])
        self.press('start')
        self.assertEqual(self.out[-1], dict(action='debug_start', point=[0., 0.]))
        for scene in ['race', 'oval']:
            self.status(scene=scene, state='switching')
            self.assertFalse(self.app.allowed('start'))
            self.status(scene=scene)
            self.assertEqual(self.map.layer, scene)
            self.assertFalse(self.app.allowed('select'))
            self.press('start')
            self.assertEqual(self.out[-1], dict(action='start'))
        self.assertIsNone(self.app.layout_job)

    def test_fire(self):
        defaults = dict(count=1, radius=1.2, minimum=10, maximum=30, auto=True, spread=False, alarm=True,
                        strategy='scout', budget=120)
        for key, value in [('count', '4'), ('radius', 'nan'), ('radius', '2.51'), ('radius', '.59'),
                           ('minimum', '31'), ('maximum', '0'), ('maximum', '10.3')]:
            field = self.app.fields[key]
            field.set(value)
            self.press('ignite')
            field.set(defaults[key])
        self.assertEqual(self.out, [])
        self.press('arm')
        self.assertEqual(self.out, [dict(action='arm', config=defaults)])
        self.status(countdown=10)
        self.assertTrue(self.app.allowed('select'))
        self.press('clear_fire')
        self.status(state='running')
        self.press('ignite')
        self.assertEqual(self.out[-1], dict(action='ignite', config=defaults))
        self.status()
        self.app.fields['count'].set('2')
        self.press('specify')
        self.app.pick([0., 0.])
        self.assertFalse(self.app.drafts)
        self.app.pick([0., -2.6])
        self.assertEqual(self.app.buttons['start']['state'], 'disabled')
        self.app.pick([0., 3.])
        self.press('start')
        self.assertEqual(self.out[-1], dict(action='ignite', points=[[0., -2.6], [0., 3.]], config={**defaults, 'count': 2}))
        self.status(scene='fire', fires=[[0, 1, 1.2]], state='fire')
        self.assertFalse(self.app.allowed('select'))
        self.press('start')
        self.assertEqual(self.out[-1], dict(action='start'))
        self.status(scene='fire', fires=[[0, 1, 1.2]], state='escaping')
        self.assertFalse(self.app.allowed('start'))
        self.press('emergency')
        self.status(scene='fire', locked=True, fires=[[0, 1, 1.2]])
        self.press('mute')
        self.press('clear_fire')
        self.press('unlock')
        self.status(scene='fire', locked=True, fires=[[0, 1, 1.2]])
        self.press('unlock')
        self.assertEqual([d['action'] for d in self.out[-4:]], ['emergency', 'mute', 'clear_fire', 'unlock'])

    def test_strategy_and_manual_response(self):
        self.press('settings')
        fields = self.app.fields
        fields['auto'].set(False)
        for strategy, seconds in [('scout', 120), ('direct', 1), ('timed', 3600)]:
            self.status()
            self.app.strategy_buttons[strategy].invoke()
            fields['budget'].set(str(seconds))
            self.press('arm')
            cfg = self.out[-1]['config']
            self.assertEqual((cfg['strategy'], cfg['budget'], cfg['auto']), (strategy, seconds, False))
            self.assertEqual((cfg['minimum'], cfg['maximum']), (10, 30))
        self.status()
        for invalid in ('0', '-1', '1.2', '3601', '', 'nan'):
            fields['budget'].set(invalid)
            self.press('ignite')
        self.assertEqual(len(self.out), 3)
        self.scout(state='fire', phase='', can_evac=False)
        self.assertEqual(len(self.out), 3)
        self.press('start')
        self.assertEqual(self.out[-1], dict(action='start'))

    def test_scout_commands_and_locks(self):
        self.scout()
        self.assertIn('到点观察', self.app.labels['notice']['text'])
        for action in ('imu', 'patrol', 'start', 'select', 'ignite', 'source'):
            self.assertFalse(self.app.allowed(action))
        self.press('pause')
        self.scout(state='paused')
        self.press('evac')
        self.press('pause')  # no resume on the unacknowledged switch
        self.assertEqual(self.out, [dict(action='pause'), dict(action='evac')])
        self.scout(state='paused', phase='escape')
        self.assertIn('撤离', self.app.labels['notice']['text'])
        self.press('evac')
        self.press('pause')
        self.assertEqual(self.out[-1], dict(action='resume'))
        for phase in ('scout', 'escape', ''):
            self.status(state='planning', phase=phase)
            self.assertEqual(self.app.allowed('pause'), bool(phase))
        for state in ('planning', 'scouting'):
            self.scout(state=state, source='proxy')
            self.press('evac')
            self.assertEqual(self.out.pop(), dict(action='evac'))
        self.out.clear()
        for blocked in (dict(can_evac=False), dict(source='board'), dict(source='proxy', proxy=False),
                        dict(source='proxy', map='mismatch'), dict(source='proxy', board=False),
                        dict(locked=True), dict(sim=False), dict(driving=True), dict(calibrating=True),
                        dict(state='switching'), dict(state='escaping', phase='escape'), dict(state='stopped')):
            self.scout(**blocked)
            self.press('evac')
            self.assertFalse(self.app.allowed('evac'), blocked)
        self.assertFalse(self.out)
        self.press('start')
        self.assertEqual(self.out, [dict(action='start')])
        self.scout()
        self.press('evac')
        self.press('emergency')
        self.press('evac')
        self.app.online = False
        self.press('stop')
        self.assertEqual([d['action'] for d in self.out], ['start', 'evac', 'emergency', 'stop'])

    def test_layer_transform_and_clear(self):
        atlas = self.map.atlas
        self.assertEqual(atlas.walkable.shape, (624, 587))
        l, t, r, b = atlas.crop
        grid = ui['np'].zeros_like(atlas.walkable, dtype='uint8')
        grid[t+10, l+10:l+18] = [0, 1, 2, 3, 4, 5, 6, 128+2]
        encoded = self.encode(grid.tobytes())
        self.scout(layer=encoded)
        frame = self.map.survey
        base = atlas.layers['warehouse'][0]
        row = b-t-11
        self.assertEqual(frame.size, (r-l, b-t))
        self.assertEqual(frame.getpixel((10, row)), base.getpixel((10, row)))
        self.assertEqual(frame.getpixel((11, 10)), base.getpixel((11, 10)))
        self.assertEqual(len({frame.getpixel((x, row)) for x in range(10, 18)}), 8)
        self.assertEqual(frame.getpixel((17, row)), ui['ImageColor'].getrgb(ui['VISIBLE']))
        self.map.magnify(1.25)
        self.scout(layer=encoded)
        self.assertIs(self.map.survey, frame)
        self.assertEqual(self.map.coords('remaining')[:2], list(self.map.screen(0, 0)))
        for bad in ('', '???', self.encode(b'short'), self.encode(bytes(grid.size+1)), encoded[:-4]):
            self.scout(layer=encoded)
            self.scout(layer=bad)
            self.assertIsNone(self.map.survey)
        self.status(scene='race', layer=encoded)
        self.assertIsNone(self.map.survey)
        self.assertFalse(self.app.labels['telemetry'].winfo_manager())

    def test_scout_small_window(self):
        self.scout(layer=self.encode(bytes([2])*624*587), state='paused', notice='到点观察，正在确认当前区域。'*5,
                   retreat='已核验 · 预计 128 秒', coverage=100.)
        for w, h in [(410, 470), (430, 524), (583, 954)]:
            self.resize(w, h)
            for expanded in (False, True):
                if self.app.expanded != expanded:
                    self.press('settings')
                self.layout(self.panel)
                self.app.adapt_stage()
                self.layout(self.panel)
                self.assertGreater(self.map.winfo_height(), 100)
                self.assertTrue(self.app.survey_legend.winfo_manager())
                self.assertGreaterEqual(self.app.survey_legend.winfo_height(), self.app.survey_legend.winfo_reqheight())
                for key in ('progress', 'notice', 'hint', 'telemetry'):
                    label = self.app.labels[key]
                    length = tkinter.font.Font(root=self.root, font=label['font']).measure(label['text'])
                    self.assertGreaterEqual(label.winfo_width(), length, (w, key, label['text']))
                for text in ('100.0%', '3241/3600s'):
                    self.assertIn(text, self.app.labels['progress']['text'])
                for text in ('0.24', '0.35', '预计 128 秒'):
                    self.assertIn(text, self.app.labels['telemetry']['text'])
                controls = [self.app.buttons[k] for k in ('evac', 'stop', 'pause', 'result', 'emergency')]
                if expanded:
                    controls.extend(self.app.strategy_buttons.values())
                for button in controls:
                    self.assertGreater(button.winfo_height(), 12, button['text'])
                    self.assertGreaterEqual(button.winfo_width(), button.winfo_reqwidth(), button['text'])
                    self.assertLessEqual(button.winfo_rooty()+button.winfo_height(), h)
        self.scout(actual_speed=None)
        self.assertIn('指令 0.63', self.app.labels['telemetry']['text'])

    def test_fire_scene_patrol_and_recovery(self):
        self.app.fields['minimum'].set('17')
        self.press(('scene', 'fire'))
        self.assertEqual(self.out, [dict(action='scene', value='fire', config=self.app.config())])
        self.patrol(countdown=16.1)
        self.assertFalse(self.app.burning)
        self.assertEqual(self.app.labels['state']['text'], '巡检中')
        self.assertIn('17 s', self.app.labels['notice']['text'])
        self.assertEqual(self.app.buttons['clear_fire']['text'], '取消定时')
        self.press('clear_fire')
        self.press('pause')
        self.patrol(state='paused')
        self.press('pause')
        self.press('stop')
        self.patrol(state='stopped', goal=None, path=[])
        self.assertFalse(self.app.allowed('select'))
        self.assertEqual(self.app.buttons['patrol']['text'], '继续巡检')
        self.press('patrol')
        self.press('stop')
        self.press(('scene', 'warehouse'))
        self.assertEqual([p['action'] for p in self.out[1:]],
                         ['clear_fire', 'pause', 'resume', 'stop', 'patrol', 'stop', 'scene'])
        self.status()
        self.app.fields['minimum'].set('bad')  # Pure patrol must not arm or validate a fire.
        self.press('patrol')
        self.assertEqual(self.out[-1], dict(action='patrol'))
        self.patrol(state='waiting')
        self.press('patrol')
        self.assertEqual(self.out[-2:], [dict(action='patrol')]*2)
        self.status(source='board')
        self.assertFalse(self.app.allowed('patrol'))
        self.status(source='board', locked=True, pending_fire=True)
        for key in ('clear_trace', 'clear_fire', 'stop', 'emergency'):
            self.press(key)
            self.assertEqual(self.out[-1], dict(action=key))

    def test_observation_and_real_trail(self):
        self.patrol(pending_fire=True)
        m, s = self.map, self.app.s
        self.assertTrue(self.app.allowed('imu'))
        self.assertFalse(self.app.allowed('ignite'))
        self.assertFalse(self.app.burning)
        self.assertIn(s['patrol_labels'][1], self.app.labels['notice']['text'])
        self.assertIn(f"1/{len(s['patrol_points'])}", self.app.labels['progress']['text'])
        self.assertIn('2 圈', self.app.labels['progress']['text'])
        self.assertEqual([m.itemcget(k, 'text') for k in m.find_withtag('checkpoint')],
                         [str(i+1) for i in range(len(s['patrol_points']))])
        self.assertEqual(m.itemcget('trail', 'fill'), ui['TRACE'])
        self.assertEqual(m.itemcget('remaining', 'fill'), ui['BLUE'])
        self.assertTrue(m.itemcget('preview', 'dash'))
        self.assertEqual(m.coords('trail'), [c for p in s['trail'] for c in m.screen(*p)])
        self.assertEqual(m.coords('remaining'), [*m.screen(*s['pose'][:2]), *m.screen(*s['goal'])])
        for factor in (1., 1.25):
            m.magnify(factor)
            x, y, u, v = m.coords('observation')
            self.assertAlmostEqual((u-x)/2, s['observe_radius']*m.scale)
            self.assertAlmostEqual((v+y)/2, m.screen(*s['pose'][:2])[1])
        self.press('clear_trace')
        self.assertEqual(self.out, [dict(action='clear_trace')])
        self.patrol(pending_fire=True, trail=[])
        self.assertFalse(m.find_withtag('trail'))
        self.assertTrue(m.find_withtag('remaining'))
        self.assertNotIn('火点', self.app.labels['location']['text'])
        self.assertEqual(len(m.find_withtag('fire')), 0)
        self.patrol(pending_fire=True, state='fire', fires=[[1, 3, 1.2]])
        self.assertEqual(len(m.find_withtag('fire')), 1)
        self.assertFalse(m.find_withtag('checkpoint'))
        self.assertFalse(m.find_withtag('preview'))
        self.assertFalse(self.app.allowed('imu'))
        self.press('clear_fire')
        self.patrol(state='idle', goal=None, path=[])
        self.press('patrol')
        self.assertEqual(self.out[-2:], [dict(action='clear_fire'), dict(action='patrol')])

    def test_held_stop_and_manual_recovery(self):
        self.status(scene='fire', state='escaping', fires=[[3.73,-3.17,1.2]])
        for _ in range(717):
            self.app.stop_key(None)
            self.app.release_space(None)
        self.assertEqual(self.out, [{'action': 'stop'}])
        self.root.update_idletasks()
        self.status(scene='fire', state='stopped', fires=[[3.73,-3.17,1.2]], muted=True)
        self.assertEqual(self.app.buttons['start']['text'], '重新疏散')
        self.assertEqual(len(self.out), 1)
        self.press('start')
        self.assertEqual(self.out[-1], {'action': 'start'})
        self.status(locked=True, scene='fire', state='stopped', fires=[[3.73,-3.17,1.2]])
        self.assertFalse(self.app.allowed('start'))
        self.status(state='stopped')
        self.assertFalse(self.app.allowed('start'))
        self.app.stop_key(None)
        self.assertEqual(self.out[-1], {'action':'stop'})

    def test_takeover_and_stop_priority(self):
        for scene in ui['SCENES']:
            for state in ('running', 'paused', 'planning'):
                self.status(scene=scene, state=state, imu_online=True)
                self.press('imu')
                self.assertEqual(self.out[-1], dict(action='imu'))
                self.press('stop')
                self.assertEqual(self.out[-1], dict(action='stop'))
        self.patrol(pending_fire=True)
        self.press('imu')
        self.assertEqual(self.out[-1], dict(action='imu'))
        for mode in ('calibrating', 'driving'):
            self.patrol(state='waiting', **{mode: True})
            for action in ('patrol', 'start', 'resume', 'select'):
                self.assertFalse(self.app.allowed(action))
            for action in ('ignite', 'arm', 'specify'):
                self.assertTrue(self.app.allowed(action))
            self.press('specify')
            self.app.pick([0., -2.6])
            self.assertIn('1/1', self.app.labels['hint']['text'])
            self.press('start')
            self.assertEqual(self.out[-1], dict(action='ignite', points=[[0., -2.6]], config=self.app.config()))
        self.patrol(state='waiting', driving=True, alarm=True)
        self.assertFalse(self.app.allowed('imu'))
        self.assertEqual(self.app.labels['state']['text'], '火警')
        self.app.online = False
        self.app.hold.update(emergency=999, stop=999)
        self.assertEqual(self.app.stop_key(None), 'break')
        self.press('emergency')
        self.assertEqual(self.out[-2:], [dict(action='stop'), dict(action='emergency')])

    def test_patrol_fire_controls_and_fast_map_picks(self):
        for state in ('running', 'patrol'):
            self.patrol(state=state)
            self.press('arm')
            self.assertEqual(self.out[-1], dict(action='arm', config=self.app.config()))
            self.patrol(state=state, countdown=8)
            self.press('ignite')
            self.assertEqual(self.out[-1], dict(action='ignite', config=self.app.config()))
            self.patrol(state=state)
            self.app.fields['count'].set('2')
            self.press('specify')
            for y in (-2.6, 0.):
                event = tk.Event()
                event.x, event.y = map(int, self.map.screen(0., y))
                self.map.single(event, self.app.pick)
            self.assertEqual(len(self.app.drafts), 2)
            self.press('clear_trace')
            self.assertEqual(len(self.app.drafts), 2)
            self.press('start')
            self.assertEqual(len(self.out[-1]['points']), 2)
            self.assertEqual(self.out[-1]['action'], 'ignite')

    def test_result_repeated(self):
        data = dict(success=True, reason='安全到达出口', time=20, length=11.2, fires=[[2, 3, 1.2]],
                    collisions=None, danger=False, replans=1)
        original = tk.Toplevel

        def hidden(*args, **kwargs):
            win = original(*args, **kwargs)
            win.withdraw()
            return win

        with patch.object(tk, 'Toplevel', hidden):
            self.status(result=data, state='safe')
            first = self.app.result_window
            self.status(result=data, state='safe')
            self.assertIs(first, self.app.result_window)
            self.app.dismiss()
            self.status()
            self.status(result=data, state='safe')
            self.assertIsNot(first, self.app.result_window)
            self.app.retry()
            self.assertEqual(self.out, [dict(action='dismiss'), dict(action='retry')])
            self.resize(410, 470)
            report = dict(data, strategy='timed', coverage=72.4, covered_area=100, unknown_area=38,
                          danger_area=4, warning_area=7, stale_area=2, scout_time=14, escape_time=6,
                          scout_reason='已到侦察时限', peak_speed=.53, total_fires=3, missed_fires=1,
                          scout_length=78.6, repeat_pct=21.4, tail_length=None, max_plan_ms=147.5,
                          fires=[[2, 3, 1.2], [1, 4, 1.2]], actual_danger=True)
            self.status(result=report, state='safe')
            win = self.app.result_window
            self.assertLessEqual(win.winfo_reqheight(), 430)
            self.assertLessEqual(win.winfo_reqwidth(), 400)
            labels = [w for w in win.winfo_children() if isinstance(w, tk.Label)]
            labels += [w for frame in win.winfo_children() for w in frame.winfo_children() if isinstance(w, tk.Label)]
            text = '\n'.join(label['text'] for label in labels)
            for expected in ('限时侦察', '已到侦察时限', '72.4%', '漏报  1 处', '实际进入危险区  是', '0.53 m/s',
                             '侦察行程  78.6 m', '复行估计  21.4%', '99% 后行程  未达到', '最慢选路  147.5 ms'):
                self.assertIn(expected, text)
            self.status(result=dict(report, tail_length=1.6, missed_fires=0,
                                    fires=report['fires']+[[-6.1, -8.4, 1.2]]), state='safe')
            win = self.app.result_window
            self.assertLessEqual(win.winfo_reqheight(), 430)
            self.assertLessEqual(win.winfo_reqwidth(), 400)

    def test_lobby(self):
        launches = []
        self.panel.place_forget()
        self.panel = HiddenPanel(self.root)
        self.app = ui['Console'](self.panel, self.out.append, launches.append)
        self.map = self.app.map
        app = self.app
        self.resize(410, 470)
        self.assertTrue(app.lobby)
        self.press(('launch', 'race'))
        self.assertFalse(launches)
        session = dict(phase='standby', epoch=1, port='COM12', board=True, map='match',
                       proxy=False, scene='', notice='', locked=False)
        app.session_status(session)
        self.press(('launch', 'fire'))
        self.assertFalse(launches)
        app.session_status(dict(session, proxy=True, locked=True))
        self.press(('launch', 'fire'))
        self.assertFalse(launches)
        self.press('abort')
        self.press('abort')
        self.assertEqual(launches.pop(), dict(action='unlock', epoch=1))
        app.session_status(dict(session, port='NONE'))
        self.assertIn('PC 模式', app.labels['session_link']['text'])
        app.fields['budget'].set('0')
        self.press(('launch', 'fire'))
        self.assertFalse(launches)
        app.fields['budget'].set('90')
        app.fields['strategy'].set('timed')
        for epoch, scene in enumerate(ui['SCENES'], 2):
            session.update(epoch=epoch, proxy=True)
            app.session_status(session)
            self.resize(410 if epoch%2 else 583, 470 if epoch%2 else 954)
            button = app.buttons['launch', scene]
            self.assertGreater(button.winfo_height(), 44)
            self.assertGreater(button.winfo_width(), 150)
            self.press(('launch', scene))
            self.press(('launch', 'oval'))
            app.primary()
            request = dict(action='launch', value=scene, epoch=epoch)
            if scene == 'fire':
                request['config'] = app.config()
                self.assertEqual(request['config']['strategy'], 'timed')
                self.assertEqual(request['config']['budget'], 90)
            self.assertEqual(launches, [request])
            launches.clear()
            app.session_status(dict(session, phase='starting', scene=scene))
            self.status(scene=scene)
            self.assertFalse(app.online)
            app.session_status(dict(session, phase='running', scene=scene))
            self.status(scene=scene, trail=[[0, 0], [1, 1]])
            self.assertFalse(app.lobby)
            self.assertTrue(app.online)
            self.assertGreater(app.buttons['standby'].winfo_width(), 57)
            self.press('standby')
            self.assertEqual(launches.pop(), dict(action='standby', epoch=epoch))
            self.status(scene=scene)
            self.assertFalse(app.online)
            self.assertFalse(app.s['trail'])
            self.assertTrue(app.lobby)
            self.assertIsNone(app.layout_job)
            self.assertEqual(self.out.pop(), dict(action='stop'))
            self.assertFalse(self.out)


if __name__ == '__main__':
    unittest.main(verbosity=2)

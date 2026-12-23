#!/usr/bin/env python3
"""Incident policy / transport contracts without starting nodes or opening a port."""
import base64
import itertools
import os
from pathlib import Path
import queue
import sys
import unittest
from unittest.mock import Mock
import zlib

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'scripts'))
sys.path.extend(p for p in os.environ['PYTHONPATH'].split(':') if p.startswith('/opt/ros/'))
from drill_rules import settings, EXIT
from fire_sim import Controller, Bool, String
from imu_serial import ImuSerial
from observation import Observer
from patrol import Patrol
from response import Response, BoardCoverage, SurveyMetrics, encode_layer
from route_grid import RouteGrid
from scout import Scout


class ResponseTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.grid = RouteGrid(ROOT/'config/warehouse_map.pgm')
        cls.patrol = Patrol(cls.grid)

    def setUp(self):
        self.r = Response(Scout(self.patrol),settings({}),10.)

    def test_passage_statistics(self):
        m = SurveyMetrics()
        self.assertIsNone(m.summary(0.)['tail_length'])
        for n in range(21):
            m.sample((n*.1, .1), 90., n)
        self.assertEqual(m.summary(20.)['repeat_pct'], 0.)
        for n in range(21,31):
            m.sample((2., .1), 99., n)
        self.assertEqual(m.summary(30.)['scout_length'], 2.)
        for n in range(1,21):
            m.sample((2.-n*.1, .1), 99., 30+n)
        m.plan_ms.extend([70., 90.])
        stats = m.summary(50.)
        self.assertTrue(25. < stats['repeat_pct'] <= 50.)
        self.assertEqual((stats['tail_length'],stats['tail_seconds']), (2.,29.))
        self.assertEqual((stats['mean_plan_ms'],stats['max_plan_ms']), (80.,90.))

    def test_strategies(self):
        self.assertEqual(self.r.phase,'scout')
        self.assertFalse(self.r.time_up(1500.))
        for cfg in ({'budget':0},{'budget':True},{'budget':3601},{'strategy':'other'}):
            with self.assertRaises(ValueError):
                settings(cfg)
        timed = Response(None,settings({'strategy':'timed','budget':8}),12.)
        self.assertFalse(timed.time_up(19.99))
        self.assertTrue(timed.time_up(20.))
        timed.evacuate('timeout',20.)
        timed.evacuate('second',30.)
        self.assertEqual((timed.progress(42.),timed.reason),(8.,'timeout'))
        direct = Response(None,settings({'strategy':'direct'}),12.)
        self.assertEqual((direct.phase,direct.progress(100.)),('escape',0.))

    def test_gain_and_forecast(self):
        r = Response(self.r.scout,settings({'spread':True}),1.)
        fire = [(0,0,1.2)]
        self.assertEqual(r.forecast(fire),((0,0,2.4),))
        self.assertTrue(r.check_detour([(2,0),(2,1)],[(2,1),EXIT],fire,.5,6,1))
        self.assertEqual(r.pace((1.9,0),fire,False),.45)
        self.assertEqual(r.pace((4,0),fire,True),.45)
        self.assertEqual(r.pace((4,0),fire,False),1.1)
        for _ in range(2):
            self.assertFalse(r.observe_stop(fire))
        self.assertTrue(r.observe_stop(fire))

    def test_visibility_not_truth(self):
        obs = Observer(self.patrol)
        obs.place([(-3.,2.,1.)])
        obs.audit_position((-3.,2.))
        self.assertTrue(obs.assessment()['actual_danger'])
        self.assertFalse(obs.detected)
        self.assertEqual(obs.assessment()['missed_fires'],1)
        self.assertFalse(obs.sample((0.,0.),0.))
        self.assertFalse(obs.sample((0.,0.),1.))

    def test_display_north_and_repair(self):
        b = BoardCoverage(self.grid)
        image = np.zeros_like(self.grid.arr,dtype=np.uint8)
        image[b.rows[10], b.cols[8]]=130
        self.assertGreater(b.rows[0],b.rows[-1])
        self.assertEqual(zlib.decompress(base64.b64decode(encode_layer(image))),image.tobytes())
        b.update(image)
        serial = Mock(outbox=queue.Queue(1), map_rows=queue.Queue(5))
        info, frame = list(b.frames(0,'scout',1))
        self.assertLess(len(frame),198)
        self.assertEqual(frame.split()[2],'10')
        self.assertEqual(bytes.fromhex(frame.split()[3])[1],128)
        for _ in range(25):
            ImuSerial.enqueue(serial,String(data=frame))
        ImuSerial.enqueue(serial,String(data=info))
        self.assertEqual(serial.outbox.get_nowait()[1],info)
        self.assertEqual(serial.map_rows.qsize(),5)
        # Simulate a lost first packet and reconstruct via periodic row repair.
        recovered = bytearray(160*19)
        for line in itertools.chain.from_iterable(b.frames(t,'scout',1) for t in range(1,44)):
            if line.startswith('#COV '):
                tag, gen, row, bits = line.split()
                off = int(row)*19
                recovered[off:off+len(bits)//2] = bytes.fromhex(bits)
        self.assertEqual(recovered,b.desired.tobytes())
        b.reset()
        self.assertFalse(b.desired.any())

    def test_stop_during_search(self):
        c = Mock(spec=Controller)
        c.state='planning'
        c.response=self.r
        c.result=None
        c.locked=False
        c.live=True
        pending=Mock()
        c.job=dict(kind='scout', future=pending)
        c.cancel_search=lambda:Controller.cancel_search(c)
        c.transition=lambda state,notice:setattr(c,'state',state)
        Controller.execute(c,{'action':'pause'})
        pending.cancel.assert_called_once()
        self.assertIsNone(c.job)
        self.assertEqual(c.state,'paused')
        Controller.switch_to_exit(c,'manual')
        self.assertEqual(self.r.phase,'escape')
        c.navigate.assert_not_called()

    def test_old_board_never_receives_coverage(self):
        c = Mock(spec=Controller)
        c.proxy=True
        c.source='proxy'
        c.response=self.r
        c.mode='stop'
        c.locked=False
        c.result=None
        c.cfg=settings({})
        c.started=10.
        c.elapsed=2.
        c.actual_speed=0.
        c.fires=[(2.,2.,.6)]
        c.coverage=BoardCoverage(self.grid)
        c.pub_pace=Mock()
        c.scout_board=False
        data={}
        Controller.incident_status(c,data,12.)
        self.assertFalse(data['can_evac'])
        c.send.assert_not_called()
        c.scout_board=True
        Controller.incident_status(c,data,13.)
        self.assertTrue(data['can_evac'])
        self.assertTrue(c.send.call_args_list[0].args[0].startswith('#SCOUT '))

    def test_forecast_does_not_claim_an_inaccessible_area(self):
        c = Mock(spec=Controller)
        c.live=True
        c.locked=False
        c.state='planning'
        c.response=self.r
        Controller.accept_scout(c,(None,[(0,0),EXIT],'预计火势会截断退路，立即撤离'))
        c.switch_to_exit.assert_called_once()
        self.assertFalse(np.any(self.r.scout.layer([])==4))

    def test_fully_seen_stop_skips_dwell_not_alarm(self):
        c = Mock(spec=Controller)
        c.response=self.r
        c.state='scouting'
        c.live=c.alarm=True
        c.track=False
        c.goal=(0.,0.)
        c.pose=(*c.goal,0.)
        c.fires=[(4.,2.,1.)]
        c.dwell_until=None
        for stamp in (1.,1.15,1.30,1.45):
            self.r.scout.sample(c.goal,stamp)
        Controller.finished(c,Bool(data=True))
        self.assertTrue(c.alarm)
        self.assertIsNone(c.dwell_until)
        self.assertEqual(c.response.metrics.skipped,1)
        c.plan_incident.assert_called_once()
        c.report.assert_not_called()

    def test_scout_stop_never_dismisses_alarm(self):
        c = Mock(spec=Controller)
        c.state='scouting'
        c.response=self.r
        c.live=c.alarm=True
        c.track=False
        c.goal=(.5,.6)
        c.pose=(.51,.62,0)
        c.fires=[(4.,2.,1.)]
        Controller.finished(c,Bool(data=True))
        self.assertTrue(c.alarm and c.dwell_until)
        c.complete_arrival.assert_not_called()
        c.report.assert_not_called()
        c.state='escaping'
        c.goal=EXIT
        c.pose=(*EXIT,0)
        Controller.finished(c,Bool(data=True))
        c.complete_arrival.assert_not_called()
        self.assertEqual(c.arrival[1],EXIT)


if __name__=='__main__':
    unittest.main(verbosity=2)

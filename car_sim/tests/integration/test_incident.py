#!/usr/bin/env python3
"""Headless end-to-end drills. Reuse the isolated east-rack test launcher."""
import json
import math
from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_east_handoff import main, rclpy


def exercise(p, baseline):
    scenario = sys.argv[1]
    p.wait(lambda s:s['sim'] and p.pub.get_subscription_count(), 40)
    assert not p.info['board'] and p.info['source'] == 'pc'
    points = [[.8, 5.]]
    cfg = {'alarm':True, 'radius':1.2}
    if scenario == 'multi':
        points.extend([[-4.,2.],[.9,-4.7]])
    elif scenario == 'timed':
        cfg.update(strategy='timed', budget=8)
    elif scenario == 'spread':
        cfg.update(spread=True, radius=.6)
        points = [[-.4,8.]]
    elif scenario == 'blocked':
        points = [[.36,9.9]]
    elif scenario not in ('single', 'manual'):
        raise ValueError(scenario)
    cfg['count'] = len(points)
    p.send('speed', value=2.)
    p.wait(lambda s:s['speed']==2.)
    p.send('ignite', points=points, config=cfg)
    p.wait(lambda s:s['fires'], 85)
    assert len(p.info['fires']) == 1 and p.info['alarm']
    if scenario == 'manual':
        p.wait(lambda s:s['state']=='scouting' and s['coverage']>1, 20)
        p.send('pause')
        p.wait(lambda s:s['state']=='paused' and s['velocity']==[0.,0.])
        initial = p.info['coverage']
        t = time.monotonic()
        p.wait(lambda s:time.monotonic()-t > 1.5)
        assert p.info['state']=='paused' and p.info['coverage']==initial
        p.send('resume')
        p.wait(lambda s:s['state']=='scouting')
        p.send('evac')
        p.wait(lambda s:s['phase']=='escape')
    peak = 0.
    last = -10.
    start = time.monotonic()
    # Software rendering / concurrent headless worlds can run far below 1x.
    while time.monotonic()-start < 1200:
        rclpy.spin_once(p.node, timeout_sec=.2)
        s = p.info
        if s['state']=='scouting':
            peak = max(peak, s['actual_speed'])
            assert s['alarm'] and s['goal'] != [0.,14.5]
        if s['elapsed']-last >= 10:
            print('sample',*(s[k] for k in ('elapsed','state','pose','coverage','actual_speed','pace')),flush=True)
            last = s['elapsed']
        if s['result'] or s['state'] in ('stopped','error','blocked','safe'):
            break
    result = s['result']
    print('FINAL',scenario,s['state'],s['pose'],'peak scout',peak,json.dumps(result,ensure_ascii=False),flush=True)
    if scenario == 'blocked':
        assert s['state']=='blocked' and result and not result['success']
    else:
        assert result and result['success'] and not s['alarm']
        assert math.dist(s['pose'][:2], (0.,14.5)) <= .15
        assert not result['actual_danger'] and result['collisions']==0
        if scenario in ('single','multi'):
            assert peak > .8 and result['scout_stops'] > 0
            assert result['coverage'] == 100 and result['missed_fires']==0
        if scenario == 'spread':
            assert '截断退路' in result['scout_reason'] and result['fires'][0][2] > cfg['radius']
        if scenario == 'timed':
            assert 8 <= result['scout_time'] <= 8.6
        if scenario == 'manual':
            assert '人工' in result['scout_reason']
    p.wait(lambda s:s['velocity']==[0.,0.])


if __name__=='__main__':
    main(exercise, (0.,0.,0.))

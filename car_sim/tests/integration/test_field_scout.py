#!/usr/bin/env python3
"""Repeat the three-fire field case in an isolated Gazebo world, never on the desktop."""
import json
import math
from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_east_handoff import main, rclpy

ORIGIN = (.4392462461, 2.6356422024, math.atan2(4.8, .8))
POINTS = [[3.57, 2.12], [.18, 5.58], [6.12, -1.07]]


def field_case(p, baseline):
    p.wait(lambda s: s['sim'] and p.pub.get_subscription_count(), 50)
    assert not p.info['board'] and p.info['source']=='pc'
    assert math.dist(p.info['pose'][:2], ORIGIN[:2]) < .03
    # Hold a real patrol while placing the fires. Release only after the first
    # pair has been confirmed, so marker-service latency cannot move the start.
    p.send('speed',value=2.)
    p.wait(lambda s:s['speed']==2.)
    p.send('patrol')
    p.wait(lambda s:s['state']=='patrol')
    p.send('pause')
    p.wait(lambda s:s['state']=='paused')
    p.send('ignite',points=POINTS,config=dict(strategy='scout',count=3,radius=1.2,spread=False,alarm=False))
    p.wait(lambda s:s['fires'],40)
    assert [f[:2] for f in p.info['fires']]==POINTS[:2]
    assert p.info['state']=='paused'
    print('FIRST',p.info['pose'],p.info['fires'],flush=True)
    p.send('resume')
    deadline=time.monotonic()+1500
    samples=[]
    last=-1.
    while time.monotonic()<deadline:
        rclpy.spin_once(p.node, timeout_sec=.2)
        s=p.info
        if s['elapsed'] == last:
            continue
        last=s['elapsed']
        samples.append([round(last,3),*map(lambda z:round(z,4),s['pose']),round(s.get('coverage',0),6),len(s['fires']),s['phase']])
        if s['result'] or s['state'] in ('blocked','error','stopped'):
            break
    print('SAMPLES',json.dumps(samples),flush=True)
    print('FINAL',json.dumps(s['result'],ensure_ascii=False),flush=True)
    result=s['result']
    assert s['state']=='safe' and result['success']
    assert not result['actual_danger'] and result['collisions']==0
    assert not result['missed_fires'] and result['coverage']==100.
    assert math.dist(s['pose'][:2], (0.,14.5)) < .15
    p.wait(lambda s:s['velocity']==[0.,0.])


if __name__=='__main__':
    main(field_case,ORIGIN)

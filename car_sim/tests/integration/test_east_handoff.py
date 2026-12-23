#!/usr/bin/env python3
"""Isolated headless Gazebo regression for a moving fire handoff at the east racks."""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import uuid

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'tools'))
from check_drill import Probe, rclpy


def replay(probe, baseline):
    def wait(condition, seconds=15):
        probe.wait(condition, seconds)

    wait(lambda s: s['sim'] and probe.pub.get_subscription_count(), 35)
    assert not probe.info['board'] and probe.info['source'] == 'pc'
    assert math.dist(probe.info['pose'][:2], (3.80547, -9.20)) < .05
    probe.send('speed', value=2.)
    wait(lambda s: s['speed'] == 2.)
    probe.send('select', point=[3.85, 1.80])
    wait(lambda s: s['state'] == 'waiting')
    probe.send('start')
    wait(lambda s: s['state'] == 'running' and s['pose'][1] > -9.12)
    probe.send('ignite', points=[[3.73, -3.17]], config={'auto':True, 'alarm':False, 'radius':1.2, 'strategy':'direct'})
    wait(lambda s: s['state']=='escaping', 24)
    s = probe.info
    print('HEAD', s['pose'], s['path'][:3], flush=True)
    if '--restart' in sys.argv:
        probe.send('stop')
        wait(lambda s: s['state']=='stopped' and s['velocity']==[0.,0.])
        for _ in range(12):
            probe.send('stop')
        hold_until = time.monotonic()+1.5
        wait(lambda s: time.monotonic()>hold_until)
        assert probe.info['state']=='stopped' and not probe.info['path'] and probe.info['fires']
        print('HELD', probe.info['pose'], probe.info['velocity'])
        probe.send('start')
        wait(lambda s:s['state']=='escaping' and s['goal']==[0.,14.5])
        print('RESTARTED',probe.info['path'][:2])
    start = time.monotonic()
    trace = []
    snapshot = False
    while time.monotonic()-start < (18 if baseline else 168):
        rclpy.spin_once(probe.node, timeout_sec=.15)
        s = probe.info
        dt = time.monotonic()-start
        trace.append([round(dt,3), *s['pose'], *s['velocity']])
        if not snapshot and dt >= 10:
            print('10s', s['pose'], 'remaining', s['remaining'], 'replans', s['replans'], flush=True)
            snapshot = True
        if s['state'] in ('safe','blocked','stopped','error'):
            break
    print('FINAL', s['state'], s['pose'], s['result'], 'samples',len(trace),flush=True)
    print('TRACE',json.dumps(trace),flush=True)
    if not baseline:
        assert s['state']=='safe' and s['result']['success'] and not s['result']['danger']
        assert s['result']['collisions']==0
        wait(lambda x: x['velocity']==[0.,0.])


def main(run=replay, spawn=(3.80547, -9.20, 1.5707963)):
    # Never connect a replay to the desktop's domain 103 or its transport partition.
    if os.environ.get('ROS_DOMAIN_ID') not in ('116','117') or not os.environ.get('GZ_PARTITION','').startswith('east_test_'):
        raise SystemExit('Run only with isolated ROS_DOMAIN_ID=116/117 and GZ_PARTITION=east_test_<unique>')
    assert 'CAR_WS' not in os.environ
    os.environ['GZ_PARTITION'] += uuid.uuid4().hex
    os.environ['ATK_SERIAL_PORT']='NONE'
    with tempfile.TemporaryDirectory() as temp:
        os.environ['HOME']=temp
        os.environ.pop('DISPLAY',None)
        os.environ.pop('ATK_FIRE_CONFIG',None)
        world = Path(__file__).resolve().parents[2]/'worlds/warehouse.sdf'
        args=['ros2','launch','car_sim','sim.launch.py','use_serial:=false','external_console:=true',
              'scene:=warehouse',f'spawn_x:={spawn[0]}',f'spawn_y:={spawn[1]}',f'spawn_yaw:={spawn[2]}',
              f'gz_args:=-s -r -v 1 {world}']
        rclpy.init(args=[])
        probe=Probe()
        with open(Path(temp)/'sim.log','w+') as out:
            server=subprocess.Popen(args, start_new_session=True,stdout=out,stderr=subprocess.STDOUT)
            try:
                run(probe,'--baseline' in sys.argv)
            except BaseException:
                out.seek(0); print(out.read()[-2300:]);raise
            finally:
                probe.node.destroy_node();rclpy.shutdown()
                if server.poll() is None:
                    os.killpg(server.pid,signal.SIGINT)
                    try:server.wait(timeout=12)
                    except subprocess.TimeoutExpired:
                        os.killpg(server.pid,signal.SIGKILL);server.wait()

if __name__=='__main__':main()

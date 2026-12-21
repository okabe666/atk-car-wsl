#!/usr/bin/env python3
"""Explicitly invoked WSL simulation exercise. Never flashes a device."""
import json
import os
import sys
import time

sys.path.extend(p for p in os.environ['PYTHONPATH'].split(':') if p.startswith('/opt/ros/'))
import rclpy
from std_msgs.msg import String


class Probe:
    def __init__(self):
        self.node = rclpy.create_node('atk_acceptance')
        self.pub = self.node.create_publisher(String, '/drill/command', 10)
        self.node.create_subscription(String, '/drill/status', self.update, 10)
        self.info = None
        self.last = None

    def update(self, msg):
        self.info = json.loads(msg.data)
        s = self.info
        key = s['state'], s['notice'], s['fires'], s['source'], s['locked'], s['muted'], s['scene']
        if key != self.last:
            print(key, s['goal'], s['result'], flush=True)
            self.last = key

    def wait(self, test, seconds=10):
        deadline = time.monotonic()+seconds
        while time.monotonic()<deadline:
            rclpy.spin_once(self.node, timeout_sec=.2)
            if self.info and test(self.info):
                return
        raise RuntimeError('Timeout: '+str(self.info))

    def send(self, action, **kw):
        self.pub.publish(String(data=json.dumps(dict(action=action, **kw))))
        time.sleep(.1)

    def run(self, scenario):
        self.wait(lambda s:s['sim'] and self.pub.get_subscription_count()>0)
        if scenario == 'status':
            print(json.dumps(self.info, ensure_ascii=False))
            return
        if scenario.startswith('{'):
            self.send(**json.loads(scenario))
            until = time.monotonic()+1.4
            self.wait(lambda s:time.monotonic()>=until, 4)
            print(json.dumps(self.info, ensure_ascii=False))
            return
        if scenario=='escape':
            self.wait(lambda s:s['state'] in ('safe','blocked','error'), 200)
            assert self.info['state']=='safe' and self.info['result']['success'] and not self.info['result']['danger']
            return
        assert self.info['source']=='pc' and not self.info['board'], 'PC-only exercise; use car.cmd pc'
        if scenario in ('multi','blocked','interrupt'):
            self.send('home')
            self.wait(lambda s:'已复位' in s['notice'] and math.hypot(*s['pose'][:2]) < .08)
            self.send('speed', value=2.0)
            self.wait(lambda s:s['speed']==2.0)
        if scenario=='multi':
            self.send('arm', config=dict(minimum=2, maximum=2, count=3, auto=False, spread=True, alarm=False))
            self.wait(lambda s:s['countdown'] is not None)
            self.wait(lambda s:s['fires'] and s['state']=='fire', 420)  # only discovered fires are telemetered
            self.wait(lambda s:all(f[2]>1.2 for f in s['fires']), 20)
            self.send('emergency')
            self.wait(lambda s:s['locked'])
            self.send('unlock')
            self.wait(lambda s:not s['locked'])
            self.send('clear_fire')
            self.wait(lambda s:not s['fires'] and s['state']=='idle', 20)
        elif scenario=='blocked':
            self.send('ignite', points=[[0.36,9.9]], config=dict(alarm=False))
            self.wait(lambda s:s['pending_fire'] and not s['fires'], 12)
            self.wait(lambda s:s['state']=='blocked', 100)
            self.send('clear_fire')
            self.wait(lambda s:not s['fires'] and s['state']=='idle', 15)
        elif scenario=='interrupt':
            self.send('patrol')
            self.wait(lambda s:s['state']=='patrol')
            self.send('pause')
            self.wait(lambda s:s['state']=='paused')
            self.send('resume')
            self.wait(lambda s:s['state']=='patrol')
            self.send('ignite', points=[[.8,5.]], config=dict(alarm=False, strategy='direct'))
            self.wait(lambda s:s['pending_fire'] and not s['fires'], 8)
            self.wait(lambda s:s['state']=='escaping' and s['goal']==[0,14.5], 20)
            print('Escape path:',self.info['path'])
        else:
            raise ValueError(scenario)
        print('PASS',scenario)


if __name__ == '__main__':
    rclpy.init(args=[])
    test = Probe()
    try:
        test.run(sys.argv[1])
    finally:
        test.node.destroy_node()
        rclpy.shutdown()

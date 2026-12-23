#!/usr/bin/env python3
"""Isolated ROS replay: actual controller, IMU filter and mux, synthetic inputs only."""
import math
import os
from pathlib import Path
import sys
import time

os.environ['ROS_DOMAIN_ID'] = '114'
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
os.environ.pop('CAR_WS', None)
os.environ.pop('ATK_FIRE_CONFIG', None)
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'scripts'))
sys.path.extend(p for p in os.environ.get('PYTHONPATH','').split(':') if p.startswith('/opt/ros/'))
import rclpy
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import Imu
from geometry_msgs.msg import PoseStamped, Twist
from std_msgs.msg import String
from imu_control import ImuControl
from cmd_mux import CmdMux
from fire_sim import Controller


def exercise(scene):
    cfg = Path(__file__).resolve().parents[2] / 'config/imu_control.yaml'
    rclpy.init(args=['--ros-args','--params-file',str(cfg),'-p',f'scene:={scene}',
                      '-p','real_board:=true','-p','use_serial:=true','-p','out_topic:=/cmd_vel_imu'])
    ctl, filt, mux = Controller(), ImuControl(), CmdMux()
    # No Gazebo in this test. Disable ignition and isolate the scene's drive phase.
    if scene == 'fire':
        ctl.on_ready = False
        ctl.scene = 'fire'
        ctl.patrolling = True
        ctl.state = 'patrol'
    assert ctl.track == (scene in ('oval','race'))
    assert (filt.deadzone, filt.full_scale) == (9., 40.)
    ex = SingleThreadedExecutor()
    probe = rclpy.create_node('imu_replay')
    for n in (ctl, filt, mux, probe): ex.add_node(n)
    feed = probe.create_publisher(Imu, '/imu', 20)
    rx = probe.create_publisher(String, '/drill/rx', 10)
    poses = probe.create_publisher(PoseStamped, '/model/car/pose', 10)
    cmds = []
    probe.create_subscription(Twist, '/cmd_vel',lambda m:cmds.append((m.linear.x, m.angular.z)),10)

    def run(t, pitch=0, roll=0, drop=False):
        start=time.monotonic();next_t=start
        while time.monotonic()-start<t:
            if time.monotonic()>=next_t:
                next_t+=.02
                pos=PoseStamped();pos.pose.orientation.w=1.;poses.publish(pos)
                if not drop:
                    m=Imu(); a=m.linear_acceleration
                    a.x=9.81*math.sin(math.radians(pitch));a.y=-9.81*math.sin(math.radians(roll))
                    a.z=9.81*math.cos(math.radians(pitch+roll));feed.publish(m)
                if int((next_t-start)*50)%10==1:
                    rx.publish(String(data='@READY DRILL2'));rx.publish(String(data='@MAP '+ctl.version))
            ex.spin_once(timeout_sec=.003)
        return cmds[-1]
    try:
        run(.8);assert ctl.proxy and mux.mode=='stop'
        rx.publish(String(data='@CMD mode imu'));run(1.4)
        assert ctl.mode==mux.mode=='imu' and ctl.zero_token
        assert run(1.2, pitch=-8)==(0.,0.)
        v,w=run(1.7,pitch=-23);assert 0.03<v<.28 and w==0., (v,w)
        rx.publish(String(data='@CMD mode auto'));run(.35,pitch=-23);assert ctl.mode==mux.mode=='imu'
        v2,w2=run(2.2,roll=25);assert w2<-.15, (v2,w2)
        assert run(.85,drop=True)==(0.,0.) and ctl.mode==mux.mode=='stop'
        assert run(.4,pitch=30)==(0.,0.)
        print('REPLAY PASS',scene,'8deg=0, 23deg=',round(v,3),'turn=',round(w2,3),'loss=stop',flush=True)
    finally:
        ctl.worker.shutdown(wait=True,cancel_futures=True)
        ex.shutdown()
        for n in (probe,ctl,filt,mux):n.destroy_node()
        rclpy.shutdown()

if __name__=='__main__':
    for name in ['warehouse','oval','race','fire']:
        exercise(name)

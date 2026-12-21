#!/usr/bin/env python3
"""视角控制：/view_mode (first|third) -> Gazebo 用户相机.

第一视角：相机放在车体中心，注视车头前方 5 m 的 lookahead link。
第三视角：Gazebo 默认的跟车视角。
"""
import os
import shutil
import subprocess
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

GZ = shutil.which('gz') or '/opt/ros/jazzy/opt/gz_tools_vendor/bin/gz'
LOOKAHEAD = 'car::lookahead'

FIRST_MSG = (
    "track_mode: 4, "
    "follow_target: {name: 'car'}, "
    "follow_offset: {x: 0.0, y: 0.0, z: 0.04}, "
    "track_target: {name: '%s'}, "
    "track_offset: {x: 0.0, y: 0.0, z: 0.0}, "
    "follow_pgain: 1.0, track_pgain: 1.0"
) % LOOKAHEAD

# Second view: fixed top-down map camera.  TRACK mode keeps the camera
# position fixed while it looks at the static map anchor; move_to/pose places
# the camera high above the course.  This also switches cleanly back and
# forth with the first-person FOLLOW_LOOK_AT mode (the GUI does not always
# accept a FOLLOW target change while already following the car).
MAP_MSG = (
    "track_mode: 1, "
    "track_target: {name: 'map_anchor'}, "
    "track_offset: {x: 0.0, y: 0.0, z: 0.0}, "
    "track_pgain: 1.0"
)
MAP_ORI = "orientation { x: -0.4973616 y: 0.4973616 z: 0.5026246 w: 0.5026246 }"

FIRST_CMD = [
    GZ, 'topic', '-t', '/gui/track',
    '-m', 'gz.msgs.CameraTrack',
    '-p', FIRST_MSG,
]


class ViewControl(Node):
    def __init__(self):
        super().__init__('view_control')
        self.declare_parameter('scene', 'oval')
        self.scene = str(self.get_parameter('scene').value)
        if self.scene == 'race':
            self.map_height = 9.5
        elif self.scene in ('warehouse', 'fire'):
            self.map_height = 30.0
        else:
            self.map_height = 7.5
        self.mode = 'overview'
        self.applied = None
        self.last_try = 0.0
        self.start_time = time.monotonic()
        self.create_subscription(String, '/view_mode', self.on_view, 10)
        self.create_timer(1.0, self.timer_cb)
        self.get_logger().info('view_control ready: first / global map (%s)' % self.scene)

    def on_view(self, msg):
        mode = msg.data.strip()
        if mode == 'overview':
            self.mode = 'overview'
            self.applied = None
            self.apply()
            return
        if mode in ('first', 'third') and mode != self.mode:
            self.mode = mode
            self.applied = None
            self.get_logger().info('视角切换：%s' % mode)
            self.apply()

    def timer_cb(self):
        if self.applied != self.mode:
            # The car model is spawned shortly after launch; applying the
            # initial third-person view before that silently fails.
            if self.applied is None and time.monotonic() - self.start_time < 5.0:
                return
            self.apply()

    def apply(self):
        now = time.monotonic()
        if now - self.last_try < 1.0:
            return
        self.last_try = now
        try:
            if self.mode in ('first', 'third'):
                follow = ("track_mode: 4, follow_target: {name: 'car'}, "
                          "follow_offset: {x: -2.6, y: 0, z: 1.8}, "
                          "track_target: {name: 'car'}, follow_pgain: 0.8, track_pgain: 0.8")
                cmd = FIRST_CMD if self.mode == 'first' else FIRST_CMD[:-1] + [follow]
                p = subprocess.run(
                    cmd, capture_output=True, text=True, timeout=5,
                    env=os.environ.copy())
                if p.returncode != 0:
                    self.get_logger().warn(
                        'camera follow failed: %s' % (p.stderr or p.stdout).strip()[:160])
                    return
            else:
                p = subprocess.run(
                    [GZ, 'topic', '-t', '/gui/track',
                     '-m', 'gz.msgs.CameraTrack', '-p', MAP_MSG],
                    capture_output=True, text=True, timeout=5,
                    env=os.environ.copy())
                if p.returncode != 0:
                    self.get_logger().warn(
                        'map track failed: %s' % (p.stderr or p.stdout).strip()[:160])
                    return
                # The room spans Y=-10.56..15.28. Keep the same near-vertical
                # orientation as the other scenes but centre on the map anchor.
                warehouse = self.scene in ('warehouse', 'fire')
                height = self.map_height + 0.1
                camera_y = 2.5 - self.map_height * 0.01053 if warehouse else -0.1
                req = ('pose { position { x: 0.0 y: %.3f z: %.2f } %s }'
                       % (camera_y, height, MAP_ORI))
                p2 = subprocess.run(
                    [GZ, 'service', '-s', '/gui/move_to/pose',
                     '--reqtype', 'gz.msgs.GUICamera',
                     '--reptype', 'gz.msgs.Boolean',
                     '--timeout', '3000', '--req', req],
                    capture_output=True, text=True, timeout=5,
                    env=os.environ.copy())
                if p2.returncode != 0:
                    self.get_logger().warn(
                        'map pose failed: %s' % (p2.stderr or p2.stdout).strip()[:160])
                    return
            self.applied = self.mode
            self.get_logger().info('视角已设置：%s' % self.mode)
        except Exception as exc:
            self.get_logger().warn('视角设置异常：%r' % (exc,))


def main():
    rclpy.init()
    node = ViewControl()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

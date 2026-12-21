#!/usr/bin/env python3
"""Single task owner for the ATK console, real board, navigation and live fire drills."""
import hashlib
import json
import math
import os
import random
import subprocess
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, Twist, Vector3Stamped
from sensor_msgs.msg import Imu
from nav_msgs.msg import Path as Route
from rclpy.node import Node
from ros_gz_interfaces.msg import Contacts
from std_msgs.msg import Bool, Float32, String

from drill_rules import DEFAULTS, EXIT, board_target, choose_fires, compact_path, point, settings
from fire_marker import FireMarkers
from route_grid import RouteGrid
from patrol import Patrol
from observation import Observer, Trace

now = time.monotonic
SCENES = ('warehouse', 'fire', 'oval', 'race')
TRACKS = ('oval', 'race')
ACTIVE = ('running', 'escaping', 'patrol')


def set_pose(world, pos):
    x, y, yaw = pos
    z = 0.187 if world == 'default' and y < 10.4 else 0.155
    msg = (f'name:"car", position {{x:{x} y:{y} z:{z}}}, '
           f'orientation {{z:{math.sin(yaw/2)} w:{math.cos(yaw/2)}}}')
    result = subprocess.run(['gz', 'service', '-s', f'/world/{world}/set_pose',
                             '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
                             '--timeout', '3000', '--req', msg], text=True, capture_output=True, timeout=6)
    if result.returncode or 'data: true' not in result.stdout:
        raise RuntimeError('Gazebo 未确认复位')


class Controller(Node):
    def __init__(self):
        super().__init__('drill_controller')
        scene = self.declare_parameter('scene', 'warehouse').value
        self.serial = self.declare_parameter('use_serial', False).value
        self.track = scene in TRACKS
        self.scene = scene if self.track else 'warehouse'
        self.on_ready = scene == 'fire'
        self.port = os.getenv('ATK_SERIAL_PORT', 'NONE')
        self.source = 'proxy' if self.serial else 'pc'
        pgm = Path(get_package_share_directory('car_sim')) / 'config/warehouse_map.pgm'
        self.grid = RouteGrid(pgm)
        if scene == 'race':
            last = (pgm.parent / 'race_path.txt').read_text().strip().splitlines()[-1]
            self.finish = tuple(map(float, last.split()[:2]))
        self.version = hashlib.sha256(pgm.read_bytes()).hexdigest()[:16]
        self.patrol = None if self.track else Patrol(self.grid)
        self.observer = Observer(self.patrol)
        self.patrolling = False
        self.visit = self.laps = 0
        self.visited = []
        self.dwell_until = None
        self.trace = Trace()
        self.markers = FireMarkers()
        self.placement = None
        self.last_patrol_frame = -100.0
        self.scene_config = json.loads(os.getenv('ATK_FIRE_CONFIG', '{}'))
        self.worker = ThreadPoolExecutor(max_workers=1)
        self.job = None
        self.pending = None
        self.seq = random.randint(100, 30000)
        self.last_probe = self.last_ready = self.last_link = self.last_status = -100.0
        self.board_map = None
        self.pose = self.goal = None
        self.last_pose = self.contact_time = self.last_hit = -100.0
        self.route = []
        self.state = 'idle'
        self.notice = '等待 Gazebo 车模'
        self.speed = 1.0
        self.view = 'overview'
        self.velocity = (0.0, 0.0)
        self.last_imu = -100.0
        self.tilt = [0.0, 0.0]
        self.zero_token = None
        self.zero_deadline = 0.0
        self.pub_zero = self.create_publisher(String, '/imu/zero', 5)
        self.create_subscription(Imu, '/imu', self.imu_frame, 5)
        self.create_subscription(Vector3Stamped, '/imu/angles', self.angles, 5)
        self.create_subscription(String, '/imu/zero_result', self.zero_result, 5)
        self.locked = self.muted = self.alarm = False
        self.mode = 'stop'
        self.fires = []
        self.count_at = self.grow_at = self.started = None
        self.cfg = DEFAULTS.copy()
        self.result = None
        self.travelled = self.elapsed = self.remaining = 0.0
        self.replans = self.hits = self.retries = 0
        self.danger = self.was_online = self.initialized = False
        self.tx = self.create_publisher(String, '/drill/tx', 50)
        self.status = self.create_publisher(String, '/drill/status', 5)
        self.pub_mode = self.create_publisher(String, '/control_mode', 10)
        self.pub_view = self.create_publisher(String, '/view_mode', 10)
        self.pub_speed = self.create_publisher(Float32, '/speed_scale', 10)
        self.pub_path = self.create_publisher(Route, '/warehouse_path', 10)
        self.pub_alarm = self.create_publisher(Bool, '/fire_detected', 10)
        self.create_subscription(String, '/drill/command', self.command, 20)
        self.create_subscription(String, '/drill/rx', self.receive, 50)
        self.create_subscription(PoseStamped, '/model/car/pose', self.position, 5)
        self.create_subscription(Twist, '/cmd_vel', self.motion, 5)
        self.create_subscription(Bool, '/nav_finished', self.finished, 10)
        self.create_subscription(Contacts, '/drill/contacts', self.contacts, 10)
        self.create_timer(0.15, self.tick)
        self.get_logger().info(f'控制器就绪 {self.scene} / 地图 {self.version}')

    @property
    def live(self):
        return self.pose is not None and now()-self.last_pose < 1.8

    @property
    def online(self):
        return self.serial and now()-self.last_link < 6.5

    @property
    def proxy(self):
        return self.online and now()-self.last_ready < 6.5 and self.board_map == self.version

    def say(self, text):
        self.notice = text
        self.get_logger().info(text)

    def send(self, line):
        if self.serial:
            self.tx.publish(String(data=line))

    def transition(self, state, notice):
        self.state = state
        self.say(notice)
        self.send('#STATE ' + ('waiting' if state == 'switching' else state))

    def control(self, mode):
        self.mode = mode
        self.pub_mode.publish(String(data=mode))

    def imu_frame(self, msg):
        self.last_imu = now()

    def angles(self, msg):
        self.tilt = [round(msg.vector.y, 1), round(msg.vector.x, 1)]

    def zero_result(self, msg):
        status, _, token = msg.data.partition(' ')
        if not self.zero_token or token != self.zero_token:
            return
        if status == 'ready' and self.zero_deadline and self.live and self.online and not self.locked and not self.fires and now()-self.last_imu < .5:
            self.zero_deadline = 0.0
            self.control('imu')
            self.heartbeat()
            self.say('体感驾驶已接管，倾斜传感器即可驾驶')
        else:
            self.stop('倾角过大或数据异常，已退出体感')

    def motion(self, msg):
        self.velocity = msg.linear.x, msg.angular.z

    def position(self, msg):
        p, q = msg.pose.position, msg.pose.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        if self.started and not self.result and self.pose:
            self.travelled += math.hypot(p.x-self.pose[0], p.y-self.pose[1])
            if any(math.hypot(p.x-x, p.y-y) < r for x, y, r in self.fires):
                self.danger = True
        if self.state != 'switching' and not (self.job and self.job['kind'] in ('reset', 'restart')):
            self.trace.append((p.x, p.y))
        self.pose = (p.x, p.y, yaw)
        self.last_pose = now()

    def contacts(self, msg):
        self.contact_time = now()
        if not self.started or self.result:
            return
        for c in msg.contacts:
            names = (c.collision1.name + ' ' + c.collision2.name).lower()
            if 'ground' in names or 'floor' in names:
                continue
            if now()-self.last_hit > 0.6:
                self.hits += 1
            self.last_hit = now()
            break

    def heartbeat(self):
        coords = ''
        if self.live and not (self.job and self.job['kind'] in ('reset','restart')):
            x,y = self.pose[:2]
            coords = f' carx={round(x*100)} cary={round(y*100)}'
        self.send(f'#S mode={self.mode} speed={self.speed:.1f} view={self.view if self.view != "overview" else "third"} scene={self.scene} '
                  f'fire={int(self.alarm)}{coords}')
        self.last_status = now()

    def clear_trace(self):
        self.trace.samples.clear()
        self.send('#TRACE CLEAR')

    def patrol_frame(self):
        n = len(self.patrol.points) if self.patrolling else 0
        self.send(f'#PATROL {self.visit if n else 0} {n} {self.laps}')
        self.last_patrol_frame = now()

    def forget_patrol(self):
        self.patrolling = False
        self.visit = self.laps = 0
        self.visited.clear()
        self.dwell_until = None
        self.patrol_frame()

    def start_patrol(self, config=None):
        if self.track or self.fires or self.locked or self.job or not self.live:
            raise ValueError('请先进入仓库并解除已发现的火警')
        if self.state in ACTIVE or self.zero_token:
            raise ValueError('请先停止当前任务')
        if config is not None:
            self.cfg = settings(config)
            self.count_at = now() + random.randint(self.cfg['minimum'], self.cfg['maximum'])
        if not self.patrolling:
            self.forget_patrol()
        self.scene = 'fire'
        self.patrolling = True
        self.retries = 0
        self.dwell_until = None
        self.heartbeat()
        self.patrol_frame()
        self.next_station()

    def next_station(self):
        if self.visit == len(self.patrol.points):
            self.visit = 0
            self.visited.clear()
        self.navigate(self.patrol.points[self.visit])

    def station_arrived(self):
        target = self.patrol.points[self.visit]
        error = math.dist(self.pose[:2], target)
        if error > .15:
            self.stop('巡检点未实际到达，保留进度')
            return
        self.visited.append(self.visit)
        self.visit += 1
        self.route, self.goal, self.remaining = [], None, 0.0
        self.retries = 0
        self.send('#GOAL CLEAR')
        self.say(f'实到 {self.visit}/{len(self.patrol.points)} · {self.patrol.labels[self.visit-1]}，误差 {error:.3f} m')
        if self.visit == len(self.patrol.points):
            self.laps += 1
            record = dict(lap=self.laps, visited=self.visited[:], missed=sorted(set(range(len(self.patrol.points))) - set(self.visited)))
            self.get_logger().info('完整巡检圈 ' + json.dumps(record))
            with (Path.home() / 'patrol-results.jsonl').open('a', encoding='utf8') as f:
                print(json.dumps(record), file=f)
            if not (self.observer.pending or self.count_at or self.placement):
                self.transition('arrived', f'完成第 {self.laps} 圈，所有巡检点已到达')
                self.patrol_frame()
                return
        self.patrol_frame()
        self.dwell_until = now() + .65

    def fire_frame(self):
        values = [str(round(100*v)) for f in self.fires for v in f]
        return ' '.join(['#FIRE', str(len(self.fires)), *values])

    def path_frame(self):
        pts = compact_path(self.route)
        values = [str(round(100*v)) for p in pts for v in p]
        return ' '.join(['#PATH', str(len(pts)), *values])

    def send_goal(self):
        if self.goal:
            self.send('#GOAL %d %d' % tuple(round(v*100) for v in self.goal))

    def sync(self):
        self.heartbeat()
        self.patrol_frame()
        self.send(self.fire_frame())
        self.send(f'#MUTE {int(self.muted)}')
        self.send_goal()
        if self.route and self.state in ACTIVE + ('paused',):
            self.send(self.path_frame())
        self.send('#STATE ' + self.state)

    def receive(self, msg):
        parts = msg.data.split()
        if len(parts) < 2:
            return
        tag = parts[0]
        if tag == '@MAP':
            self.last_link = now()
            value = parts[1].lower()
            if self.board_map != value:
                self.get_logger().info(f'地图核验：板端={value} WSL={self.version}')
            self.board_map = value
            return
        if tag == '@READY' and parts[1] == 'DRILL2':
            self.last_ready = self.last_link = now()
            return
        try:
            if tag == '@UI':
                if not self.pending or len(parts) < 3 or parts[1] != str(self.pending[0]):
                    return
                _, expected, data, _ = self.pending
                self.pending = None
                if parts[2] != 'OK' or ' '.join(parts[3:]) != expected:
                    self.say('实板拒绝或回执不一致：' + ' '.join(parts[3:]))
                    return
                self.last_link = now()
                self.execute(data)
            elif tag == '@CMD':
                self.last_link = now()
                op, args = parts[1], parts[2:]
                if op == 'mode' and args:
                    op = {'auto':'start', 'imu':'imu', 'stop':'stop'}.get(args[0], '')
                if op == 'nav_cancel':
                    op = 'stop'
                if op not in ('stop','emergency','mute') and (self.source == 'pc' or self.locked):
                    self.say('当前为 PC 调试或紧停锁定，未接管实板动作')
                    return
                if op not in ('goal','home','scene','speed','view','stop','emergency','mute','start','imu','pause','resume','patrol','clear_trace'):
                    return
                data = {'action':op}
                if op == 'goal':
                    self.check_map()
                    data['point'] = [int(args[0])/100, int(args[1])/100]
                    data['action'] = 'board_goal'
                elif op in ('scene','view','speed','mute'):
                    data['value'] = (args[0]=='1' if op=='mute' else args[0])
                self.pending = None
                self.execute(data)
        except (ValueError, IndexError, KeyError, TypeError) as exc:
            self.say(f'板端操作未执行：{exc}')
            self.send('#STATE ' + self.state if self.state != 'switching' else '#STATE waiting')

    def check_map(self):
        if not self.online or self.board_map != self.version:
            raise ValueError('实板地图未确认或版本不同')

    def command(self, msg):
        try:
            data = json.loads(msg.data)
            op = data['action']
            if op == 'clear_trace':
                self.clear_trace()
                return
            if op in ('emergency','stop','clear_fire'):
                self.pending = None
                self.execute(data)
                return
            if op == 'cancel' and self.job and self.job['kind']=='preview':
                self.job['halt'] = True
                self.clear_route()
                self.transition('idle', '已取消选择')
                return
            if self.pending:
                raise ValueError('等待实板确认，请勿重复操作')
            if self.locked and op not in ('unlock','mute','dismiss','view'):
                raise ValueError('急停已锁定，请先解锁')
            if self.state == 'switching':
                raise ValueError('正在切换场景')
            if op in ('source','unlock','dismiss','retry','ignite','arm','select','cancel','debug_start'):
                self.execute(data)
                return
            if op not in ('start','pause','resume','home','scene','speed','view','mute','imu','patrol'):
                raise ValueError('未知操作')
            if self.source == 'board' and op not in ('mute','view','imu'):
                raise ValueError('请使用实板操作，或选择实板代操作')
            if self.source != 'proxy' or (op=='view' and data.get('value')=='overview'):
                self.execute(data)
                return
            if not self.proxy:
                raise ValueError('未获得实板代操作握手，可切换 PC 调试')
            # Only execute after the board echoes both sequence and semantic payload.
            value = data.get('value')
            if op == 'imu' and (self.fires or not self.live or now()-self.last_imu >= .5):
                raise ValueError('体感不可用：火警或姿态离线')
            if op == 'start' and self.scene == 'race' and self.live and math.dist(self.pose[:2],self.finish) < .18:
                raise ValueError('已到赛车终点，先点复位再出发')
            if op == 'start' and not self.track and not self.fires and not self.patrolling:
                if self.goal is None or not self.route:
                    raise ValueError('请先选定目标')
                payload = 'goal %d %d' % tuple(round(v*100) for v in self.goal)
            elif op == 'speed' and float(value) in (.5, 1., 1.5, 2.):
                payload = f'speed {float(value):.1f}'
            elif op == 'view' and value in ('first','third'):
                payload = 'view '+value
            elif op == 'scene' and value in SCENES:
                payload = 'scene '+value
            elif op == 'mute' and isinstance(value, bool):
                payload = f'mute {int(value)}'
            elif op in ('start','pause','resume','home','patrol','imu'):
                payload = 'resume' if op == 'start' and self.fires else op
            else:
                raise ValueError('操作参数无效')
            if (self.fires or self.job) and op in ('home','scene'):
                if op == 'scene' and value == 'warehouse':
                    self.forget_patrol()
                    self.clear_drill()
                    return
                raise ValueError('请先解除演练')
            self.seq = self.seq % 60000 + 1
            self.pending = self.seq, payload, data, now()+2.8
            self.send(f'#UI {self.seq} {payload}')
            self.say('等待实板确认：' + op)
        except (ValueError, KeyError, TypeError, IndexError) as exc:
            self.say(str(exc))

    def clear_route(self):
        self.zero_token = None
        self.zero_deadline = 0.0
        self.control('stop')
        self.pub_path.publish(Route())
        self.route = []
        self.goal = None
        self.remaining = 0.0
        self.send('#GOAL CLEAR')

    def stop(self, text='已停车，任务已取消', emergency=False):
        # Holding Space must not flood the serial writer with CLEAR / STATE.
        # An emergency upgrade, a fresh task or a pending start still wins.
        if (self.state == 'stopped' and self.mode == 'stop' and not self.route
                and self.goal is None and not self.zero_token and not self.pending
                and self.count_at is None and self.grow_at is None and not self.on_ready
                and (not self.job or self.job.get('halt')) and (not emergency or self.locked)):
            return
        self.locked = self.locked or emergency
        self.on_ready = False
        self.dwell_until = None
        self.grow_at = None
        self.count_at = None
        self.pending = None
        self.clear_route()
        if self.job:
            self.job['halt'] = True
        self.transition('stopped', text)

    def select(self, target):
        if self.track or self.fires or self.state in ACTIVE + ('paused',) or self.source == 'board':
            raise ValueError('当前状态不允许电脑选点')
        if self.source == 'proxy':
            self.check_map()
            target = board_target(self.grid, target)
        self.navigate(target, preview=True)

    def navigate(self, target, preview=False):
        if not self.live or self.locked:
            raise ValueError('请确认仿真定位及急停状态')
        self.clear_route()
        self.goal = target
        self.transition('planning', '正在规划')
        self.schedule('preview' if preview else 'route', self.grid.plan,
                      self.pose[:2], target, tuple(self.fires))

    def handoff(self, route):
        # Planning is asynchronous. A 2x car can coast several cm while
        # the planner works. Recheck the connector without skipping any bend.
        if not self.live or self.locked:
            self.stop('定位失效或已锁定，未启动新路线')
            return
        pos = self.pose[:2]
        drift = math.dist(pos, route[0])
        updated = [pos, *route[1:]]
        if drift < .35 and self.grid.path_clear(updated, self.fires):
            if drift > .035:
                self.get_logger().info(f'起点更新 {drift:.3f} m，首段已通过净空检查')
            self.drive(updated)
        elif self.retries < 2:
            self.retries += 1
            self.replans += 1
            self.navigate(self.goal)
            self.say(f'起点变化，重新检查安全通道 {self.retries}/2')
        else:
            self.stop('起点附近无法安全接入，已停车')
            self.transition('blocked', self.notice)
            if self.fires:
                self.report(False, self.notice)

    def drive(self, route):
        self.route = route
        self.goal = route[-1]
        msg = Route()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        for x, y in route:
            p = PoseStamped()
            p.header = msg.header
            p.pose.position.x, p.pose.position.y = float(x), float(y)
            p.pose.orientation.w = 1.0
            msg.poses.append(p)
        self.pub_path.publish(msg)
        self.send_goal()
        self.send(self.path_frame())
        self.control('auto')
        self.progress_at = now()
        self.remaining = self.best_remaining = sum(math.dist(a,b) for a,b in zip(route,route[1:]))
        self.turn_progress = 0.0
        self.progress_point = self.pose
        if self.fires:
            self.transition('escaping', '正在避险 · 前往安全室')
        elif self.patrolling:
            self.patrol_frame()
            self.transition('patrol', f'巡检 {self.visit+1}/{len(self.patrol.points)} · {self.patrol.labels[self.visit]}')
        else:
            self.transition('running', '导航中')

    def finished(self, msg):
        if not msg.data or self.state not in ACTIVE or not self.live:
            return
        if not self.track and (not self.goal or math.dist(self.pose[:2],self.goal) > .25):
            return  # delayed completion from a replaced path
        self.control('stop')
        if self.state == 'patrol':
            self.station_arrived()
            return
        self.send('#DONE')
        self.route = []
        self.goal = None
        self.remaining = 0.0
        if self.fires:
            self.alarm = False
            self.pub_alarm.publish(Bool(data=False))
            self.heartbeat()
            self.transition('safe', '已停入安全室，声光报警解除')
            self.report(True, '已停入安全室')
        else:
            self.transition('arrived', '已到达并停车，可以重新选点')

    def execute(self, data):
        op, v = data['action'], data.get('value')
        if op in ('stop','emergency'):
            self.stop('紧急停止 · 已锁定' if op=='emergency' else '已停止', op=='emergency')
            return
        if op == 'clear_trace':
            self.clear_trace()
            self.say('已清除实际行驶轨迹')
            return
        if op == 'clear_fire':
            if self.count_at and not self.fires and not self.started:
                self.count_at = None
                self.say('已取消起火倒计时')
                return
            self.clear_drill()
            return
        if op == 'unlock':
            self.locked = False
            self.say('已解除急停，旧任务不会自动恢复')
            return
        if op == 'mute':
            self.muted = bool(v)
            self.send(f'#MUTE {int(self.muted)}')
            if self.state not in ('stopped','blocked','error'):
                self.say('蜂鸣器已静音，保留报警' if v else '蜂鸣器已恢复')
            return
        if op == 'dismiss':
            if not self.result:
                return
            self.result = None
            if self.fires:
                self.clear_drill()
            return
        if op == 'view':
            if v not in ('first','third','overview'):
                raise ValueError('视角无效')
            self.view = v
            self.pub_view.publish(String(data=v))
            return
        if self.locked or self.state == 'switching':
            raise ValueError('急停或切换期间操作已锁定')
        if op == 'source':
            if v not in ('pc','board','proxy') or (v=='proxy' and not self.proxy):
                raise ValueError('实板离线、地图不同或固件不支持代操作')
            if self.state in ACTIVE + ('paused',) or self.fires or self.job or self.placement or self.zero_token:
                raise ValueError('请先停止任务再切换控制端')
            self.source = v
            self.clear_route()
            self.transition('idle', '控制端已切换')
            return
        if not self.live:
            raise ValueError('等待 Gazebo 车模定位')
        if op == 'speed' and float(v) in (.5, 1., 1.5, 2.):
            self.speed = float(v)
            self.pub_speed.publish(Float32(data=self.speed))
            self.say(f'速度 {self.speed:.1f}×')
            return
        if self.job:
            if op == 'imu' and self.job['kind'] in ('preview','route') and not self.fires:
                self.job = None
            else:
                raise ValueError('上一步正在执行，请稍候')
        if op in ('scene','debug_start','home') and (self.observer.pending or self.placement):
            if op=='scene' and v=='warehouse':
                self.forget_patrol()
                self.clear_drill()
                return
            raise ValueError('请先清除现场火点')
        if self.zero_token and op in ('start','resume','select','board_goal','debug_start','patrol'):
            raise ValueError('体感已接管，不用再点启动；自动驾驶前请先停止')
        if op == 'patrol':
            self.start_patrol()
        elif op == 'retry':
            self.clear_drill(retry=True)
        elif op == 'scene' and v in SCENES:
            if not self.track and v == 'warehouse':
                self.forget_patrol()
                self.clear_drill()
            elif not self.track and v == 'fire':
                if self.state in ACTIVE:
                    self.stop()
                self.start_patrol(data.get('config', {}))
            elif self.fires:
                raise ValueError('请先解除火灾')
            else:
                self.stop()
                self.transition('switching', '正在切换场景…')
                request = Path.home() / 'scene.request'
                tmp = request.with_suffix('.new')
                tmp.write_text(json.dumps(dict(scene=v, config=settings(data.get('config', {})) if v=='fire' else {})))
                tmp.replace(request)
        elif op in ('arm','ignite'):
            self.begin(data, op == 'arm')
        elif op == 'pause' and self.state in ACTIVE:
            self.control('stop')
            self.dwell_until = None
            self.transition('paused', '暂停中，继续时重新确认路线')
        elif op in ('start','resume'):
            if self.state in ACTIVE or (op=='resume' and self.state!='paused'):
                raise ValueError('当前任务不能重复启动')
            if self.track:
                if self.scene == 'race' and math.dist(self.pose[:2], self.finish) < .18:
                    raise ValueError('已到赛车终点，先点复位再出发')
                self.control('auto')
                self.transition('running','跑道自动驾驶')
            elif self.fires and self.state != 'safe':
                self.result = None
                self.retries = 0
                self.navigate(EXIT)
            elif self.patrolling and not self.fires:
                self.start_patrol()
            elif self.goal:
                self.retries = 0
                self.navigate(self.goal)
            else:
                raise ValueError('请先选择目标')
        elif self.fires:
            raise ValueError('演练中禁止普通导航，请先解除火灾')
        elif op == 'imu':
            self.dwell_until = None
            self.clear_route()
            if not self.serial or not self.online or now()-self.last_imu >= .5:
                raise ValueError('未收到真实六轴数据，保持停车')
            self.zero_token = str(time.monotonic_ns())
            self.zero_deadline = now()+8
            self.pub_zero.publish(String(data=self.zero_token))
            self.transition('waiting', '体感校准中 · 保持自然握姿静止一秒')
        elif op in ('home','debug_start'):
            if op=='debug_start' and (self.source!='pc' or self.track):
                raise ValueError('自选起点仅限 PC 仓库调试')
            dest = {'oval':(0,-2.6,0), 'race':(-4.8,-3.7,1.5707963)}.get(self.scene, (0,0,0))
            if op=='debug_start':
                xy = point(data['point'])
                if not self.grid.valid(xy):
                    raise ValueError('起点不可通行')
                dest = (*xy, 0)
            self.stop('复位中')
            if self.patrolling:
                self.forget_patrol()
                self.scene = 'warehouse'
            self.clear_trace()
            self.schedule('reset',set_pose,'arena' if self.track else 'default',dest)
        elif op == 'select':
            if self.patrolling:
                raise ValueError('先切回仓库导航，再选择普通目标')
            self.select(point(data['point']))
        elif op == 'cancel' and self.state not in ACTIVE + ('paused',):
            self.clear_route()
            self.transition('idle','已取消选择')
        elif op == 'board_goal' and not self.track:
            if self.patrolling:
                raise ValueError('先切回仓库导航，再选择普通目标')
            target = point(data['point'])
            if not self.grid.valid(target):
                raise ValueError('板端目标不在安全区')
            self.retries = 0
            self.navigate(target)
        else:
            raise ValueError('当前操作不可用')

    def begin(self, data, timed):
        if self.track or self.observer.world or self.placement or self.started:
            raise ValueError('请先进入仓库或解除上一场演练')
        cfg = settings(data.get('config', {}))
        origin = self.pose[:2]
        if origin[1] >= 12.4 and abs(origin[0]) < 2.2:
            raise ValueError('已在安全室，请先复位再起火')
        if data.get('points') is not None:
            choose_fires(self.grid, origin, cfg, data['points'])
        if not self.zero_token and self.state not in ACTIVE + ('paused',) and (not self.patrolling or self.state == 'arrived'):
            self.start_patrol()
        self.cfg = cfg
        if timed:
            self.count_at = now() + random.randint(cfg['minimum'],cfg['maximum'])
            self.say('已设置定时起火，发现火情后才报警')
            return
        self.count_at = None
        self.say('正在布置模拟火点，车载观测继续')
        self.placement = self.worker.submit(self.place, origin, cfg, data.get('points'), self.route[:])

    def place(self, origin, cfg, points, previous):
        fires = choose_fires(self.grid, origin, cfg, points, previous, observable=self.patrol.observable)
        self.markers.replace(fires)
        return fires

    def observe(self, t):
        if self.placement and self.placement.done():
            task, self.placement = self.placement, None
            try:
                self.observer.place(task.result())
            except Exception as exc:
                self.say('模拟火点创建失败：' + str(exc)[:120])
                return
            self.say('演练现场已有火情，车载传感器搜索中')
            self.get_logger().info('火点已生成（仅仿真记录）：' + repr(self.observer.world))
            self.ignition_time = t
        if not self.observer.pending or self.result or not self.live or self.locked:
            return
        if not self.observer.sample(self.pose[:2], self.last_pose):
            return
        first = not self.fires
        moving = self.state == 'escaping'
        paused = self.state == 'paused'
        stopped = self.state == 'stopped' or paused
        if self.job:
            self.job['halt'] = True
            self.job = None  # pending grid searches cannot publish a route themselves
        self.dwell_until = self.pending = None
        self.clear_route()
        self.fires = self.observer.detected
        self.scene = 'fire'
        if first:
            self.started = t
            self.travelled = 0.0
            self.retries = self.replans = self.hits = 0
            self.danger = self.muted = False
            self.alarm = self.cfg['alarm']
            self.pub_alarm.publish(Bool(data=self.alarm))
            self.send('#MUTE 0')
            self.view = 'overview'
            self.pub_view.publish(String(data='overview'))
            if self.cfg['spread']:
                self.grow_at = t+5
        else:
            self.replans += 1
        self.send(self.fire_frame())
        self.heartbeat()
        self.get_logger().info(f'车载发现 {self.fires} at {self.pose[:2]}，延迟 {t-self.ignition_time:.2f}s')
        if (first and self.cfg['auto'] and not stopped) or moving:
            self.navigate(EXIT)
        else:
            self.transition('paused' if paused and not first else 'fire','已发现火情，请启动逃生')

    def clear_drill(self, retry=False):
        self.dwell_until = self.pending = None
        if self.placement:
            self.placement.cancel()  # clear() runs on the same serialized worker
            self.placement = None
        self.count_at = None
        self.grow_at = None
        if self.job:
            self.job['clear'] = True
            self.job['retry'] = retry
            self.job['halt'] = True
            self.clear_route()
            self.say('正在撤销未完成操作…')
            return
        self.clear_route()
        self.transition('stopped', '正在清理火源…')
        self.schedule('retry' if retry else 'clear', self.markers.clear)

    def report(self, success, reason):
        self.grow_at = None
        self.elapsed = now() - self.started
        self.result = dict(success=success, reason=reason, time=round(self.elapsed,1),
                           length=round(self.travelled,2), fires=self.fires, replans=self.replans,
                           collisions=self.hits if now()-self.contact_time < 3 else None,
                           danger=self.danger, detection_delay=round(self.started-self.ignition_time,2),
                           visits=self.visited[:], laps=self.laps,
                           missed=[label for i,label in enumerate(self.patrol.labels)
                                   if self.patrolling and i not in self.visited])
        self.get_logger().info('演练结果 ' + json.dumps(self.result, ensure_ascii=False))
        with (Path.home() / 'drill-results.jsonl').open('a', encoding='utf8') as f:
            f.write(json.dumps(self.result, ensure_ascii=False)+'\n')

    def schedule(self, kind, func, *args):
        if self.job:
            raise ValueError('已有进行中的操作')
        self.job = dict(kind=kind, future=self.worker.submit(func, *args), halt=False)

    def process_job(self):
        task = self.job
        if not task or not task['future'].done():
            return
        self.job = None
        kind = task['kind']
        if task.get('clear'):
            self.clear_drill(task['retry'])
            return
        try:
            value = task['future'].result()
            if kind in ('clear', 'retry'):
                self.scene = ('fire' if self.patrolling else 'warehouse') if not self.track else self.scene
                self.observer.reset()
                self.alarm = self.muted = False
                self.fires = []
                self.started = self.result = self.grow_at = None
                self.elapsed = self.travelled = 0.0
                self.hits = self.replans = self.retries = 0
                self.pub_alarm.publish(Bool(data=False))
                self.sync()
                self.transition('stopped' if self.locked else 'idle', '火灾已解除，旧任务不自动恢复')
                if self.patrolling:
                    self.patrol_frame()
                    self.say('已清场，点击继续巡检返回未到站点')
                if kind=='retry' and not self.locked and not task['halt']:
                    self.forget_patrol()
                    self.clear_trace()
                    self.schedule('restart', set_pose, 'default', (0,0,0))
                return
            if kind == 'grow':
                self.observer.world = value
                self.fires = self.observer.detected
                self.send(self.fire_frame())
                if task['halt'] or self.locked:
                    return
                if self.fires[0][2] < self.cfg['radius']+1.19:
                    self.grow_at = now()+5
                if task.get('resume'):
                    self.replans += 1
                    self.navigate(EXIT)
                else:
                    self.transition('paused' if task.get('paused') else 'fire', '火势扩大，等待启动逃生')
                return
            if task['halt'] or self.locked:
                return
            if kind in ('reset','restart'):
                self.clear_trace()
                self.transition('idle','仿真位置已复位')
                if kind == 'restart':
                    self.on_ready = True
                    self.scene_config = self.cfg
                return
            if not value or len(value)<2:
                self.clear_route()
                self.transition('blocked', '没有安全路线，已停车；请调整目标或解除演练')
                if self.fires:
                    self.report(False, '无安全通道，已停车等待')
                return
            if kind=='preview':
                self.route = value
                if self.source == 'proxy':
                    self.send_goal()
                self.remaining = sum(math.dist(a,b) for a,b in zip(value,value[1:]))
                self.transition('waiting','路线已预览，按 Enter 确认出发')
            else:
                self.handoff(value)
        except Exception as exc:
            if kind == 'ignite':
                self.send('#FIRE 0')
            self.control('stop')
            self.transition('error', '操作失败：' + str(exc)[:140])
            if self.fires and self.started and not self.result:
                self.report(False, self.notice)

    def watch_motion(self, t):
        if self.state not in ACTIVE or self.track or self.job or not self.route:
            return
        pos = self.pose[:2]
        # Only advance the displayed polyline after the car has reached its bend.
        while len(self.route)>2 and math.dist(pos, self.route[1]) < .16:
            self.route.pop(0)
        points = [pos] + self.route[1:]
        self.remaining = sum(math.dist(a,b) for a,b in zip(points,points[1:]))
        if self.fires and (self.danger or any(math.dist(pos, f[:2]) <= f[2] + .30 for f in self.fires)):
            self.stop('车辆接近危险区边界，已停车')
            self.report(False, self.notice)
            return
        # A slow-rendering simulation can take several wall seconds to turn.
        # Credit measured rotation, capped so a spinning car still times out.
        # Side-to-side jitter is movement but not forward route progress.
        if self.remaining < self.best_remaining - .07:
            self.best_remaining = self.remaining
            self.progress_point = self.pose
            self.turn_progress = 0.0
            self.progress_at = t
        elif abs(self.velocity[0]) < .03 and self.turn_progress < math.pi + .2:
            delta = abs(math.remainder(self.pose[2] - self.progress_point[2], math.tau))
            if delta > .12:
                self.turn_progress += delta
                self.progress_point = (*self.progress_point[:2], self.pose[2])
                self.progress_at = t
        if t-self.progress_at < 7:
            return
        if self.retries >= 2:
            self.stop('持续受阻，已停车，请检查路线')
            self.transition('blocked', self.notice)
            if self.fires:
                self.report(False, self.notice)
        else:
            self.retries += 1
            self.replans += 1
            self.navigate(self.goal)
            self.say(f'检测到停滞，重新规划 {self.retries}/2')

    def tick(self):
        t = now()
        if self.live and not self.initialized:
            self.initialized = True
            self.control('stop')
            self.clear_trace()
            self.say('仿真就绪，等待操作')
        if self.serial and t-self.last_probe > 2.2:
            self.send('#MAP?')
            self.send('#HELLO')
            self.last_probe = t
        if self.online != self.was_online:
            self.was_online = self.online
            if self.online:
                self.sync()
            elif self.source != 'pc':
                self.stop('实板断联，任务已停止')
        if self.zero_token and (not self.live or not self.online or t-self.last_imu >= .5):
            self.stop('体感数据或仿真中断，已退出体感')
        if self.zero_deadline and t > self.zero_deadline:
            self.stop('静止校准超时，请拿稳后重新点体感')
        if self.pending and t > self.pending[3]:
            self.pending = None
            self.say('实板回复超时，命令未执行')
        if t-self.last_status >= (.2 if self.mode != 'stop' else .5):
            self.heartbeat()
        if self.patrolling and t-self.last_patrol_frame > 3:
            self.patrol_frame()
        if not self.live and self.state in ACTIVE + ('paused',):
            self.stop('仿真位姿超时，已停车')
        self.process_job()
        if self.live and self.on_ready and not self.job and not self.locked and (not self.serial or self.proxy):
            self.on_ready = False
            try:
                self.start_patrol(self.scene_config)
            except ValueError as exc:
                self.say(str(exc))
        if not self.track and not (self.job and self.job['kind'] in ('grow','clear','reset','restart')):
            self.observe(t)
        if self.dwell_until and t >= self.dwell_until and self.live and not self.job and self.state == 'patrol':
            self.dwell_until = None
            self.next_station()
        if self.live and not self.job and not self.locked:
            if self.count_at and t >= self.count_at:
                self.count_at = None
                self.pending = None
                try:
                    self.begin({'config':self.cfg}, False)
                except ValueError as exc:
                    self.say(str(exc))
            elif self.grow_at and t >= self.grow_at and self.fires and not self.result:
                self.grow_at = None
                expanded = [(x,y,round(r+.2,2)) for x,y,r in self.observer.world]
                moving, paused = self.state=='escaping', self.state=='paused'
                self.clear_route()
                self.transition('planning', '火势扩大，更新警戒范围')
                self.schedule('grow', self.update_markers, expanded)
                self.job.update(resume=moving, paused=paused)
            self.watch_motion(t)
        if self.started and not self.result:
            self.elapsed = t-self.started
        data = dict(scene=self.scene, sim=self.live, board=self.online, port=self.port,
                    map='unknown' if not self.online or not self.board_map else
                        ('match' if self.board_map==self.version else 'mismatch'),
                    proxy=self.proxy, source=self.source, view=self.view, speed=self.speed,
                    state=self.state, notice=self.notice, pose=self.pose, goal=self.goal, path=self.route,
                    fires=self.fires, countdown=max(0,math.ceil(self.count_at-t)) if self.count_at else None,
                    muted=self.muted, alarm=self.alarm, locked=self.locked, remaining=self.remaining,
                    elapsed=self.elapsed, replans=self.replans, result=self.result,
                    imu_online=self.serial and t-self.last_imu < .5, tilt=self.tilt,
                    calibrating=bool(self.zero_deadline), driving=self.mode=='imu',
                    velocity=self.velocity, trail=list(self.trace.samples),
                    patrol=self.patrolling, patrol_index=self.visit, laps=self.laps,
                    patrol_points=self.patrol.points if self.patrolling else [],
                    patrol_labels=self.patrol.labels if self.patrolling else [],
                    patrol_route=self.patrol.route if self.patrolling else [],
                    observe_radius=self.patrol.radius if self.patrol else 0,
                    pending_fire=bool(self.observer.pending or self.placement))
        self.status.publish(String(data=json.dumps(data, ensure_ascii=False)))

    def update_markers(self, fires):
        self.markers.replace(fires)
        return fires


def main():
    rclpy.init()
    node = Controller()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.worker.shutdown(wait=False, cancel_futures=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

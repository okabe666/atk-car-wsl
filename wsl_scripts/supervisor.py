"""Own one console/serial session and at most one replaceable ROS launch group."""
import hashlib
import json
import os
from pathlib import Path
import random
import signal
import subprocess
import sys
import time

SCENES = {
    'oval': ('arena', 0.0, -2.6, 0.0),
    'race': ('racetrack', -4.8, -3.7, 1.5707963),
    'warehouse': ('warehouse', 0.0, 0.0, 0.0),
    'fire': ('warehouse', 0.0, 0.0, 0.0),
}
STOP = Path.home() / 'stop.request'
SWITCH = Path.home() / 'scene.request'
TTY = Path('/tmp/ttyV0')
PARK = '#S mode=stop speed=1.0 view=third scene=warehouse fire=0'
RESET = (PARK, '#SCOUT 1 off 0', '#FIRE 0', '#PATH 0', '#GOAL CLEAR',
         '#PATROL 0 0 0', '#TRACE CLEAR', '#STATE waiting')


def stop_group(proc, service=None):
    if proc is None:
        return
    # Even a dead launch leader may have living descendants.
    for sig, wait in [(signal.SIGINT, 5), (signal.SIGTERM, 2), (signal.SIGKILL, 1)]:
        try:
            os.killpg(proc.pid, sig)
            deadline = time.monotonic() + wait
            while time.monotonic() < deadline:
                proc.poll()
                os.killpg(proc.pid, 0)
                if service:
                    service()
                time.sleep(0.05)
        except ProcessLookupError:
            break
    proc.wait(timeout=2)


def launch(scene, config):
    world, x, y, yaw = SCENES[scene]
    sdf = Path(os.environ['CAR_WS']) / f'install/car_sim/share/car_sim/worlds/{world}.sdf'
    print(f'Launching {scene}: {sdf}')
    use_serial = 'true' if os.environ.get('ATK_SERIAL_PORT', 'NONE') != 'NONE' else 'false'
    return subprocess.Popen([
        'ros2', 'launch', 'car_sim', 'sim.launch.py', f'use_serial:={use_serial}',
        'external_console:=true', 'external_serial:=true', f'scene:={scene}', f'spawn_x:={x}',
        f'spawn_y:={y}', f'spawn_yaw:={yaw}', f'gz_args:=-r -v 2 {sdf}',
    ], env=dict(os.environ, ATK_FIRE_CONFIG=json.dumps(config)), start_new_session=True)


def decode(text):
    try:
        value = json.loads(text)
        return value if isinstance(value, dict) else {}
    except ValueError:
        return {}


class Session:
    """Serialized state machine. An epoch identifies one user selection, not a scene name."""
    def __init__(self, port, version, send, validate):
        self.port, self.version, self.send, self.validate = port, version, send, validate
        self.serial = port != 'NONE'
        self.epoch = random.randrange(1, 1 << 30)
        self.seq = random.randint(30001, 59000)
        self.ready_at = self.map_at = self.last_beat = self.last_probe = -100.
        self.board_map = None
        self.locked = self.unlock_requested = False
        self.idle()

    def idle(self, notice=''):
        self.epoch += 1
        self.phase, self.scene, self.notice = 'standby', '', notice
        self.config = {}
        self.last_beat = self.last_probe = self.last_reset = -100.
        self.last_status = self.last_pose = None
        self.pending = False
        self.restart = None
        self.brake_at = -100.
        self.unlock_requested = False

    def status(self, t):
        ready = self.serial and t-self.ready_at < 6.5
        match = 'unknown'
        if self.serial and t-self.map_at < 6.5:
            match = 'match' if self.board_map == self.version else 'mismatch'
        return dict(phase=self.phase, scene=self.scene, epoch=self.epoch, port=self.port,
                    board=ready, map=match, proxy=ready and match == 'match',
                    locked=self.locked, notice=self.notice)

    def start(self, scene, config, t):
        self.phase, self.scene, self.config = 'starting', scene, config
        self.pending, self.notice = True, '正在启动 Gazebo，等待车辆位姿'
        self.deadline = t + 60
        self.last_status = self.last_pose = None

    def stop(self, notice=''):
        self.phase, self.notice = 'stopping', notice
        self.pending, self.restart = False, None

    def command(self, data, t):
        if data.get('epoch') != self.epoch:
            return
        action = data.get('action')
        if action == 'unlock' and self.phase == 'standby':
            self.locked = False
            self.idle('已解锁，请重新选择场景')
        elif action == 'standby' and self.phase != 'standby':
            self.stop('已退出仿真')
        elif action == 'launch' and self.phase == 'standby' and not self.locked:
            scene, config = data.get('value'), data.get('config', {})
            if not isinstance(scene, str) or scene not in SCENES or not isinstance(config, dict):
                self.idle('场景或参数无效，请重新选择')
                return
            try:
                config = self.validate(config) if scene == 'fire' else {}
            except (TypeError, ValueError, OverflowError):
                self.idle('请核对火灾巡检参数')
                return
            if not self.serial:
                self.start(scene, config, t)
            elif not self.status(t)['proxy']:
                self.idle('实板握手或地图未通过，请检查连接')
            else:
                self.phase, self.notice = 'confirming', '等待实板确认场景'
                self.scene, self.config, self.deadline = scene, config, t+2.8
                self.seq = self.seq % 60000 + 1
                self.send(f'#UI {self.seq} scene {scene}')

    def receive(self, text, t):
        if not self.serial:
            return
        parts = text.split()
        if parts[:2] == ['@READY', 'DRILL2']:
            self.ready_at = t
        elif len(parts) == 2 and parts[0] == '@MAP':
            self.map_at, self.board_map = t, parts[1].lower()
        elif parts[:2] == ['@UI', str(self.seq)] and self.phase == 'confirming':
            if (t < self.deadline and self.status(t)['proxy'] and
                    parts[2:] == ['OK', 'scene', self.scene]):
                self.start(self.scene, self.config, t)
            else:
                self.idle('实板未确认本次场景，请重试')
        elif text in ('@CMD stop', '@CMD emergency', '@CMD mode stop', '@CMD nav_cancel'):
            self.brake(text == '@CMD emergency')

    def brake(self, emergency):
        self.brake_at = time.monotonic()
        if emergency:
            self.locked, self.unlock_requested = True, False
        if self.phase in ('confirming', 'starting') or (self.phase == 'stopping' and self.restart):
            self.stop('已取消启动')

    def controller(self, data, t):
        if self.phase not in ('starting', 'running') or self.pending:
            return
        # Warehouse and fire intentionally share one live world and controller.
        scene = data.get('scene')
        if not isinstance(scene, str) or scene not in SCENES or SCENES[scene][0] != SCENES[self.scene][0]:
            return
        self.last_status = t
        if data.get('sim') and data.get('state') != 'switching':
            self.phase, self.last_pose, self.notice = 'running', t, ''
            self.scene = scene
            if data.get('locked'):
                self.locked = True
            elif self.unlock_requested:
                self.locked = self.unlock_requested = False

    def tick(self, t):
        if self.phase == 'confirming' and (t >= self.deadline or not self.status(t)['proxy']):
            self.idle('实板确认超时或连接中断，未启动')
        if self.phase == 'starting' and t >= self.deadline:
            self.stop('仿真启动超时，请检查 simulation.log 后重试')
        if self.phase == 'running' and (t-self.last_status > 6 or t-self.last_pose > 10):
            self.stop('仿真连接中断，已返回待机')
        # The live controller takes over all traffic as soon as it reports status.
        if not self.serial or self.last_status is not None or self.phase == 'stopping':
            return
        if self.phase == 'standby' and t-self.last_reset >= 4:
            for frame in RESET:
                self.send(frame)
            self.last_reset = self.last_beat = t
        elif t-self.last_beat >= .65:
            self.send(PARK)
            self.last_beat = t
        if t-self.last_probe >= 2:
            self.send('#HELLO')
            self.send('#MAP?')
            self.last_probe = t


def read_switch(session):
    # Only an active controller can request an in-game switch. Never replay a
    # leftover file on a fresh console, a failed startup or a return to standby.
    if not SWITCH.exists():
        return
    try:
        data = decode(SWITCH.read_text())
        scene, config = data.get('scene'), data.get('config', {})
        if session.phase != 'running':
            return
        if session.locked or time.monotonic()-session.brake_at < .25:
            session.stop('已制动，取消切换')
            return
        if not isinstance(scene, str) or scene not in SCENES or not isinstance(config, dict):
            raise ValueError('invalid scene')
        config = session.validate(config) if scene == 'fire' else {}
        session.stop()
        session.restart = scene, config
    except (OSError, ValueError, TypeError, OverflowError) as exc:
        print('Scene switch failed:', exc)
        session.stop('切换请求无效，请重新选择场景')
    finally:
        SWITCH.unlink(missing_ok=True)


def load_ros():
    # session.sh starts us with -I. Only add the known ROS and installed car
    # package directories, not cwd or an inherited Windows PYTHONPATH.
    sys.path.insert(0, f'/opt/ros/jazzy/lib/python{sys.version_info.major}.{sys.version_info.minor}/site-packages')
    sys.path.insert(0, str(Path(os.environ['CAR_WS']) / 'install/car_sim/lib/car_sim'))
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from drill_rules import settings
    from imu_serial import ImuSerial
    from std_msgs.msg import String
    return rclpy, SignalHandlerOptions, settings, ImuSerial, String


def main(scene):
    if STOP.exists():
        return
    rclpy, signals, settings, ImuSerial, String = load_ros()
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, lambda *_: STOP.touch())
    rclpy.init(args=['--ros-args', '-p', 'imu_serial:port:=/tmp/ttyV0'],
                signal_handler_options=signals.NO)
    node = rclpy.create_node('car_session')
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    tx = node.create_publisher(String, '/drill/tx', 50)
    state = node.create_publisher(String, '/drill/session', 5)
    pgm = Path(os.environ['CAR_WS']) / 'install/car_sim/share/car_sim/config/warehouse_map.pgm'
    version = hashlib.sha256(pgm.read_bytes()).hexdigest()[:16]
    session = Session(os.environ.get('ATK_SERIAL_PORT', 'NONE'), version,
                      lambda line: tx.publish(String(data=line)), settings)
    clock = time.monotonic
    node.create_subscription(String, '/drill/session_command', lambda msg: session.command(decode(msg.data), clock()), 10)
    node.create_subscription(String, '/drill/status', lambda msg: session.controller(decode(msg.data), clock()), 1)
    node.create_subscription(String, '/drill/rx', lambda msg: session.receive(msg.data, clock()), 50)

    def brake(msg):
        action = decode(msg.data).get('action')
        if action in ('stop', 'emergency'):
            session.brake(action == 'emergency')
        elif action == 'unlock' and session.phase == 'running':
            session.unlock_requested = True

    node.create_subscription(String, '/drill/command', brake, 10)
    sim = console = bridge = serial = None

    def park():
        if serial is not None:
            serial.discard_pending()
            for line in RESET:
                session.send(line)

    def announce():
        state.publish(String(data=json.dumps(session.status(clock()), ensure_ascii=False)))

    def end_scene():
        nonlocal sim
        session.phase = 'stopping'
        last_update = 0.

        def service():
            nonlocal last_update
            # Keep receiving cancels while the previous group is being reaped.
            # Discard its outgoing frames before the next controller can start.
            for _ in range(8):
                executor.spin_once(timeout_sec=0.)
            if clock()-last_update >= .5:
                announce()
                if serial is not None:
                    serial.discard_pending()
                    session.send(PARK)
                last_update = clock()

        if sim is not None:
            # A /drill/command stop would cancel an approved switch as well.
            mode.publish(String(data='stop'))
            stop_group(sim, service)
            sim = None
        SWITCH.unlink(missing_ok=True)
        # Drain any late TX frames, status and brake callbacks from this epoch.
        for _ in range(8):
            service()
        park()

    mode = node.create_publisher(String, '/control_mode', 10)
    try:
        SWITCH.unlink(missing_ok=True)
        if session.serial:
            TTY.unlink(missing_ok=True)
            bridge = subprocess.Popen([sys.executable, '-I', '-u',
                '/project/atk_car_app/tools/board_pty_server.py'], start_new_session=True)
            deadline = clock()+5
            while not TTY.exists():
                if STOP.exists():
                    return
                if clock() > deadline or bridge.poll() is not None:
                    raise RuntimeError('PTY bridge unavailable')
                time.sleep(.05)
            serial = ImuSerial()
            executor.add_node(serial)
        console = subprocess.Popen(['ros2', 'run', 'car_sim', 'warehouse_ui.py'],
                                   env=dict(os.environ, ATK_SESSION='1'), start_new_session=True)
        if scene in SCENES:  # Legacy car.cmd <scene> explicitly requests direct launch.
            session.start(scene, {}, clock())
        next_update = 0.
        while not STOP.exists():
            if console.poll() is not None:
                print('Controller closed')
                break
            if bridge is not None and bridge.poll() is not None:
                raise RuntimeError('PTY bridge exited')
            executor.spin_once(timeout_sec=.04)
            t = clock()
            session.tick(t)
            if sim is not None and sim.poll() is not None:
                session.stop('仿真已关闭，请重新选择场景')
            read_switch(session)
            if session.phase == 'stopping':
                announce()
                end_scene()
                restart = session.restart
                session.idle(session.notice)
                # Drain callbacks queued during shutdown before committing a new
                # launch. A late brake or a closed console must win over a switch.
                if restart:
                    session.start(*restart, clock())
                next_update = 0.
                continue
            if session.pending and sim is None and not STOP.exists() and console.poll() is None:
                try:
                    sim = launch(session.scene, session.config)
                    session.pending = False
                except OSError as exc:
                    print('Launch failed:', exc)
                    session.idle('启动失败，请检查 simulation.log')
                next_update = 0.
            if t >= next_update:
                announce()
                next_update = t+.2
    finally:
        try:
            end_scene()
            if serial is not None:
                # Let the paced writer flush the park/clear frames before releasing COM.
                until = clock()+.85
                while clock() < until:
                    executor.spin_once(timeout_sec=.03)
        finally:
            try:
                stop_group(console)
                if serial is not None:
                    serial.shutdown()
                    serial.destroy_node()
            finally:
                if bridge is not None:
                    stop_group(bridge)
                    TTY.unlink(missing_ok=True)
                executor.shutdown()
                node.destroy_node()
                rclpy.try_shutdown()
                print('Session stopped')


if __name__ == '__main__':
    main(sys.argv[1])

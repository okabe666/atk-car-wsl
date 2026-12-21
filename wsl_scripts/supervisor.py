"""Keep the board bridge alive across scene switches; own only our launch group."""
import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

SCENES = {
    'oval': ('arena', 0.0, -2.6, 0.0),
    'race': ('racetrack', -4.8, -3.7, 1.5707963),
    'warehouse': ('warehouse', 0.0, 0.0, 0.0),
    'fire': ('warehouse', 0.0, 0.0, 0.0),
}
STOP = Path.home() / 'stop.request'
SWITCH = Path.home() / 'scene.request'


def stop_group(proc):
    if proc is None:
        return
    for sig, wait in [(signal.SIGINT, 6), (signal.SIGTERM, 2), (signal.SIGKILL, 1)]:
        try:
            os.killpg(proc.pid, sig)
            deadline = time.monotonic() + wait
            while time.monotonic() < deadline:
                proc.poll()
                os.killpg(proc.pid, 0)
                time.sleep(0.1)
        except ProcessLookupError:
            break
    proc.wait(timeout=2)


def launch(scene, config):
    world, x, y, yaw = SCENES[scene]
    sdf = Path(os.environ['CAR_WS']) / f'install/car_sim/share/car_sim/worlds/{world}.sdf'
    print(f'Launching {scene}: {sdf}')
    use_serial = 'true' if os.environ.get('ATK_SERIAL_PORT') != 'NONE' else 'false'
    return subprocess.Popen([
        'ros2', 'launch', 'car_sim', 'sim.launch.py', f'use_serial:={use_serial}', 'external_console:=true',
        'serial_port:=/tmp/ttyV0', f'scene:={scene}', f'spawn_x:={x}',
        f'spawn_y:={y}', f'spawn_yaw:={yaw}', f'gz_args:=-r -v 2 {sdf}',
    ], env=dict(os.environ, ATK_FIRE_CONFIG=json.dumps(config)), start_new_session=True)


def main(scene):
    STOP.unlink(missing_ok=True)
    SWITCH.unlink(missing_ok=True)
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, lambda *_: STOP.touch())
    config = {}
    sim = None
    console = None
    bridge = subprocess.Popen([sys.executable, '-I', '-u',
        '/project/atk_car_app/tools/board_pty_server.py'], start_new_session=True)
    try:
        console = subprocess.Popen(['ros2', 'run', 'car_sim', 'warehouse_ui.py'], start_new_session=True)
        while not STOP.exists():
            if console.poll() is not None:
                print('Controller closed')
                break
            if bridge.poll() is not None:
                raise RuntimeError('PTY bridge exited')
            if SWITCH.exists():
                request = json.loads(SWITCH.read_text())
                scene, config = request['scene'], request.get('config', {})
                SWITCH.unlink()
                if scene in SCENES:
                    stop_group(sim)
                    sim = None
                    continue
            if sim is None and Path('/tmp/ttyV0').exists():
                sim = launch(scene, config)
            if sim is not None and sim.poll() is not None:
                raise RuntimeError('ROS launch exited')
            time.sleep(0.2)
    finally:
        stop_group(sim)
        stop_group(console)
        stop_group(bridge)
        Path('/tmp/ttyV0').unlink(missing_ok=True)
        print('Session stopped')


if __name__ == '__main__':
    main(sys.argv[1])

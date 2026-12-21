"""Keep the board bridge alive across scene switches; own only our launch group."""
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


def launch(scene):
    world, x, y, yaw = SCENES[scene]
    sdf = Path(os.environ['CAR_WS']) / f'install/car_sim/share/car_sim/worlds/{world}.sdf'
    print(f'Launching {scene}: {sdf}')
    return subprocess.Popen([
        'ros2', 'launch', 'car_sim', 'sim.launch.py', 'use_serial:=true',
        'serial_port:=/tmp/ttyV0', f'scene:={scene}', f'spawn_x:={x}',
        f'spawn_y:={y}', f'spawn_yaw:={yaw}', f'gz_args:=-r -v 2 {sdf}',
    ], start_new_session=True)


def main(scene):
    STOP.unlink(missing_ok=True)
    SWITCH.unlink(missing_ok=True)
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, lambda *_: STOP.touch())
    sim = None
    bridge = subprocess.Popen([sys.executable, '-I', '-u',
        '/project/atk_car_app/tools/board_pty_server.py'], start_new_session=True)
    try:
        while not STOP.exists():
            if bridge.poll() is not None:
                raise RuntimeError('PTY bridge exited')
            if SWITCH.exists():
                scene = SWITCH.read_text().strip()
                SWITCH.unlink()
                if scene in SCENES:
                    stop_group(sim)
                    sim = None
                    continue
            if sim is None and Path('/tmp/ttyV0').exists():
                sim = launch(scene)
            if sim is not None and sim.poll() is not None:
                raise RuntimeError('ROS launch exited')
            time.sleep(0.2)
    finally:
        stop_group(sim)
        stop_group(bridge)
        Path('/tmp/ttyV0').unlink(missing_ok=True)
        print('Session stopped')


if __name__ == '__main__':
    main(sys.argv[1])

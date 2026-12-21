"""Windows launcher: run with python -I, independent of the default WSL distro."""
import argparse
import os
from pathlib import Path
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
PY = ROOT.parent / 'WSL版环境' / 'Scripts' / 'python.exe'
WSL = ['wsl.exe', '-d', 'Ubuntu-22.04', '-u', 'root', '--exec']
PORT = int(os.environ.get('BOARD_BRIDGE_PORT', '15555'))


def linux_entry(name):
    path = (ROOT / 'wsl_scripts' / name).as_posix()
    return '/mnt/' + path[0].lower() + path[2:]


def command(action, *args):
    cmd = WSL + ['unshare', '-m', '--propagation', 'private', 'bash']
    if action == 'setup':
        return cmd + [linux_entry('setup.sh')]
    return cmd + [linux_entry('enter.sh'), action, str(PORT),
                  os.environ.get('BOARD_SERIAL_PORT', 'NONE'), *args]


def board_port():
    from serial.tools import list_ports
    ports = [p.device for p in list_ports.comports() if (p.vid, p.pid) == (0x1a86, 0x7523)]
    choice = os.environ.get('BOARD_SERIAL_PORT', '').upper()
    if choice and choice in ports:
        return choice
    if not choice and len(ports) == 1:
        return ports[0]
    raise SystemExit(f'CH340 ports: {ports}. Set BOARD_SERIAL_PORT to the correct COM port.')


def run(scene, simulation_only=False):
    port = 'NONE' if simulation_only else board_port()
    os.environ['BOARD_SERIAL_PORT'] = port
    print(f'{scene} | {port} @ 115200 | Ubuntu-22.04 | Ctrl+C to stop', flush=True)
    logs = ROOT / 'logs'
    logs.mkdir(exist_ok=True)
    client = ROOT / 'atk_car_app' / 'tools' / 'board_tcp_client.py'
    env = dict(os.environ, BOARD_SERIAL_PORT=port, BOARD_BRIDGE_PORT=str(PORT))
    import msvcrt
    with (logs / 'session.lock').open('a+b') as lock:
        try:
            msvcrt.locking(lock.fileno(), msvcrt.LK_NBLCK, 1)
        except OSError:
            raise SystemExit('Simulator already running. Use car.cmd stop first.')
        logfile = logs / 'simulation.log'
        if logfile.exists():
            logfile.replace(logs / 'previous.log')
        with logfile.open('xb') as log:
            sim = subprocess.Popen(command(scene), stdout=log, stderr=subprocess.STDOUT)
        link = None
        try:
            if not simulation_only:
                link = subprocess.Popen([str(PY), '-I', '-u', str(client)], env=env)
            while sim.poll() is None and (link is None or link.poll() is None):
                time.sleep(0.3)
            if sim.poll() is None:
                try:
                    sim.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    raise SystemExit('Serial bridge exited early. Check the COM port and connection.')
            if sim.returncode:
                raise SystemExit('WSL failed. See logs/simulation.log')
        except KeyboardInterrupt:
            print('Stopping simulator ...')
        finally:
            if sim.poll() is None:
                subprocess.run(command('stop'), timeout=15, check=True)
                sim.wait(timeout=30)
            if link is not None and link.poll() is None:
                link.terminate()
                link.wait(timeout=5)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('action', nargs='?', default='warehouse',
                        choices=['setup', 'build', 'check', 'stop', 'pc', 'warehouse', 'fire', 'race', 'oval'])
    parser.add_argument('args', nargs=argparse.REMAINDER)
    opts = parser.parse_args()
    if opts.action == 'setup':
        if not PY.exists():
            subprocess.run([sys.executable, '-I', '-m', 'venv', str(PY.parents[1])], check=True)
        subprocess.run([str(PY), '-I', '-m', 'pip', 'install', 'pyserial==3.5'], check=True)
    if opts.action in ['setup', 'build', 'check', 'stop']:
        return subprocess.call(command(opts.action, *opts.args))
    if not PY.exists():
        raise SystemExit('Run car.cmd setup first')
    if Path(sys.executable).absolute() != PY:
        return subprocess.call([str(PY), '-I', '-X', 'utf8', __file__, opts.action])
    run('warehouse' if opts.action == 'pc' else opts.action, opts.action == 'pc')


if __name__ == '__main__':
    sys.exit(main())

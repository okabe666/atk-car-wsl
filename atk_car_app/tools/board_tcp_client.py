"""Windows CH340 <-> WSL localhost serial bridge, 115200 8N1."""
import os
import socket
import sys
import threading
import time

import serial

HOST = "127.0.0.1"
PORT = int(os.environ.get("BOARD_BRIDGE_PORT", "15555"))
SERIAL_PORT = os.environ["BOARD_SERIAL_PORT"]
LOG = os.path.join(os.path.dirname(__file__), "..", "..", "logs", "board_link_host.log")


def log_line(direction, data):
    try:
        text = data.decode("utf-8", "replace")
    except Exception:
        text = repr(data)
    stamp = time.strftime("%H:%M:%S")
    with open(LOG, "a", encoding="utf-8") as f:
        for line in text.splitlines():
            f.write("%s %s %s\n" % (stamp, direction, line))


def main():
    os.makedirs(os.path.dirname(LOG), exist_ok=True)
    sock = None
    deadline = time.monotonic() + 40
    while sock is None:
        try:
            sock = socket.create_connection((HOST, PORT), timeout=5)
            print("connected to %s:%d" % (HOST, PORT), flush=True)
        except Exception as exc:
            if time.monotonic() >= deadline:
                raise
            print("waiting for WSL bridge: %r" % (exc,), flush=True)
            time.sleep(1.0)

    sock.settimeout(None)
    ser = serial.Serial(None, 115200, timeout=0.05, write_timeout=2)
    # Do not hold the board in reset / bootloader while the bridge is open.
    ser.dtr = False
    ser.rts = False
    ser.port = SERIAL_PORT
    ser.open()
    time.sleep(0.2)
    print("opened %s" % SERIAL_PORT, flush=True)
    stop = threading.Event()

    def serial_to_sock():
        next_imu_log = 0.0
        while not stop.is_set():
            try:
                data = ser.read_until(size=512)
            except Exception as exc:
                print("serial read error: %r" % (exc,), flush=True)
                stop.set()
                return
            if data:
                # Pass every frame to ROS; sample only the high-rate IMU log.
                if not data.startswith(b'IMU '):
                    log_line("BOARD->WSL", data)
                elif time.monotonic() >= next_imu_log:
                    log_line("BOARD->WSL", data)
                    next_imu_log = time.monotonic() + 1.0
                try:
                    sock.sendall(data)
                except Exception as exc:
                    print("socket write error: %r" % (exc,), flush=True)
                    stop.set()
                    return

    def sock_to_serial():
        while not stop.is_set():
            try:
                data = sock.recv(4096)
            except Exception as exc:
                print("socket read error: %r" % (exc,), flush=True)
                stop.set()
                return
            if not data:
                print("WSL bridge disconnected", flush=True)
                stop.set()
                return
            log_line("WSL->BOARD", data)
            try:
                ser.write(data)
            except Exception as exc:
                print("serial write error: %r" % (exc,), flush=True)
                stop.set()
                return

    t1 = threading.Thread(target=serial_to_sock, daemon=True)
    t2 = threading.Thread(target=sock_to_serial, daemon=True)
    t1.start()
    t2.start()
    while not stop.wait(0.5):
        pass
    try:
        ser.close()
    except Exception:
        pass
    try:
        sock.close()
    except Exception:
        pass
    print("bridge stopped", flush=True)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        sys.exit(0)

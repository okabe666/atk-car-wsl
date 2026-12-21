"""WSL loopback bridge: Windows CH340 client <-> /tmp/ttyV0."""
import os
import pty
import select
import socket
import tty

PORT = int(os.environ.get("BOARD_BRIDGE_PORT", "15555"))
LINK = "/tmp/ttyV0"


def main():
    master, slave = pty.openpty()
    tty.setraw(slave)
    slave_name = os.ttyname(slave)
    try:
        os.unlink(LINK)
    except FileNotFoundError:
        pass
    os.symlink(slave_name, LINK)
    print("PTY %s -> %s" % (LINK, slave_name), flush=True)

    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("127.0.0.1", PORT))
    srv.listen(1)
    print("listening on 127.0.0.1:%d" % PORT, flush=True)

    while True:
        conn, addr = srv.accept()
        print("host connected %s:%d" % addr, flush=True)
        conn.settimeout(3)
        while True:
            try:
                readable, _, _ = select.select([conn, master], [], [], 1.0)
            except Exception as exc:
                print("select error: %r" % (exc,), flush=True)
                break
            if conn in readable:
                try:
                    data = conn.recv(4096)
                except BlockingIOError:
                    data = b""
                except Exception as exc:
                    print("recv error: %r" % (exc,), flush=True)
                    break
                if not data:
                    print("host disconnected", flush=True)
                    break
                try:
                    os.write(master, data)
                except OSError as exc:
                    print("pty write error: %r" % (exc,), flush=True)
                    break
            if master in readable:
                try:
                    data = os.read(master, 4096)
                except OSError:
                    data = b""
                if not data:
                    break
                try:
                    conn.sendall(data)
                except Exception as exc:
                    print("socket send error: %r" % (exc,), flush=True)
                    break
        try:
            conn.close()
        except Exception:
            pass


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass

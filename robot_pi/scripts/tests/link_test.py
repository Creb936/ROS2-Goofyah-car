#!/usr/bin/env python3
"""Latency + TCP throughput between this laptop and the Pi.

Pi side:  python3 link_test.py server            (listens on 5201)
Laptop:   python3 link_test.py client <pi_ip> [label]
"""
import socket
import statistics
import subprocess
import sys
import time

PORT = 5201
SIZE = 16 * 1024 * 1024
CHUNK = b'x' * 65536


def server(timeout_s=90):
    s = socket.socket()
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind(('0.0.0.0', PORT))
    s.listen(1)
    s.settimeout(timeout_s)
    while True:
        try:
            c, _ = s.accept()
        except socket.timeout:
            return
        mode = c.recv(1)
        if mode == b'U':          # laptop -> Pi
            n = 0
            while True:
                d = c.recv(1 << 16)
                if not d:
                    break
                n += len(d)
        elif mode == b'D':        # Pi -> laptop
            sent = 0
            while sent < SIZE:
                c.sendall(CHUNK)
                sent += len(CHUNK)
        c.close()


def client(host, label):
    out = subprocess.run(['ping', '-c', '20', '-i', '0.2', '-W', '1', host],
                         capture_output=True, text=True).stdout
    loss = [l for l in out.splitlines() if 'packet loss' in l]
    rtt = [l for l in out.splitlines() if 'rtt' in l]
    print(f'[{label}] ping {host}: {loss[0].split(",")[2].strip() if loss else "?"}, '
          f'{rtt[0].split("=")[1].strip() if rtt else "no reply"}')
    for mode, name in ((b'U', 'laptop -> Pi'), (b'D', 'Pi -> laptop')):
        try:
            c = socket.create_connection((host, PORT), timeout=10)
            c.settimeout(30)
            t0 = time.time()
            c.sendall(mode)
            n = 0
            if mode == b'U':
                while n < SIZE:
                    c.sendall(CHUNK)
                    n += len(CHUNK)
                c.shutdown(socket.SHUT_WR)
                c.recv(1)
            else:
                while True:
                    d = c.recv(1 << 16)
                    if not d:
                        break
                    n += len(d)
            dt = time.time() - t0
            c.close()
            print(f'[{label}] {name}: {n / dt * 8 / 1e6:6.1f} Mbit/s ({n / 1e6:.0f} MB in {dt:.1f} s)')
        except OSError as e:
            print(f'[{label}] {name}: FAILED ({e})')


if __name__ == '__main__':
    if sys.argv[1] == 'server':
        server()
    else:
        client(sys.argv[2], sys.argv[3] if len(sys.argv) > 3 else sys.argv[2])

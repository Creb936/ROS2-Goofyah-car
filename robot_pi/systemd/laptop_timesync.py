#!/usr/bin/env python3
"""Keep the Pi clock locked to the laptop running SLAM/Nav2 (systemd service, runs as root).

The robot router has no Internet, so NTP is unreachable and the Pi clock drifts tens of
ms per minute; Nav2 on the laptop then rejects TF from the Pi ("extrapolation into the
future") and drops scans. Every few seconds this queries the laptop's time_server.py
(UDP 7600, found by broadcast), keeps the samples with the shortest round trip, and:
  * steps the clock only when it is off by more than STEP_S (right after boot)
  * otherwise slews it smoothly with adjtime() so TF never jumps.
"""
import ctypes
import socket
import statistics
import time

PORT = 7600
BROADCAST = ('192.168.0.255', PORT)
PERIOD_S = 5.0
STEP_S = 1.0          # larger offsets only happen right after boot; smaller ones are slewed
SAMPLES = 8


class Timeval(ctypes.Structure):
    _fields_ = [('tv_sec', ctypes.c_long), ('tv_usec', ctypes.c_long)]


libc = ctypes.CDLL('libc.so.6', use_errno=True)


def slew(seconds):
    sec = int(seconds)
    tv = Timeval(sec, int(round((seconds - sec) * 1e6)))
    if libc.adjtime(ctypes.byref(tv), None) != 0:
        raise OSError(ctypes.get_errno(), 'adjtime failed')


def measure(sock, server):
    res = []
    for i in range(SAMPLES):
        tag = b'%d' % i
        t1 = time.time()
        sock.sendto(b'TIME? ' + tag, server or BROADCAST)
        deadline = t1 + 0.3
        while True:
            sock.settimeout(max(0.01, deadline - time.time()))
            try:
                data, addr = sock.recvfrom(128)
            except socket.timeout:
                break
            t3 = time.time()
            parts = data.split()
            if len(parts) == 3 and parts[0] == b'TIME' and parts[1] == tag:
                res.append((t3 - t1, float(parts[2]) - (t1 + t3) / 2, addr))
                break
        time.sleep(0.02)
    if not res:
        return None, None, None
    best = sorted(res)[:3]
    return statistics.median(o for _, o, _ in best), best[0][0], best[0][2]


def main():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    server = None
    last_log = 0.0
    while True:
        offset, rtt, addr = measure(sock, server)
        if offset is None:
            server = None                    # laptop gone or changed IP: rediscover
        else:
            server = addr
            if abs(offset) > STEP_S:
                time.clock_settime(time.CLOCK_REALTIME, time.time() + offset)
                print(f'step {offset * 1000:+.1f} ms to {addr[0]} (rtt {rtt * 1000:.1f} ms)', flush=True)
            else:
                slew(offset)
                if time.time() - last_log > 60:
                    last_log = time.time()
                    print(f'slew {offset * 1000:+.1f} ms to {addr[0]} (rtt {rtt * 1000:.1f} ms)', flush=True)
        time.sleep(PERIOD_S)


if __name__ == '__main__':
    main()

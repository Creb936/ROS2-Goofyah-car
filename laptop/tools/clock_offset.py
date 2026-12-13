#!/usr/bin/env python3
"""Print the Pi-minus-laptop clock offset in seconds (UDP echo on the Pi, port 7599)."""
import socket, statistics, sys, time
host = sys.argv[1] if len(sys.argv) > 1 else "192.168.0.50"
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); s.settimeout(0.5); res = []
for _ in range(40):
    t1 = time.time(); s.sendto(repr(t1).encode(), (host, 7599))
    try:
        d, _ = s.recvfrom(128); t3 = time.time(); res.append((t3 - t1, float(d.split()[1]) - (t1 + t3) / 2))
    except socket.timeout:
        pass
    time.sleep(0.03)
best = sorted(res)[:8]
print("%.4f %.4f" % (statistics.median(o for _, o in best), best[0][0]))

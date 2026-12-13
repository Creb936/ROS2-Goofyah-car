"""Receive test on Windows: unicast UDP 7650 and DDS discovery multicast 239.255.0.1:7400."""
import socket, struct, select, time, sys
ip = sys.argv[1]
u = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); u.bind(("0.0.0.0", 7650))
m = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
m.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
m.bind(("0.0.0.0", 7400))
m.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, struct.pack("4s4s", socket.inet_aton("239.255.0.1"), socket.inet_aton(ip)))
got = {"unicast": 0, "multicast": 0}; src = set(); end = time.time() + 15
while time.time() < end:
    r, _, _ = select.select([u, m], [], [], 0.5)
    for s in r:
        d, a = s.recvfrom(65535); got["unicast" if s is u else "multicast"] += 1; src.add(a[0])
print("received:", got, "from", sorted(src), flush=True)

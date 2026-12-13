#!/usr/bin/env python3
"""Tiny UDP time server for the robot (the robot router has no Internet / NTP).

Each request datagram is answered with this machine's wall clock. The Pi runs
laptop_timesync.py, which steers its clock to this one so TF stamps from both
machines agree. Runs as a normal user (port 7600).
"""
import socket
import time

PORT = 7600

s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
s.bind(('0.0.0.0', PORT))
while True:
    data, addr = s.recvfrom(64)
    if data.startswith(b'TIME?'):
        s.sendto(b'TIME ' + data[5:].strip() + b' ' + repr(time.time()).encode(), addr)

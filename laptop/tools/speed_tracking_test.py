#!/usr/bin/env python3
"""Check wheel speed tracking: drive a few fixed cmd_vel phases and compare
target vs measured wheel RPM (/wheel_rpm) and the resulting motion (/odom).

Usage: python3 speed_tracking_test.py
"""
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32MultiArray

PHASES = [  # (name, vx m/s, wz rad/s, seconds)
    ('turn left 0.6 rad/s', 0.0, 0.6, 2.5),
    ('turn right 0.6 rad/s', 0.0, -0.6, 2.5),
    ('forward 0.15 m/s', 0.15, 0.0, 2.5),
]


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def main():
    rclpy.init()
    n = rclpy.create_node('speed_tracking_test')
    st = {'odom': None, 'rpm': []}
    n.create_subscription(Odometry, '/odom', lambda m: st.__setitem__('odom', m), 50)
    n.create_subscription(Float32MultiArray, '/wheel_rpm',
                          lambda m: st['rpm'].append((time.time(), list(m.data))), 100)
    pub = n.create_publisher(Twist, '/cmd_vel', 10)
    end = time.time() + 15
    while time.time() < end and st['odom'] is None:
        rclpy.spin_once(n, timeout_sec=0.05)

    def spin_for(secs, tw=None):
        e = time.time() + secs
        while time.time() < e:
            pub.publish(tw or Twist())
            rclpy.spin_once(n, timeout_sec=0.02)

    spin_for(1.0)
    for name, vx, wz, secs in PHASES:
        o0 = st['odom']
        p0, y0 = o0.pose.pose.position, yaw(o0.pose.pose.orientation)
        tw = Twist()
        tw.linear.x, tw.angular.z = vx, wz
        t0 = time.time()
        spin_for(secs, tw)
        t1 = time.time()
        spin_for(1.5)
        o1 = st['odom']
        p1, y1 = o1.pose.pose.position, yaw(o1.pose.pose.orientation)
        dyaw = math.degrees(math.atan2(math.sin(y1 - y0), math.cos(y1 - y0)))
        dist = math.hypot(p1.x - p0.x, p1.y - p0.y)
        steady = [d for t, d in st['rpm'] if t0 + 1.0 <= t <= t1]   # skip the first second
        if steady:
            m = [sum(d[i] for d in steady) / len(steady) for i in range(6)]
            track = (f'L target {m[0]:+6.1f} measured {m[1]:+6.1f} sent {m[2]:+6.1f} | '
                     f'R target {m[3]:+6.1f} measured {m[4]:+6.1f} sent {m[5]:+6.1f}')
        else:
            track = 'no /wheel_rpm data (open loop?)'
        want = f'{math.degrees(wz * secs):+.0f} deg' if wz else f'{vx * secs * 100:.0f} cm'
        got = f'{dyaw:+.1f} deg' if wz else f'{dist * 100:.1f} cm'
        print(f'{name:22s} wanted {want:>8s}, got {got:>9s}  [{track}]', flush=True)
    spin_for(0.5)
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

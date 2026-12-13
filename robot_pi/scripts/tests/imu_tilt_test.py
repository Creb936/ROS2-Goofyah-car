#!/usr/bin/env python3
"""Wait for the user to lift the robot's front and report which IMU axis points forward."""
import math
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu

TIMEOUT = float(sys.argv[1]) if len(sys.argv) > 1 else 60.0


class Tilt(Node):
    def __init__(self):
        super().__init__('imu_tilt_test')
        self.a = None
        self.create_subscription(Imu, '/imu/data_raw', self.cb, 50)

    def cb(self, m):
        a = m.linear_acceleration
        self.a = (a.x, a.y, a.z)


def avg(node, secs):
    s, n, end = [0.0, 0.0, 0.0], 0, time.time() + secs
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.02)
        if node.a:
            s = [s[i] + node.a[i] for i in range(3)]
            n += 1
    return [v / n for v in s] if n else None


def main():
    rclpy.init()
    node = Tilt()
    base = avg(node, 1.5)
    if base is None:
        print('FAIL: no /imu/data_raw'); return 1
    print(f'level: ax={base[0]:+.2f} ay={base[1]:+.2f} az={base[2]:+.2f} m/s2 - lift the FRONT now', flush=True)
    end = time.time() + TIMEOUT
    while time.time() < end:
        cur = avg(node, 0.5)
        d = [cur[i] - base[i] for i in range(3)]
        if math.hypot(d[0], d[1]) > 2.5:         # ~15 deg of tilt
            held = avg(node, 1.0)                 # make sure it is held, not a bump
            d = [held[i] - base[i] for i in range(3)]
            ang = math.degrees(math.asin(max(-1.0, min(1.0, math.hypot(d[0], d[1]) / 9.81))))
            print(f'tilted ~{ang:.0f} deg: dax={d[0]:+.2f} day={d[1]:+.2f} daz={d[2]:+.2f}')
            if abs(d[0]) > 2 * abs(d[1]):
                print('RESULT: X axis points ' + ('FORWARD' if d[0] > 0 else 'BACKWARD'))
            elif abs(d[1]) > 2 * abs(d[0]):
                print('RESULT: tilt was mostly along Y - the module is rotated ~90 deg '
                      '(Y points ' + ('FORWARD' if d[1] > 0 else 'BACKWARD') + ')')
            else:
                print('RESULT: ambiguous (tilted diagonally) - try lifting straight up at the front')
            break
    else:
        print('RESULT: no tilt detected within the timeout')
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())

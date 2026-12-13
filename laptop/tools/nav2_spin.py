#!/usr/bin/env python3
"""Ask Nav2's behavior server to spin in place and compare EKF vs wheel-odom yaw.

Usage: python3 nav2_spin.py [degrees]   (positive = counter-clockwise / left)
"""
import math
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from nav2_msgs.action import Spin
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient

DEG = float(sys.argv[1]) if len(sys.argv) > 1 else 360.0


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Unwrap:
    """Accumulate an unwrapped yaw from a stream of wrapped angles."""

    def __init__(self):
        self.last = None
        self.total = 0.0

    def add(self, a):
        if self.last is not None:
            self.total += math.atan2(math.sin(a - self.last), math.cos(a - self.last))
        self.last = a


def main():
    rclpy.init()
    n = rclpy.create_node('nav2_spin_test')
    ekf, wheel = Unwrap(), Unwrap()
    n.create_subscription(Odometry, '/odometry/filtered', lambda m: ekf.add(yaw(m.pose.pose.orientation)), 50)
    n.create_subscription(Odometry, '/odom', lambda m: wheel.add(yaw(m.pose.pose.orientation)), 50)
    ac = ActionClient(n, Spin, 'spin')
    if not ac.wait_for_server(timeout_sec=15.0):
        print('FAIL: Nav2 spin action server not available')
        return 1
    end = time.time() + 5
    while time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.05)
    if ekf.last is None or wheel.last is None:
        print('FAIL: no /odometry/filtered or /odom')
        return 1
    e0, w0 = ekf.total, wheel.total

    goal = Spin.Goal()
    goal.target_yaw = math.radians(DEG)
    goal.time_allowance = Duration(sec=40)
    print(f'spin {DEG:.0f} deg requested', flush=True)
    f = ac.send_goal_async(goal)
    while not f.done():
        rclpy.spin_once(n, timeout_sec=0.05)
    gh = f.result()
    if not gh.accepted:
        print('FAIL: spin goal rejected')
        return 1
    rf = gh.get_result_async()
    t0 = time.time()
    tp = 0.0
    while not rf.done() and time.time() - t0 < 50:
        rclpy.spin_once(n, timeout_sec=0.05)
        if time.time() - tp > 2.0:
            tp = time.time()
            print(f'  t={tp - t0:4.1f}s  ekf {math.degrees(ekf.total - e0):7.1f} deg  '
                  f'wheel odom {math.degrees(wheel.total - w0):7.1f} deg', flush=True)
    if not rf.done():
        gh.cancel_goal_async()
        status = 'TIMEOUT (cancelled)'
    else:
        st = rf.result().status
        status = {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED', GoalStatus.STATUS_ABORTED: 'ABORTED',
                  GoalStatus.STATUS_CANCELED: 'CANCELED'}.get(st, str(st))
        ec = getattr(rf.result().result, 'error_code', 0)
        if ec:
            status += f' (error_code {ec})'
    end = time.time() + 1.5          # let the robot settle
    while time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.05)
    de, dw = math.degrees(ekf.total - e0), math.degrees(wheel.total - w0)
    print(f'RESULT: {status} in {time.time() - t0:.1f}s')
    print(f'  EKF (wheel + IMU gyro) turned {de:.1f} deg, wheel odom {dw:.1f} deg '
          f'(wheel/EKF = {dw / de if de else float("nan"):.3f})')
    n.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())

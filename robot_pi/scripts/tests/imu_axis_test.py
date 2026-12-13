#!/usr/bin/env python3
"""Drive a short known motion and compare IMU axes with wheel odometry."""
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu


class AxisTest(Node):
    def __init__(self):
        super().__init__('imu_axis_test')
        self.imu, self.odom = [], []
        self.create_subscription(Imu, '/imu/data_raw', lambda m: self.imu.append(
            (time.time(), m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z,
             m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z)), 50)
        self.create_subscription(Odometry, '/odom', lambda m: self.odom.append(
            (time.time(), m.twist.twist.linear.x, m.twist.twist.angular.z)), 50)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)

    def drive(self, v, w, secs):
        t = Twist()
        t.linear.x = v
        t.angular.z = w
        end = time.time() + secs
        while time.time() < end:
            self.pub.publish(t)
            rclpy.spin_once(self, timeout_sec=0.02)


def window(data, t0, t1):
    return [d for d in data if t0 <= d[0] <= t1]


def mean(xs):
    return sum(xs) / len(xs) if xs else float('nan')


def main():
    rclpy.init()
    n = AxisTest()
    try:
        n.drive(0.0, 0.0, 1.5)
        t0 = time.time(); n.drive(0.0, 0.8, 1.5); t1 = time.time()
        n.drive(0.0, 0.0, 1.0)
        t2 = time.time(); n.drive(0.15, 0.0, 1.2); t3 = time.time()
        n.drive(0.0, 0.0, 1.0)
    finally:
        for _ in range(10):
            n.pub.publish(Twist())
            rclpy.spin_once(n, timeout_sec=0.02)

    still = window(n.imu, t0 - 1.4, t0 - 0.1)
    print(f'samples: imu={len(n.imu)} odom={len(n.odom)}')
    print(f'still accel [m/s2]: x={mean([d[1] for d in still]):+.2f} '
          f'y={mean([d[2] for d in still]):+.2f} z={mean([d[3] for d in still]):+.2f}')
    rot_i = window(n.imu, t0 + 0.3, t1)
    rot_o = window(n.odom, t0 + 0.3, t1)
    print(f'ROTATE LEFT  odom wz={mean([d[2] for d in rot_o]):+.3f} rad/s | imu gyro '
          f'x={mean([d[4] for d in rot_i]):+.3f} y={mean([d[5] for d in rot_i]):+.3f} '
          f'z={mean([d[6] for d in rot_i]):+.3f}')
    acc_i = window(n.imu, t2, t2 + 0.4)
    brk_i = window(n.imu, t3, t3 + 0.4)
    fwd_o = window(n.odom, t2 + 0.3, t3)
    base = [mean([d[k] for d in still]) for k in (1, 2)]
    print(f'FORWARD      odom vx={mean([d[1] for d in fwd_o]):+.3f} m/s')
    print(f'  speed-up   accel x={mean([d[1] for d in acc_i]) - base[0]:+.3f} '
          f'y={mean([d[2] for d in acc_i]) - base[1]:+.3f}')
    print(f'  braking    accel x={mean([d[1] for d in brk_i]) - base[0]:+.3f} '
          f'y={mean([d[2] for d in brk_i]) - base[1]:+.3f}')
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

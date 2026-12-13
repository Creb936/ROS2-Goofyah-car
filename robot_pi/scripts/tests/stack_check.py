#!/usr/bin/env python3
"""Measure topic rates and TF chain locally on the Pi (no network in the loop)."""
import math
import time

import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu, LaserScan
import tf2_ros

TOPICS = [('/scan', LaserScan, qos_profile_sensor_data), ('/odom', Odometry, 50),
          ('/imu/data_raw', Imu, 50), ('/imu/data', Imu, 50),
          ('/odometry/filtered', Odometry, 50)]


def rpy(q):
    r = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
    p = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
    y = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    return [math.degrees(a) for a in (r, p, y)]


def main():
    rclpy.init()
    n = rclpy.create_node('stack_check')
    counts = {t: 0 for t, _, _ in TOPICS}
    last = {}
    for t, typ, qos in TOPICS:
        def cb(m, t=t):
            counts[t] += 1
            last[t] = m
        n.create_subscription(typ, t, cb, qos)
    maps = []
    n.create_subscription(OccupancyGrid, '/map', maps.append,
                          QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                     reliability=ReliabilityPolicy.RELIABLE))
    buf = tf2_ros.Buffer()
    tf2_ros.TransformListener(buf, n)

    end = time.time() + 20          # discovery
    while time.time() < end and not all(counts.values()):
        rclpy.spin_once(n, timeout_sec=0.05)
    for t in counts:
        counts[t] = 0
    t0 = time.time()
    while time.time() - t0 < 5.0:
        rclpy.spin_once(n, timeout_sec=0.01)
    for t, _, _ in TOPICS:
        print(f'{t:20s} {counts[t] / 5.0:6.1f} Hz')
    if maps:
        i = maps[-1].info
        print(f'/map                 {i.width}x{i.height} @ {i.resolution:.2f} m')
    else:
        print('/map                 not received')

    for a, b in (('map', 'odom'), ('odom', 'base_link'), ('base_link', 'laser'), ('base_link', 'imu_link')):
        try:
            tf = buf.lookup_transform(a, b, Time())
            tr, q = tf.transform.translation, tf.transform.rotation
            r = rpy(q)
            print(f'TF {a:>9s} -> {b:9s} xyz=({tr.x:+.3f},{tr.y:+.3f},{tr.z:+.3f}) rpy=({r[0]:+.0f},{r[1]:+.0f},{r[2]:+.0f}) deg')
        except Exception as e:  # noqa: BLE001
            print(f'TF {a:>9s} -> {b:9s} MISSING ({type(e).__name__})')

    # Static sanity checks while the robot stands still
    if '/imu/data_raw' in last:
        g = last['/imu/data_raw'].linear_acceleration
        w = last['/imu/data_raw'].angular_velocity
        print(f'imu raw accel ({g.x:+.2f},{g.y:+.2f},{g.z:+.2f}) m/s2, gyro ({w.x:+.3f},{w.y:+.3f},{w.z:+.3f}) rad/s')
    if '/odometry/filtered' in last:
        f = last['/odometry/filtered']
        print(f'ekf twist vx={f.twist.twist.linear.x:+.3f} m/s wz={f.twist.twist.angular.z:+.3f} rad/s, '
              f'yaw={rpy(f.pose.pose.orientation)[2]:+.1f} deg')
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

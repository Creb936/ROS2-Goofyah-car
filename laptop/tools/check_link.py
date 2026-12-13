#!/usr/bin/env python3
"""Quick health check of the split robot from the laptop.

Measures the rate of the Pi topics, checks that SLAM publishes /map and that the
TF chain map -> odom -> base_link -> laser is complete. Exit code 0 when healthy.
"""
import sys
import time

import rclpy
import tf2_ros
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan


def main():
    rclpy.init()
    n = rclpy.create_node('robot_link_check')
    count = {'scan': 0, 'ekf': 0}
    maps = {}
    n.create_subscription(LaserScan, '/scan',
                          lambda m: count.__setitem__('scan', count['scan'] + 1), qos_profile_sensor_data)
    n.create_subscription(Odometry, '/odometry/filtered',
                          lambda m: count.__setitem__('ekf', count['ekf'] + 1), 50)
    n.create_subscription(OccupancyGrid, '/map', lambda m: maps.__setitem__('map', m.info),
                          QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    buf = tf2_ros.Buffer()
    tf2_ros.TransformListener(buf, n)

    end = time.time() + 20                      # discovery
    while time.time() < end and not (count['scan'] and count['ekf'] and maps):
        rclpy.spin_once(n, timeout_sec=0.05)
    for k in count:
        count[k] = 0
    end = time.time() + 5
    while time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.005)
    scan_hz, ekf_hz = count['scan'] / 5.0, count['ekf'] / 5.0

    try:
        buf.lookup_transform('map', 'laser', Time())
        tf_ok = True
    except tf2_ros.TransformException:
        tf_ok = False
    m = maps.get('map')

    ok = scan_hz > 5 and ekf_hz > 15 and m is not None and tf_ok
    print(f'  /scan              {scan_hz:5.1f} Hz   {"OK" if scan_hz > 5 else "LOW"}')
    print(f'  /odometry/filtered {ekf_hz:5.1f} Hz   {"OK" if ekf_hz > 15 else "LOW"}')
    print(f'  /map               {"%dx%d" % (m.width, m.height) if m else "not received"}')
    print(f'  TF map->odom->base_link->laser: {"OK" if tf_ok else "MISSING"}')
    n.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())

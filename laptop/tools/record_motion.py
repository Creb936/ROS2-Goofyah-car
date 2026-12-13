#!/usr/bin/env python3
"""Record wheel speeds, IMU and EKF odometry to CSV for collision analysis.

Rows: time, topic, values...
  wheel_rpm  target_L measured_L command_L target_R measured_R command_R
  imu        ax ay az gz                (/imu/data_raw, m/s^2 and rad/s)
  odom       x y vx wz                  (/odometry/filtered)

  pixi run python tools\\record_motion.py [logs\\motion.csv]
"""
import sys, time
import rclpy
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32MultiArray


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else 'logs/motion.csv'
    out = open(path, 'w', buffering=1)
    rclpy.init()
    n = rclpy.create_node('record_motion')

    def row(topic, *v):
        out.write(f'{time.time():.3f},{topic},' + ','.join(f'{x:.4f}' for x in v) + '\n')

    n.create_subscription(Float32MultiArray, '/wheel_rpm', lambda m: row('wheel_rpm', *m.data), 50)
    n.create_subscription(Imu, '/imu/data_raw', lambda m: row(
        'imu', m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z,
        m.angular_velocity.z), qos_profile_sensor_data)
    n.create_subscription(Odometry, '/odometry/filtered', lambda m: row(
        'odom', m.pose.pose.position.x, m.pose.pose.position.y, m.twist.twist.linear.x,
        m.twist.twist.angular.z), 10)
    print(f'recording to {path}', flush=True)
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        out.close()
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Drop the LiDAR points that fall on the robot itself.

/scan_raw (sllidar) -> /scan: every beam whose end point lies inside the robot body box
(expressed in base_link) is set to +inf ("no return"), so SLAM, the costmaps and the
collision monitor only see what is outside the robot (from its rear end outward).

The body box defaults to the footprint used by Nav2 (base_link on the drive axle,
body x -0.24..+0.035 m, y +-0.12 m) plus a small margin.
"""
import math

import rclpy
import tf2_ros
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan


class ScanBodyFilter(Node):
    def __init__(self):
        super().__init__('scan_body_filter')
        self.declare_parameter('x_min', -0.26)
        self.declare_parameter('x_max', 0.055)
        self.declare_parameter('y_min', -0.14)
        self.declare_parameter('y_max', 0.14)
        self.declare_parameter('base_frame', 'base_link')
        g = lambda k: self.get_parameter(k).value  # noqa: E731
        self.box = (float(g('x_min')), float(g('x_max')), float(g('y_min')), float(g('y_max')))
        self.base = str(g('base_frame'))
        self.tf = tf2_ros.Buffer()
        self.tfl = tf2_ros.TransformListener(self.tf, self)
        self.laser_tf = None          # (x, y, yaw, flip) of the laser in base_link
        self.mask_key = None
        self.mask = None
        self.dropped = 0
        self.pub = self.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan_raw', self.on_scan, qos_profile_sensor_data)
        self.create_timer(10.0, self.report)
        self.get_logger().info(f'filtering robot body box x[{self.box[0]}, {self.box[1]}] '
                               f'y[{self.box[2]}, {self.box[3]}] in {self.base}: /scan_raw -> /scan')

    def laser_pose(self, frame):
        t = self.tf.lookup_transform(self.base, frame, Time()).transform
        q = t.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
        pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
        # An upside-down laser (roll or pitch ~180 deg) mirrors the scan angles
        flip = abs(abs(roll) - math.pi) < 0.5 or abs(abs(pitch) - math.pi / 2) < 0.1
        return t.translation.x, t.translation.y, yaw, flip

    def on_scan(self, scan):
        if self.laser_tf is None:
            try:
                self.laser_tf = self.laser_pose(scan.header.frame_id)
            except tf2_ros.TransformException:
                self.pub.publish(scan)     # pass through until the static TF is known
                return
        ranges = list(scan.ranges)
        lx, ly, lyaw, flip = self.laser_tf
        x0, x1, y0, y1 = self.box
        dropped = 0
        for i, r in enumerate(ranges):
            if not math.isfinite(r):
                continue
            a = scan.angle_min + i * scan.angle_increment
            if flip:
                a = -a
            bx = lx + r * math.cos(lyaw + a)
            by = ly + r * math.sin(lyaw + a)
            if x0 <= bx <= x1 and y0 <= by <= y1:
                ranges[i] = math.inf
                dropped += 1
        self.dropped += dropped
        scan.ranges = ranges
        self.pub.publish(scan)

    def report(self):
        if self.dropped:
            self.get_logger().info(f'{self.dropped} body points dropped in the last 10 s')
        self.dropped = 0


def main():
    rclpy.init()
    node = ScanBodyFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

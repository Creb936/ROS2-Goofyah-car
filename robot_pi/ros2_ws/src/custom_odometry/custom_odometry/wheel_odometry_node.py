#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node

from std_msgs.msg import Int64MultiArray
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped

from tf2_ros import TransformBroadcaster


class WheelOdometryNode(Node):

    def __init__(self):
        super().__init__('wheel_odometry_node')

        # Robot parameters
        self.declare_parameter('wheel_diameter', 0.068)
        self.declare_parameter('wheel_separation', 0.211115)
        self.declare_parameter('encoder_cpr', 1982.0)

        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('publish_tf', True)

        self.wheel_diameter = float(
            self.get_parameter('wheel_diameter').value
        )
        self.wheel_separation = float(
            self.get_parameter('wheel_separation').value
        )
        self.encoder_cpr = float(
            self.get_parameter('encoder_cpr').value
        )

        self.odom_frame = str(
            self.get_parameter('odom_frame').value
        )
        self.base_frame = str(
            self.get_parameter('base_frame').value
        )
        self.publish_tf = bool(
            self.get_parameter('publish_tf').value
        )

        # Derived value
        self.wheel_circumference = math.pi * self.wheel_diameter
        self.meters_per_tick = (
            self.wheel_circumference / self.encoder_cpr
        )

        # Robot pose
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0

        # Velocity
        self.linear_velocity = 0.0
        self.angular_velocity = 0.0

        # Timing
        self.last_time = None

        # ROS interfaces
        self.subscription = self.create_subscription(
            Int64MultiArray,
            '/encoder_ticks',
            self.encoder_callback,
            10
        )

        self.odom_publisher = self.create_publisher(
            Odometry,
            '/odom',
            10
        )

        self.tf_broadcaster = TransformBroadcaster(self)

        self.get_logger().info(
            f'Wheel odometry started | '
            f'wheel_diameter={self.wheel_diameter:.6f} m | '
            f'wheel_separation={self.wheel_separation:.6f} m | '
            f'encoder_cpr={self.encoder_cpr:.1f}'
        )

        self.get_logger().info(
            f'wheel_circumference={self.wheel_circumference:.6f} m | '
            f'meters_per_tick={self.meters_per_tick:.9f} m'
        )

    def encoder_callback(self, msg: Int64MultiArray):

        if len(msg.data) < 5:
            self.get_logger().warning(
                'Invalid encoder message: expected 5 values'
            )
            return

        # Message format:
        #
        # [0] ESP32 time_ms
        # [1] left_ticks
        # [2] right_ticks
        # [3] delta_left
        # [4] delta_right

        delta_left_ticks = float(msg.data[3])
        delta_right_ticks = float(msg.data[4])

        # Convert ticks → meters
        delta_left = (
            delta_left_ticks * self.meters_per_tick
        )
        delta_right = (
            delta_right_ticks * self.meters_per_tick
        )

        # Differential-drive kinematics
        delta_s = (
            delta_left + delta_right
        ) / 2.0

        delta_theta = (
            delta_right - delta_left
        ) / self.wheel_separation

        # ROS time
        current_time = self.get_clock().now()

        if self.last_time is None:
            self.last_time = current_time
            return

        dt = (
            current_time - self.last_time
        ).nanoseconds / 1e9

        self.last_time = current_time

        if dt <= 0.0:
            return

        # Midpoint integration
        theta_mid = self.theta + delta_theta / 2.0

        self.x += delta_s * math.cos(theta_mid)
        self.y += delta_s * math.sin(theta_mid)
        self.theta += delta_theta

        # Normalize theta to [-pi, pi]
        self.theta = math.atan2(
            math.sin(self.theta),
            math.cos(self.theta)
        )

        # Velocities
        self.linear_velocity = delta_s / dt
        self.angular_velocity = delta_theta / dt

        # Publish odometry
        self.publish_odom(current_time)

    def publish_odom(self, current_time):

        # Quaternion corresponding to yaw = theta
        half_theta = self.theta / 2.0

        qx = 0.0
        qy = 0.0
        qz = math.sin(half_theta)
        qw = math.cos(half_theta)

        # Odometry message
        odom = Odometry()

        odom.header.stamp = current_time.to_msg()
        odom.header.frame_id = self.odom_frame

        odom.child_frame_id = self.base_frame

        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0

        odom.pose.pose.orientation.x = qx
        odom.pose.pose.orientation.y = qy
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw

        odom.twist.twist.linear.x = self.linear_velocity
        odom.twist.twist.linear.y = 0.0
        odom.twist.twist.angular.z = self.angular_velocity

        self.odom_publisher.publish(odom)

        # Publish odom → base_link
        if self.publish_tf:

            transform = TransformStamped()

            transform.header.stamp = current_time.to_msg()
            transform.header.frame_id = self.odom_frame
            transform.child_frame_id = self.base_frame

            transform.transform.translation.x = self.x
            transform.transform.translation.y = self.y
            transform.transform.translation.z = 0.0

            transform.transform.rotation.x = qx
            transform.transform.rotation.y = qy
            transform.transform.rotation.z = qz
            transform.transform.rotation.w = qw

            self.tf_broadcaster.sendTransform(transform)


def main(args=None):

    rclpy.init(args=args)

    node = WheelOdometryNode()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

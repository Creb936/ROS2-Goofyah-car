#!/usr/bin/env python3
"""cmd_vel -> wheel RPM, with closed-loop wheel speed control on the Pi.

The ESP32 firmware maps the RPM setpoint to PWM with a fixed ratio (open loop), so
under load the wheels turn much slower than commanded (in-place turns reach ~30 %).
This node closes the loop: it measures each wheel's speed from /encoder_ticks and
adjusts the RPM it sends to the ESP32 with a feed-forward + PI controller, so the
wheels track the speed Nav2 asked for.

/cmd_vel --> target RPM --> PI (+ encoder feedback) --> /esp32_rpm_command "V L R"
                                    ^ /encoder_ticks [t_ms, L, R, dL, dR]

Debug: /wheel_rpm (Float32MultiArray) =
    [target_L, measured_L, command_L, target_R, measured_R, command_R]
"""

import math
import time

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist, TwistStamped
from std_msgs.msg import Float32MultiArray, Int64MultiArray, String


class WheelPI:
    """Feed-forward + PI speed controller for one wheel (all values in RPM)."""

    def __init__(self, node):
        self.n = node
        self.integral = 0.0
        self.measured = 0.0
        self.command = 0.0

    def reset(self):
        self.integral = 0.0
        self.command = 0.0

    def update(self, target, dt):
        n = self.n
        if abs(target) < 0.05:
            self.reset()
            return 0.0
        error = target - self.measured
        unsat = n.ff_gain * target + n.kp * error + self.integral + n.ki * error * dt
        # Static friction: a moving setpoint always gets at least min_rpm
        if abs(unsat) < n.min_rpm:
            unsat = math.copysign(n.min_rpm, target)
        cmd = max(-n.max_rpm, min(n.max_rpm, unsat))
        # Anti-windup: only integrate when not pushing further into saturation
        if cmd == unsat or (cmd > 0) != (error > 0):
            self.integral += n.ki * error * dt
            lim = n.integral_limit
            self.integral = max(-lim, min(lim, self.integral))
        self.command = cmd
        return cmd


class CmdVelToRPM(Node):
    def __init__(self):
        super().__init__('cmd_vel_to_rpm')

        # Robot geometry
        self.declare_parameter('wheel_radius', 0.034)
        self.declare_parameter('wheel_separation', 0.226)
        self.declare_parameter('max_rpm', 115.0)
        self.declare_parameter('encoder_cpr', 1982.0)

        # "twist" or "twist_stamped"
        self.declare_parameter('cmd_vel_type', 'twist')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('command_topic', '/esp32_rpm_command')
        self.declare_parameter('encoder_topic', '/encoder_ticks')
        self.declare_parameter('cmd_timeout', 0.35)

        # Closed-loop speed control
        self.declare_parameter('closed_loop', True)
        self.declare_parameter('ff_gain', 1.0)           # command = ff_gain * target + PI
        self.declare_parameter('kp', 0.8)
        self.declare_parameter('ki', 6.0)                # RPM per (RPM * s)
        self.declare_parameter('integral_limit', 80.0)   # RPM
        self.declare_parameter('min_rpm', 12.0)          # breakaway command when moving
        self.declare_parameter('speed_filter', 0.4)      # EMA weight of a new speed sample
        self.declare_parameter('encoder_timeout', 0.3)   # s, fall back to open loop

        g = lambda name: self.get_parameter(name).value  # noqa: E731
        self.wheel_radius = float(g('wheel_radius'))
        self.wheel_separation = float(g('wheel_separation'))
        self.max_rpm = float(g('max_rpm'))
        self.encoder_cpr = float(g('encoder_cpr'))
        self.cmd_vel_type = str(g('cmd_vel_type'))
        self.cmd_timeout = float(g('cmd_timeout'))
        self.closed_loop = bool(g('closed_loop'))
        self.ff_gain = float(g('ff_gain'))
        self.kp = float(g('kp'))
        self.ki = float(g('ki'))
        self.integral_limit = float(g('integral_limit'))
        self.min_rpm = float(g('min_rpm'))
        self.speed_filter = float(g('speed_filter'))
        self.encoder_timeout = float(g('encoder_timeout'))
        cmd_vel_topic = str(g('cmd_vel_topic'))
        command_topic = str(g('command_topic'))
        encoder_topic = str(g('encoder_topic'))

        if self.wheel_radius <= 0.0:
            raise ValueError('wheel_radius must be positive')
        if self.wheel_separation <= 0.0:
            raise ValueError('wheel_separation must be positive')
        if not 0.0 < self.max_rpm <= 115.0:
            raise ValueError('max_rpm must be greater than 0 and <= 115')

        if self.cmd_vel_type == 'twist':
            msg_type = Twist
        elif self.cmd_vel_type == 'twist_stamped':
            msg_type = TwistStamped
        else:
            raise ValueError('cmd_vel_type must be twist or twist_stamped')

        # This node calculates commands but does not open serial.
        self.command_pub = self.create_publisher(String, command_topic, 10)
        self.debug_pub = self.create_publisher(Float32MultiArray, '/wheel_rpm', 10)
        self.create_subscription(msg_type, cmd_vel_topic, self.cmd_vel_callback, 10)
        self.create_subscription(Int64MultiArray, encoder_topic, self.encoder_callback, 50)

        self.left = WheelPI(self)
        self.right = WheelPI(self)
        self.target = (0.0, 0.0)
        self.last_cmd_time = None
        self.last_enc_time = None      # monotonic time of the last encoder packet
        self.last_esp_ms = None
        self.stop_sent = True

        # Watchdog (cmd_vel timeout) and open-loop fallback when encoders go quiet
        self.create_timer(0.05, self.watchdog_callback)

        self.get_logger().info(f'Listening on {cmd_vel_topic} ({self.cmd_vel_type}), '
                               f'encoder feedback on {encoder_topic}')
        self.get_logger().info(f'Publishing serial commands on {command_topic}')
        self.get_logger().info(
            f'Wheel radius={self.wheel_radius:.3f} m, separation={self.wheel_separation:.3f} m, '
            f'max RPM={self.max_rpm:.1f}')
        self.get_logger().info(
            f'Speed control: {"closed loop" if self.closed_loop else "open loop"} '
            f'(ff={self.ff_gain}, kp={self.kp}, ki={self.ki}, min_rpm={self.min_rpm})')

    # ------------------------------------------------------------------
    def publish_rpm_command(self, left_rpm, right_rpm):
        msg = String()
        msg.data = f'V {left_rpm:.2f} {right_rpm:.2f}'
        self.command_pub.publish(msg)

    def encoder_ok(self):
        return (self.last_enc_time is not None
                and time.monotonic() - self.last_enc_time < self.encoder_timeout)

    def cmd_vel_callback(self, msg):
        twist = msg.twist if isinstance(msg, TwistStamped) else msg
        vx = float(twist.linear.x)      # m/s
        wz = float(twist.angular.z)     # rad/s
        if not math.isfinite(vx) or not math.isfinite(wz):
            self.get_logger().warning('Ignoring non-finite cmd_vel')
            return

        # Differential-drive inverse kinematics, wheel m/s -> RPM
        half_track = self.wheel_separation / 2.0
        conversion = 60.0 / (2.0 * math.pi * self.wheel_radius)
        left_rpm = (vx - wz * half_track) * conversion
        right_rpm = (vx + wz * half_track) * conversion

        # Scale both wheels together to preserve curvature
        peak_rpm = max(abs(left_rpm), abs(right_rpm))
        if peak_rpm > self.max_rpm:
            scale = self.max_rpm / peak_rpm
            left_rpm *= scale
            right_rpm *= scale
        if abs(left_rpm) < 0.05:
            left_rpm = 0.0
        if abs(right_rpm) < 0.05:
            right_rpm = 0.0

        self.target = (left_rpm, right_rpm)
        self.last_cmd_time = time.monotonic()
        stopping = left_rpm == 0.0 and right_rpm == 0.0

        if stopping:
            # Stop immediately, independent of the control loop
            self.left.reset()
            self.right.reset()
            if not self.stop_sent:
                self.publish_rpm_command(0.0, 0.0)
            self.stop_sent = True
        elif not (self.closed_loop and self.encoder_ok()):
            # Open loop: send the setpoint as before
            self.publish_rpm_command(left_rpm, right_rpm)
            self.stop_sent = False
        # In closed loop the encoder callback sends the commands (50 Hz)

    def encoder_callback(self, msg):
        if len(msg.data) < 5:
            return
        esp_ms, d_left, d_right = int(msg.data[0]), int(msg.data[3]), int(msg.data[4])
        now = time.monotonic()
        prev_ms = self.last_esp_ms
        self.last_esp_ms = esp_ms
        self.last_enc_time = now
        if prev_ms is None:
            return
        dt = (esp_ms - prev_ms) / 1000.0
        if not 0.0 < dt < 0.5:
            return

        # Measured wheel speed (RPM), low-pass filtered
        k = 60.0 / (self.encoder_cpr * dt)
        a = self.speed_filter
        self.left.measured += a * (d_left * k - self.left.measured)
        self.right.measured += a * (d_right * k - self.right.measured)

        if not self.closed_loop:
            return
        t_left, t_right = self.target
        if t_left == 0.0 and t_right == 0.0:
            return
        cmd_left = self.left.update(t_left, dt)
        cmd_right = self.right.update(t_right, dt)
        self.publish_rpm_command(cmd_left, cmd_right)
        self.stop_sent = False

        dbg = Float32MultiArray()
        dbg.data = [float(t_left), float(self.left.measured), float(cmd_left),
                    float(t_right), float(self.right.measured), float(cmd_right)]
        self.debug_pub.publish(dbg)

    def watchdog_callback(self):
        if self.last_cmd_time is None:
            return
        moving = self.target != (0.0, 0.0)
        if time.monotonic() - self.last_cmd_time > self.cmd_timeout and moving:
            self.target = (0.0, 0.0)
            self.left.reset()
            self.right.reset()
            self.publish_rpm_command(0.0, 0.0)
            self.stop_sent = True
            self.get_logger().warning('cmd_vel timeout: sent V 0.00 0.00')
        elif moving and self.closed_loop and not self.encoder_ok():
            # Encoders went quiet: keep the wheels alive with the open-loop setpoint
            self.publish_rpm_command(*self.target)
            self.stop_sent = False


def main(args=None):
    rclpy.init(args=args)
    node = CmdVelToRPM()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

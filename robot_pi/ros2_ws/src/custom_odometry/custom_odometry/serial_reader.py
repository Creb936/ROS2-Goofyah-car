#!/usr/bin/env python3

import math
import re
import time

import rclpy
from rclpy.node import Node

import serial
from serial import SerialException

from std_msgs.msg import Int64MultiArray, String


DEFAULT_PORT = (
    "/dev/serial/by-id/"
    "usb-1a86_USB_Serial-if00-port0"
)

MAX_RPM = 115.0
RPM_COMMAND_TIMEOUT = 0.5

# Accepted command:
# V 60.00 60.00
RPM_COMMAND_PATTERN = re.compile(
    r"V\s+(-?\d+(?:\.\d+)?)\s+(-?\d+(?:\.\d+)?)"
)


class SerialReader(Node):

    def __init__(self):
        super().__init__("serial_reader")

        # ----------------------------------------------------
        # PARAMETERS
        # ----------------------------------------------------

        self.declare_parameter(
            "serial_port",
            DEFAULT_PORT
        )

        self.declare_parameter(
            "serial_baudrate",
            115200
        )

        self.declare_parameter(
            "serial_timeout",
            0.05
        )

        self.declare_parameter(
            "rpm_command_topic",
            "/esp32_rpm_command"
        )

        self.declare_parameter(
            "rpm_command_timeout",
            RPM_COMMAND_TIMEOUT
        )

        self.serial_port = str(
            self.get_parameter("serial_port").value
        )

        self.serial_baudrate = int(
            self.get_parameter("serial_baudrate").value
        )

        self.serial_timeout = float(
            self.get_parameter("serial_timeout").value
        )

        self.rpm_command_topic = str(
            self.get_parameter("rpm_command_topic").value
        )

        self.rpm_command_timeout = float(
            self.get_parameter("rpm_command_timeout").value
        )

        # ----------------------------------------------------
        # SERIAL HANDLE
        # This node owns the ESP32 serial connection.
        # Do not open the same port in another node.
        # ----------------------------------------------------

        self.serial = None

        self.next_reconnect_time = 0.0
        self.reconnect_interval = 1.0

        # ----------------------------------------------------
        # STATISTICS
        # ----------------------------------------------------

        self.packet_count = 0
        self.last_log_time = time.monotonic()

        self.last_rpm_command_time = None
        self.last_rpm_command_is_zero = True

        # ----------------------------------------------------
        # ENCODER PUBLISHER
        # Preserve the existing topic and message type.
        # ----------------------------------------------------

        self.encoder_publisher = self.create_publisher(
            Int64MultiArray,
            "/encoder_ticks",
            10
        )


        # ----------------------------------------------------
        # RPM COMMAND SUBSCRIBER
        # Receives commands from cmd_vel_to_rpm.py.
        # ----------------------------------------------------

        self.rpm_command_subscriber = self.create_subscription(
            String,
            self.rpm_command_topic,
            self.rpm_command_callback,
            10
        )

        # ----------------------------------------------------
        # TIMERS
        # ----------------------------------------------------

        self.serial_timer = self.create_timer(
            0.01,
            self.read_serial
        )

        self.watchdog_timer = self.create_timer(
            0.05,
            self.check_rpm_command_watchdog
        )

        # ----------------------------------------------------
        # STARTUP
        # ----------------------------------------------------

        self.get_logger().info(
            f"Opening ESP32: {self.serial_port} "
            f"@ {self.serial_baudrate}"
        )

        self.get_logger().info(
            f"RPM command topic: {self.rpm_command_topic}"
        )

        self.connect_serial()

    # ========================================================
    # SERIAL CONNECTION
    # ========================================================

    def connect_serial(self):
        """Open or reconnect to the ESP32."""

        now = time.monotonic()

        if now < self.next_reconnect_time:
            return

        self.next_reconnect_time = (
            now + self.reconnect_interval
        )

        if self.serial is not None:
            try:
                if self.serial.is_open:
                    self.serial.close()
            except Exception:
                pass

            self.serial = None

        try:
            self.serial = serial.Serial(
                port=self.serial_port,
                baudrate=self.serial_baudrate,
                timeout=self.serial_timeout,
                write_timeout=0.1
            )

            self.get_logger().info(
                f"ESP32 serial connected: {self.serial_port}"
            )

        except (SerialException, OSError) as exc:
            self.serial = None

            self.get_logger().warning(
                f"Cannot open ESP32 serial: {exc}"
            )

    # ========================================================
    # SERIAL WRITE
    # ========================================================

    def write_serial_command(self, command):
        """
        Send one newline-terminated command to ESP32.

        Returns True on success, False on failure.
        """

        if self.serial is None or not self.serial.is_open:
            self.get_logger().warning(
                "ESP32 serial is not connected; "
                "RPM command was not sent"
            )
            return False

        try:
            payload = (command + "\n").encode("ascii")

            self.serial.write(payload)

            return True

        except (SerialException, OSError) as exc:
            self.get_logger().error(
                f"ESP32 serial write failed: {exc}"
            )

            try:
                self.serial.close()
            except Exception:
                pass

            self.serial = None

            return False

    # ========================================================
    # RPM COMMAND CALLBACK
    # ========================================================

    def rpm_command_callback(self, msg):
        """
        Receive:
            V <left_rpm> <right_rpm>

        Example:
            V 60.00 60.00

        The ESP32 performs the PI speed control.
        This node only transports the setpoints.
        """

        command = msg.data.strip()

        match = RPM_COMMAND_PATTERN.fullmatch(command)

        if match is None:
            self.get_logger().warning(
                f"Rejected invalid RPM command: {command}"
            )
            return

        try:
            left_rpm = float(match.group(1))
            right_rpm = float(match.group(2))

        except ValueError:
            self.get_logger().warning(
                f"Rejected non-numeric RPM command: {command}"
            )
            return

        # Reject NaN, infinity or unreasonable RPM values.
        if not (
            math.isfinite(left_rpm)
            and math.isfinite(right_rpm)
        ):
            self.get_logger().warning(
                "Rejected non-finite RPM command"
            )
            return

        if (
            abs(left_rpm) > MAX_RPM
            or abs(right_rpm) > MAX_RPM
        ):
            self.get_logger().warning(
                f"Rejected RPM above limit ({MAX_RPM:.1f}): "
                f"L={left_rpm:.2f}, R={right_rpm:.2f}"
            )
            return

        # Normalize formatting before sending to ESP32.
        serial_command = (
            f"V {left_rpm:.2f} {right_rpm:.2f}"
        )

        success = self.write_serial_command(
            serial_command
        )

        if not success:
            return

        # Update watchdog only after successful transmission.
        self.last_rpm_command_time = time.monotonic()

        self.last_rpm_command_is_zero = (
            abs(left_rpm) < 0.05
            and abs(right_rpm) < 0.05
        )


    # ========================================================
    # RPM COMMAND WATCHDOG
    # ========================================================

    def check_rpm_command_watchdog(self):
        """
        If RPM commands stop arriving while the robot is moving,
        send V 0 0 once.

        This watchdog requires this ROS node to remain alive.
        A firmware-side watchdog on the ESP32 is also recommended.
        """

        if self.last_rpm_command_time is None:
            return

        if self.last_rpm_command_is_zero:
            return

        elapsed = (
            time.monotonic()
            - self.last_rpm_command_time
        )

        if elapsed <= self.rpm_command_timeout:
            return

        success = self.write_serial_command(
            "V 0.00 0.00"
        )

        if success:
            self.last_rpm_command_time = time.monotonic()
            self.last_rpm_command_is_zero = True

            self.get_logger().warning(
                "RPM command timeout: sent V 0.00 0.00"
            )

    # ========================================================
    # SERIAL READER
    # ========================================================

    def read_serial(self):
        """Read ODOM packets from ESP32."""

        # Reconnect if disconnected.
        if self.serial is None or not self.serial.is_open:
            self.connect_serial()
            return

        try:
            raw_line = self.serial.readline()

            if not raw_line:
                return

            line = raw_line.decode(
                "utf-8",
                errors="ignore"
            ).strip()

            # Ignore debug text and unrelated lines.
            if not line.startswith("ODOM,"):
                return

            parts = line.split(",")

            # Expected format:
            # ODOM,time_ms,left_ticks,right_ticks,
            #      delta_left,delta_right

            if len(parts) != 6:
                self.get_logger().warning(
                    f"Invalid ODOM packet: {line}"
                )
                return

            try:
                esp_time_ms = int(parts[1])
                left_ticks = int(parts[2])
                right_ticks = int(parts[3])
                delta_left = int(parts[4])
                delta_right = int(parts[5])

            except ValueError:
                self.get_logger().warning(
                    f"Invalid numeric ODOM packet: {line}"
                )
                return

            # Publish encoder data.
            msg = Int64MultiArray()

            msg.data = [
                esp_time_ms,
                left_ticks,
                right_ticks,
                delta_left,
                delta_right
            ]

            self.encoder_publisher.publish(msg)

            self.packet_count += 1

            # Log approximately once per second.
            now = time.monotonic()

            if now - self.last_log_time >= 1.0:
                self.get_logger().info(
                    f"ESP32 OK | packets={self.packet_count} | "
                    f"L={left_ticks} | R={right_ticks}"
                )

                self.packet_count = 0
                self.last_log_time = now

        except (SerialException, OSError) as exc:
            self.get_logger().error(
                f"ESP32 serial disconnected: {exc}"
            )

            try:
                if self.serial is not None:
                    self.serial.close()
            except Exception:
                pass

            self.serial = None

        except Exception as exc:
            self.get_logger().error(
                f"Serial reader error: {exc}"
            )

    # ========================================================
    # CLEAN SHUTDOWN
    # ========================================================

    def destroy_node(self):
        """Close Serial cleanly."""

        if self.serial is not None:
            try:
                if self.serial.is_open:
                    self.serial.close()
            except Exception:
                pass

            self.serial = None

        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)

    node = SerialReader()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

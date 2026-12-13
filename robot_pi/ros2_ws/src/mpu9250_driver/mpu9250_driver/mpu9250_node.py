#!/usr/bin/env python3
"""MPU9250 (MPU6500 + AK8963) I2C driver for ROS 2.

Publishes:
  imu/data_raw  sensor_msgs/Imu            (no orientation; gyro bias removed)
  imu/mag       sensor_msgs/MagneticField  (only when the AK8963 answers)

Wiring (Raspberry Pi 5 header): VCC->pin 1 (3.3 V), GND->pin 6,
SDA->pin 3 (GPIO2), SCL->pin 5 (GPIO3), AD0->GND (address 0x68).
"""
import math
import struct
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Imu, MagneticField
from smbus2 import SMBus

# MPU6500 / MPU9250 registers
SMPLRT_DIV = 0x19
CONFIG = 0x1A
GYRO_CONFIG = 0x1B
ACCEL_CONFIG = 0x1C
ACCEL_CONFIG2 = 0x1D
INT_PIN_CFG = 0x37
ACCEL_XOUT_H = 0x3B
USER_CTRL = 0x6A
PWR_MGMT_1 = 0x6B
PWR_MGMT_2 = 0x6C
WHO_AM_I = 0x75
# 0x71 MPU9250, 0x73 MPU9255, 0x70 MPU6500 (common clone, no magnetometer), 0x68 MPU6050/9150
KNOWN_WHO_AM_I = {0x71: 'MPU9250', 0x73: 'MPU9255', 0x70: 'MPU6500', 0x68: 'MPU6050/9150'}

# AK8963 magnetometer (reachable through I2C bypass)
AK8963_ADDR = 0x0C
AK_WIA = 0x00
AK_ST1 = 0x02
AK_HXL = 0x03
AK_CNTL1 = 0x0A
AK_ASAX = 0x10

G = 9.80665
GYRO_FS = {250: (0x00, 131.0), 500: (0x08, 65.5), 1000: (0x10, 32.8), 2000: (0x18, 16.4)}
ACCEL_FS = {2: (0x00, 16384.0), 4: (0x08, 8192.0), 8: (0x10, 4096.0), 16: (0x18, 2048.0)}


class Mpu9250Node(Node):
    def __init__(self):
        super().__init__('mpu9250')
        self.declare_parameter('i2c_bus', 1)
        self.declare_parameter('address', 0x68)
        self.declare_parameter('frame_id', 'imu_link')
        self.declare_parameter('rate', 100.0)
        self.declare_parameter('gyro_range_dps', 250)
        self.declare_parameter('accel_range_g', 2)
        self.declare_parameter('calibration_samples', 300)
        self.declare_parameter('use_mag', True)
        # Standard deviations used for the message covariances
        self.declare_parameter('gyro_stddev', 0.005)    # rad/s
        self.declare_parameter('accel_stddev', 0.05)    # m/s^2
        self.declare_parameter('mag_stddev', 1.0e-6)    # T

        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.frame_id = p('frame_id')
        self.addr = int(p('address'))
        self.bus = SMBus(int(p('i2c_bus')))
        gyro_reg, self.gyro_lsb = GYRO_FS[int(p('gyro_range_dps'))]
        accel_reg, self.accel_lsb = ACCEL_FS[int(p('accel_range_g'))]
        self.gyro_cov = p('gyro_stddev') ** 2
        self.accel_cov = p('accel_stddev') ** 2
        self.mag_cov = p('mag_stddev') ** 2

        self.init_mpu(gyro_reg, accel_reg)
        self.has_mag = bool(p('use_mag')) and self.init_mag()
        self.gyro_bias = self.calibrate_gyro(int(p('calibration_samples')))

        self.imu_pub = self.create_publisher(Imu, 'imu/data_raw', 10)
        self.mag_pub = self.create_publisher(MagneticField, 'imu/mag', 10) if self.has_mag else None
        self.errors = 0
        self.create_timer(1.0 / float(p('rate')), self.tick)
        self.get_logger().info(
            f'publishing imu/data_raw at {p("rate"):.0f} Hz, frame {self.frame_id}, '
            f'magnetometer {"on" if self.has_mag else "off"}')

    # -- setup ---------------------------------------------------------------
    def w(self, reg, val, addr=None, retries=5):
        for attempt in range(retries):
            try:
                self.bus.write_byte_data(self.addr if addr is None else addr, reg, val)
                return
            except OSError:
                # The chip NACKs for a while after a reset or on a noisy bus
                if attempt == retries - 1:
                    raise
                time.sleep(0.05)

    def init_mpu(self, gyro_reg, accel_reg):
        who = self.bus.read_byte_data(self.addr, WHO_AM_I)
        name = KNOWN_WHO_AM_I.get(who)
        if name is None:
            raise RuntimeError(f'unexpected WHO_AM_I 0x{who:02X} at 0x{self.addr:02X}')
        self.get_logger().info(f'found {name} (WHO_AM_I 0x{who:02X}) at 0x{self.addr:02X}')
        self.w(PWR_MGMT_1, 0x80)          # reset
        time.sleep(0.2)
        self.w(PWR_MGMT_1, 0x01)          # wake, PLL clock
        self.w(PWR_MGMT_2, 0x00)          # all axes on
        self.w(CONFIG, 0x03)              # gyro DLPF 41 Hz
        self.w(SMPLRT_DIV, 0x04)          # 1 kHz / (1 + 4) = 200 Hz internal
        self.w(GYRO_CONFIG, gyro_reg)
        self.w(ACCEL_CONFIG, accel_reg)
        self.w(ACCEL_CONFIG2, 0x03)       # accel DLPF 41 Hz
        self.w(USER_CTRL, 0x00)           # I2C master off ...
        self.w(INT_PIN_CFG, 0x02)         # ... and bypass on, so the AK8963 is on the Pi bus
        time.sleep(0.05)

    def init_mag(self):
        try:
            wia = self.bus.read_byte_data(AK8963_ADDR, AK_WIA)
        except OSError:
            self.get_logger().warn('AK8963 magnetometer not found (MPU6500 clone?) - mag disabled')
            return False
        if wia != 0x48:
            self.get_logger().warn(f'AK8963 WIA 0x{wia:02X} != 0x48 - mag disabled')
            return False
        self.w(AK_CNTL1, 0x00, AK8963_ADDR)   # power down
        time.sleep(0.01)
        self.w(AK_CNTL1, 0x0F, AK8963_ADDR)   # fuse ROM access
        time.sleep(0.01)
        asa = self.bus.read_i2c_block_data(AK8963_ADDR, AK_ASAX, 3)
        self.mag_adj = [((a - 128) * 0.5 / 128.0 + 1.0) for a in asa]
        self.w(AK_CNTL1, 0x00, AK8963_ADDR)
        time.sleep(0.01)
        self.w(AK_CNTL1, 0x16, AK8963_ADDR)   # 16-bit output, continuous mode 2 (100 Hz)
        time.sleep(0.01)
        return True

    def read_raw(self):
        d = self.bus.read_i2c_block_data(self.addr, ACCEL_XOUT_H, 14)
        ax, ay, az, _t, gx, gy, gz = struct.unpack('>7h', bytes(d))
        return ax, ay, az, gx, gy, gz

    def calibrate_gyro(self, n):
        self.get_logger().info(f'calibrating gyro bias over {n} samples - keep the robot still')
        s = [0.0, 0.0, 0.0]
        for _ in range(n):
            _, _, _, gx, gy, gz = self.read_raw()
            s[0] += gx; s[1] += gy; s[2] += gz
            time.sleep(0.005)
        bias = [v / n for v in s]
        self.get_logger().info(
            'gyro bias [deg/s]: ' + ', '.join(f'{b / self.gyro_lsb:.3f}' for b in bias))
        return bias

    # -- loop ----------------------------------------------------------------
    def tick(self):
        try:
            ax, ay, az, gx, gy, gz = self.read_raw()
        except OSError as e:
            self.errors += 1
            if self.errors % 50 == 1:
                self.get_logger().warn(f'I2C read failed ({self.errors}): {e}')
            return
        now = self.get_clock().now().to_msg()
        g2r = math.pi / 180.0 / self.gyro_lsb
        a2m = G / self.accel_lsb

        m = Imu()
        m.header.stamp = now
        m.header.frame_id = self.frame_id
        m.orientation_covariance[0] = -1.0          # no orientation from the raw driver
        m.angular_velocity.x = (gx - self.gyro_bias[0]) * g2r
        m.angular_velocity.y = (gy - self.gyro_bias[1]) * g2r
        m.angular_velocity.z = (gz - self.gyro_bias[2]) * g2r
        m.linear_acceleration.x = ax * a2m
        m.linear_acceleration.y = ay * a2m
        m.linear_acceleration.z = az * a2m
        for i in (0, 4, 8):
            m.angular_velocity_covariance[i] = self.gyro_cov
            m.linear_acceleration_covariance[i] = self.accel_cov
        self.imu_pub.publish(m)

        if self.has_mag:
            self.publish_mag(now)

    def publish_mag(self, stamp):
        try:
            if not self.bus.read_byte_data(AK8963_ADDR, AK_ST1) & 0x01:
                return
            d = self.bus.read_i2c_block_data(AK8963_ADDR, AK_HXL, 7)  # HX..HZ + ST2
        except OSError:
            return
        if d[6] & 0x08:          # magnetic overflow
            return
        mx, my, mz = struct.unpack('<3h', bytes(d[:6]))
        k = 0.15e-6              # T per LSB in 16-bit mode
        mx, my, mz = mx * self.mag_adj[0] * k, my * self.mag_adj[1] * k, mz * self.mag_adj[2] * k
        f = MagneticField()
        f.header.stamp = stamp
        f.header.frame_id = self.frame_id
        # AK8963 axes differ from the accel/gyro axes: x<->y swapped, z inverted
        f.magnetic_field.x = my
        f.magnetic_field.y = mx
        f.magnetic_field.z = -mz
        for i in (0, 4, 8):
            f.magnetic_field_covariance[i] = self.mag_cov
        self.mag_pub.publish(f)


def main():
    rclpy.init()
    node = Mpu9250Node()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.bus.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

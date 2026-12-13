#!/usr/bin/env python3
"""IMU-guided moves: straight D, turn left 90 deg + D, turn right 90 deg + D.

Heading comes from integrating the MPU9250 gyro (/imu/data_raw, bias removed by the
driver) rotated into base_link with the URDF mount TF, so any mounting works; distance
comes from wheel odometry (/odom). Publishes /cmd_vel directly.
Usage: python3 imu_drive_test.py [distance_m] [square|straight]
       python3 imu_drive_test.py <angle_deg> turn [wheel_separation_in_use]
       python3 imu_drive_test.py <angle_deg> turns [wheel_separation_in_use]  (left, right, left, right)
"""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import Imu
import tf2_ros

DIST = float(sys.argv[1]) if len(sys.argv) > 1 else 0.10
MODE = sys.argv[2] if len(sys.argv) > 2 else 'square'
V = 0.08            # m/s forward
K_HEAD = 2.0        # heading hold gain while driving
W_MAX = 0.8         # rad/s
W_MIN = 0.35        # rad/s, enough to overcome static friction when turning
YAW_TOL = math.radians(2.0)
SEG_TIMEOUT = 15.0


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Abort(Exception):
    pass


class Drive(Node):
    def __init__(self):
        super().__init__('imu_drive_test')
        self.yaw = 0.0          # integrated gyro z
        self.wz = 0.0
        self.t_imu = None
        self.imu_n = 0
        self.odom = None
        self.ekf = None
        self.odom_cum = 0.0
        self._oy = None
        self.zrow = None        # base_link z axis expressed in imu_link
        self.tf = tf2_ros.Buffer()
        self.tfl = tf2_ros.TransformListener(self.tf, self)
        self.create_subscription(Imu, '/imu/data_raw', self.on_imu, 200)
        self.create_subscription(Odometry, '/odom', self.on_odom, 50)
        self.create_subscription(Odometry, '/odometry/filtered', lambda m: setattr(self, 'ekf', m), 50)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)

    def mount(self):
        """Third row of R(base<-imu): base yaw rate = zrow . gyro."""
        q = self.tf.lookup_transform('base_link', 'imu_link', Time()).transform.rotation
        x, y, z, w = q.x, q.y, q.z, q.w
        self.zrow = (2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y))

    def on_imu(self, m):
        if self.zrow is None:
            return
        g = m.angular_velocity
        wz = self.zrow[0] * g.x + self.zrow[1] * g.y + self.zrow[2] * g.z
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.t_imu is not None:
            dt = t - self.t_imu
            if 0.0 < dt < 0.5:
                self.yaw += 0.5 * (self.wz + wz) * dt
        self.t_imu = t
        self.wz = wz
        self.imu_n += 1

    def on_odom(self, m):
        self.odom = m
        y = self.odom_yaw(m)
        if self._oy is not None:
            self.odom_cum += wrap(y - self._oy)
        self._oy = y

    def cmd(self, v, w):
        t = Twist()
        t.linear.x = v
        t.angular.z = w
        self.pub.publish(t)

    def stop(self, secs=0.5):
        end = time.time() + secs
        while time.time() < end:
            self.cmd(0.0, 0.0)
            rclpy.spin_once(self, timeout_sec=0.02)

    def odom_xy(self):
        p = self.odom.pose.pose.position
        return p.x, p.y

    def odom_yaw(self, msg=None):
        q = (msg or self.odom).pose.pose.orientation
        return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def turn_to(self, target):
        t0 = time.time()
        still_since = None
        while True:
            rclpy.spin_once(self, timeout_sec=0.01)
            err = target - self.yaw
            if abs(err) < YAW_TOL:
                break
            w = max(W_MIN, min(W_MAX, 1.5 * abs(err))) * (1 if err > 0 else -1)
            self.cmd(0.0, w)
            # Commanded to turn but the gyro sees nothing -> wheels lifted or stalled
            if abs(self.wz) < 0.05:
                still_since = still_since or time.time()
                if time.time() - still_since > 2.0:
                    raise Abort('gyro sees no rotation while turning (wheels lifted or stalled?)')
            else:
                still_since = None
            if time.time() - t0 > SEG_TIMEOUT:
                raise Abort('turn timeout')
        self.stop()

    def straight(self, dist, heading):
        x0, y0 = self.odom_xy()
        t0 = time.time()
        max_err = 0.0
        while True:
            rclpy.spin_once(self, timeout_sec=0.01)
            x, y = self.odom_xy()
            done = math.hypot(x - x0, y - y0)
            if done >= dist:
                break
            err = wrap(heading - self.yaw)
            max_err = max(max_err, abs(err))
            v = V if dist - done > 0.03 else 0.05
            self.cmd(v, max(-W_MAX, min(W_MAX, K_HEAD * err)))
            if time.time() - t0 > SEG_TIMEOUT:
                raise Abort('straight timeout')
        self.stop()
        return max_err


def main():
    rclpy.init()
    n = Drive()
    end = time.time() + 20
    while time.time() < end and n.zrow is None:
        rclpy.spin_once(n, timeout_sec=0.05)
        try:
            n.mount()
        except Exception:  # noqa: BLE001 - TF not there yet
            pass
    if n.zrow is None:
        print('FAIL: no TF base_link <- imu_link')
        return 1
    print('imu mount: base z axis in imu frame = (%+.2f, %+.2f, %+.2f)' % n.zrow, flush=True)
    end = time.time() + 15
    while time.time() < end and (n.imu_n < 20 or n.odom is None):
        rclpy.spin_once(n, timeout_sec=0.05)
    if n.imu_n < 20 or n.odom is None:
        print('FAIL: no /imu/data_raw or /odom')
        return 1
    n.stop(1.0)
    n.yaw = 0.0
    yaw_o0 = n.odom_yaw()
    start = n.odom_xy()
    if MODE == 'turns':
        sep = float(sys.argv[3]) if len(sys.argv) > 3 else 0.218
        ratios = []
        try:
            for k, a in enumerate((DIST, -DIST, DIST, -DIST), 1):
                y0, o0 = n.yaw, n.odom_cum
                n.turn_to(y0 + math.radians(a))
                n.stop(1.0)
                di, do = n.yaw - y0, n.odom_cum - o0
                ratios.append(do / di)
                print(f'turn {k} {"left " if a > 0 else "right"}: imu {math.degrees(di):+7.2f} deg, '
                      f'wheel odom {math.degrees(do):+7.2f} deg -> separation {sep * do / di:.4f} m', flush=True)
        except Abort as e:
            print(f'RESULT: ABORTED: {e}')
        finally:
            n.stop(1.0)
        if ratios:
            r = sum(ratios) / len(ratios)
            spread = (max(ratios) - min(ratios)) * sep
            print(f'RESULT: {len(ratios)} turns, mean wheel_separation {sep * r:.4f} m '
                  f'(spread {spread * 1000:.1f} mm)')
        n.destroy_node()
        rclpy.shutdown()
        return 0
    plan = [('straight', 0.0), ('turn left', math.pi / 2), ('straight', math.pi / 2),
            ('turn right', 0.0), ('straight', 0.0)]
    if MODE == 'straight':
        plan = [('straight', 0.0)]
    elif MODE == 'turn':
        plan = [('turn left' if DIST > 0 else 'turn right', math.radians(DIST))]
    ekf_yaw0 = n.odom_yaw(n.ekf) if n.ekf else None
    status = 'DONE'
    try:
        for name, heading in plan:
            if name == 'straight':
                p0 = n.odom_xy()
                me = n.straight(DIST, heading)
                p1 = n.odom_xy()
                print(f'{name:10s} {math.hypot(p1[0]-p0[0], p1[1]-p0[1])*100:5.1f} cm | '
                      f'imu yaw {math.degrees(n.yaw):6.1f} deg | max heading error {math.degrees(me):4.1f} deg',
                      flush=True)
            else:
                n.turn_to(heading)
                n.stop(0.5)
                print(f'{name:10s}          | imu yaw {math.degrees(n.yaw):6.1f} deg | '
                      f'odom yaw {math.degrees(wrap(n.odom_yaw() - yaw_o0)):6.1f} deg', flush=True)
    except Abort as e:
        status = f'ABORTED: {e}'
    finally:
        n.stop(1.0)
    end_xy = n.odom_xy()
    print(f'RESULT: {status}')
    print(f'  final imu yaw {math.degrees(n.yaw):.1f} deg, odom yaw {math.degrees(wrap(n.odom_yaw() - yaw_o0)):.1f} deg')
    dx, dy = end_xy[0] - start[0], end_xy[1] - start[1]
    c, s_ = math.cos(yaw_o0), math.sin(yaw_o0)
    print(f'  net displacement (odom) {math.hypot(dx, dy)*100:.1f} cm: '
          f'forward {(c*dx + s_*dy)*100:+.1f} cm, left {(-s_*dx + c*dy)*100:+.1f} cm')
    if MODE == 'turn' and status == 'DONE':
        sep = float(sys.argv[3]) if len(sys.argv) > 3 else 0.218
        n.stop(1.0)                                  # let both sources settle
        imu_turn = n.yaw
        odom_turn = wrap(n.odom_yaw() - yaw_o0)
        print(f'  turn: imu {math.degrees(imu_turn):.2f} deg, wheel odom {math.degrees(odom_turn):.2f} deg')
        print(f'  wheel_separation {sep:.4f} -> {sep * odom_turn / imu_turn:.4f} m')
    if ekf_yaw0 is not None and n.ekf:
        print(f'  ekf yaw change {math.degrees(wrap(n.odom_yaw(n.ekf) - ekf_yaw0)):.1f} deg')
    n.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())

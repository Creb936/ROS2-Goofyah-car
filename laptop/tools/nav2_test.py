#!/usr/bin/env python3
"""Nav2 smoke test: drive DIST m straight ahead, report what happened."""
import math, sys, time
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.time import Time
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus
import tf2_ros

DIST = float(sys.argv[1]) if len(sys.argv) > 1 else 0.3
TIMEOUT = 45.0


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class T(Node):
    def __init__(self):
        super().__init__('nav2_smoke_test')
        self.odom = None
        self.max_v = self.max_w = 0.0
        self.n_cmd = 0
        self.last_rpm = None
        self.n_rpm = 0
        self.create_subscription(Odometry, '/odom', lambda m: setattr(self, 'odom', m), 10)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.create_subscription(String, '/esp32_rpm_command', self.on_rpm, 10)
        self.stop_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.tf = tf2_ros.Buffer()
        self.tfl = tf2_ros.TransformListener(self.tf, self)
        self.ac = ActionClient(self, NavigateToPose, 'navigate_to_pose')

    def on_cmd(self, m):
        self.n_cmd += 1
        self.max_v = max(self.max_v, abs(m.linear.x))
        self.max_w = max(self.max_w, abs(m.angular.z))

    def on_rpm(self, m):
        self.n_rpm += 1
        if m.data.strip() not in ('V 0.00 0.00', 'V 0.00 -0.00', 'V -0.00 0.00'):
            self.last_rpm = m.data.strip()

    def map_pose(self):
        # TF can arrive from another machine; retry until the buffer has a usable stamp
        end = time.time() + 10.0
        while True:
            try:
                t = self.tf.lookup_transform('map', 'base_link', Time())
                break
            except tf2_ros.TransformException:
                if time.time() > end:
                    raise
                self.spin_for(0.1)
        tr = t.transform.translation
        return tr.x, tr.y, yaw(t.transform.rotation)

    def spin_for(self, s):
        end = time.time() + s
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)


def main():
    rclpy.init()
    n = T()
    end = time.time() + 15
    while n.odom is None and time.time() < end:
        n.spin_for(0.2)
    if not n.ac.wait_for_server(timeout_sec=10.0):
        print('FAIL: navigate_to_pose action server not available'); return 1
    if n.odom is None:
        print('FAIL: no /odom'); return 1
    o0 = n.odom.pose.pose
    m0 = n.map_pose()
    print(f'start map pose: x={m0[0]:.3f} y={m0[1]:.3f} yaw={math.degrees(m0[2]):.1f}deg')

    g = NavigateToPose.Goal()
    g.pose = PoseStamped()
    g.pose.header.frame_id = 'map'
    g.pose.header.stamp = n.get_clock().now().to_msg()
    g.pose.pose.position.x = m0[0] + DIST * math.cos(m0[2])
    g.pose.pose.position.y = m0[1] + DIST * math.sin(m0[2])
    g.pose.pose.orientation.z = math.sin(m0[2] / 2)
    g.pose.pose.orientation.w = math.cos(m0[2] / 2)
    print(f'goal ({DIST} m ahead): x={g.pose.pose.position.x:.3f} y={g.pose.pose.position.y:.3f}')

    last_fb = [None]
    def fb(msg):
        last_fb[0] = msg.feedback
    f = n.ac.send_goal_async(g, feedback_callback=fb)
    while not f.done():
        rclpy.spin_once(n, timeout_sec=0.05)
    gh = f.result()
    if not gh.accepted:
        print('FAIL: goal rejected'); return 1
    print('goal accepted')
    rf = gh.get_result_async()
    t0 = time.time(); tp = 0
    while not rf.done() and time.time() - t0 < TIMEOUT:
        rclpy.spin_once(n, timeout_sec=0.05)
        if time.time() - tp > 1.0 and last_fb[0] is not None:
            tp = time.time()
            p = last_fb[0].current_pose.pose.position
            print(f'  t={time.time()-t0:4.1f}s remaining={last_fb[0].distance_remaining:.2f} m '
                  f'pose=({p.x:.2f},{p.y:.2f}) recoveries={last_fb[0].number_of_recoveries} rpm="{n.last_rpm}"')
    if not rf.done():
        print(f'TIMEOUT after {TIMEOUT}s -> cancelling goal')
        cf = gh.cancel_goal_async()
        n.spin_for(2.0)
        status = 'TIMEOUT'
    else:
        st = rf.result().status
        status = {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED', GoalStatus.STATUS_ABORTED: 'ABORTED',
                  GoalStatus.STATUS_CANCELED: 'CANCELED'}.get(st, str(st))
        ec = getattr(rf.result().result, 'error_code', None)
        if ec:
            status += f' (error_code={ec}, {getattr(rf.result().result, "error_msg", "")})'
    # Always stop
    for _ in range(10):
        n.stop_pub.publish(Twist()); n.spin_for(0.05)
    n.spin_for(1.0)
    o1 = n.odom.pose.pose
    m1 = n.map_pose()
    od = math.hypot(o1.position.x - o0.position.x, o1.position.y - o0.position.y)
    md = math.hypot(m1[0] - m0[0], m1[1] - m0[1])
    print(f'RESULT: {status} in {time.time()-t0:.1f}s')
    print(f'  odom distance: {od:.3f} m, yaw change {math.degrees(yaw(o1.orientation)-yaw(o0.orientation)):.1f} deg')
    print(f'  map  distance: {md:.3f} m, end x={m1[0]:.3f} y={m1[1]:.3f} yaw={math.degrees(m1[2]):.1f}deg')
    print(f'  /cmd_vel msgs={n.n_cmd} max v={n.max_v:.3f} m/s max w={n.max_w:.3f} rad/s; rpm cmds={n.n_rpm} last nonzero="{n.last_rpm}"')
    n.destroy_node(); rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())

#!/usr/bin/env python3
"""Drive the robot to the person raising a hand (stereo cameras abc + cam1 -> Nav2 on pix).

stereo_range on abc publishes /hand_raise/target_point (PointStamped, frame stereo_mid: baseline
midpoint, x forward, y left) only for a confirmed raiser in range. The robot is started with its
REAR at the baseline midpoint, facing the same way as the cameras, so the SLAM map origin (base_link
at start, front axle) is START_OFFSET ahead of stereo_mid and the transform is a fixed shift.

Once the person's position has been stable for a few frames, a goal is set on the straight line from
base_link to the person, STOP m short of the person, facing them. If that straight line is free in
the global costmap, the robot follows it directly (FollowPath on
the controller); otherwise, or when the controller aborts because something blocks the line, the
same goal goes to NavigateToPose and the planner drives around the obstacle. A goal Nav2 aborts is
re-sent to the same spot ABORT_RETRIES times, ABORT_RETRY_DELAY s apart (aborts are mostly passing
faults such as a stale map -> odom TF), before another side of the person is tried. "Free" means: (1) the
turn on the spot from the current heading to the line, during which the rear (0.25 m behind
base_link, which sits at the front axle) sweeps a 0.28 m circle, hits no lethal cell; (2) the line
traced by the middle of the robot front never meets an inflation cost >= LINE_COST (58 of 100 is
~0.18 m from an obstacle: half the robot width 0.13 m plus 5 cm), so the body passes too. Both lines, camera ray
(stereo_mid -> person) and base_link -> person, are drawn in RViz on /hand_goal/markers.
If that goal spot is blocked (the robot footprint there hits an obstacle in the global costmap,
e.g. one marked by a collision) or Nav2 aborts it, another spot around the person is used: still
STOP m from the person and facing them, but from another side (+-30, +-60 ... 180 deg), the free
one nearest the robot; spots already tried for this person are skipped. The person is not followed: new
positions are ignored while a goal runs, and as soon as the robot's front is within STOP_MAX m of
the person the goal is cancelled and the robot stops where it is. After that a new goal needs a
person more than RESEND m away from the last one (a goal that fails can be retried).

After the goal (reached, or stopped near the person) the robot looks for the person in the LiDAR
scan ON THE CAMERA RAY: points within RAY_WIDTH m of the line stereo_mid -> person and within
RAY_RANGE m of the camera's distance along it (the camera's direction is reliable, its range less
so), and ahead of the robot front where it stopped (the robot drove towards the person, so anything
beside or behind it is something else); the cluster nearest the camera position is the person. It turns in place to face it within
ALIGN_TOL deg. When no such cluster exists it only turns to the camera position and stops there
(no creeping towards some other obstacle, no range sample). Otherwise the LiDAR is checked straight ahead, in a corridor as wide as the
robot: if the nearest obstacle is within APPROACH_MAX m, the robot creeps straight forward, or backs
up when it is closer, until it is APPROACH m away. The speed goes to /cmd_vel_smoothed, i.e. through
the collision monitor like Nav2's commands.

Range correction: once the robot faces the person APPROACH m away, the person's true position is
the robot front (SLAM pose map -> odom -> base_link) plus the LiDAR gap ahead. Its forward distance
from stereo_mid is compared with the raw stereo distance of that goal and stored in CORRECTION_FILE.
Stereo errors come mostly from a disparity offset, i.e. a constant error in 1/Z, so later points are
corrected with Z = 1 / (1/Z_stereo - c), c = median of (1/Z_stereo - 1/Z_true) over the last samples,
once there are at least CORRECTION_MIN_SAMPLES of them (an error measured at 2 m is magnified about
six times when extrapolated to 5 m, so one sample alone is not trusted).
A sample is only taken when the nearest LiDAR point ahead (the one the robot stopped at) belongs to
the LiDAR person cluster, within SAMPLE_MATCH m (else the gap was measured on something else, e.g.
a table next to the person), and when the robot looked at the person from the camera side (heading within
SAMPLE_MAX_ANGLE deg of the camera ray): from behind the LiDAR sees the person's back and the body
depth would bias the correction. Delete the file to start over; --no-correction measures without
applying it.

Bump detection: the LiDAR sits ~10 cm high and misses lower obstacles. While Nav2 drives a goal, the
wheel speeds from the encoders (/wheel_rpm) are watched: BUMP_WARMUP s after the robot starts
moving, a measured forward speed below BUMP_DROP x the CURRENT commanded speed (at least BUMP_MIN_RPM)
for BUMP_HOLD s is a collision. Comparing with the command, not a fixed cruise speed, keeps the check
armed while the controller slows down on curves or near the goal; the command used is the lowest of
the last 0.4 s so the wheels are given time to follow an acceleration. The wheels sit at the front
and can keep spinning (slipping) against a low obstacle, so the IMU is watched too: a jolt of the
accelerometer (x and z, against their slowly tracked baseline) above IMU_JOLT m/s^2 while driving is
also a collision (measured: impact on a table leg 8.8, normal driving at most 3.3). The goal is
cancelled, an obstacle is marked across the robot front on /bump_obstacles (PointCloud2 in map,
read by the bump_layer of both Nav2 costmaps, never cleared by the LiDAR), the robot backs up
BACKUP m and the same goal is planned again around it (at most MAX_BUMPS times per goal).
The marked obstacles stay until cleared by hand: the service /hand_goal/clear_bumps (std_srvs/Trigger,
clear_bumps.bat on the laptop) forgets them and empties both Nav2 costmaps (the LiDAR refills its
layer within a second or two).

  pixi run python tools\\hand_goal.py [--stop 0.25] [--dry-run]
"""
import argparse, json, math, os, statistics, struct, time
from collections import deque
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PointStamped, PoseStamped, Twist
from sensor_msgs.msg import Imu, LaserScan, PointCloud2, PointField
from std_msgs.msg import Float32MultiArray
from nav2_msgs.action import FollowPath, NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from std_srvs.srv import Trigger
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from visualization_msgs.msg import Marker, MarkerArray
from action_msgs.msg import GoalStatus
import tf2_ros

ap = argparse.ArgumentParser()
ap.add_argument('--start-offset', type=float, default=0.25,
                help='m from stereo_mid forward to base_link at start (robot rear to front axle)')
ap.add_argument('--front', type=float, default=0.045, help='m from base_link to the robot front')
ap.add_argument('--stop', type=float, default=0.25, help='m between robot front and person (0.2-0.3)')
ap.add_argument('--stop-max', type=float, default=0.3,
                help='m: robot front this close to the person ends the goal (0 = let Nav2 finish)')
ap.add_argument('--approach', type=float, default=0.3,
                help='m: after the goal, creep forward/back until the LiDAR obstacle ahead is this far (0 = off)')
ap.add_argument('--approach-max', type=float, default=0.6,
                help='m: only approach an obstacle ahead closer than this (else it is not the person)')
ap.add_argument('--approach-speed', type=float, default=0.08, help='m/s, max creeping speed')
ap.add_argument('--align-tol', type=float, default=5.0,
                help='deg: after the goal, turn in place until facing the person this well (0 = no turn)')
ap.add_argument('--ray-width', type=float, default=0.2,
                help='m: LiDAR person points must be this close to the camera ray stereo_mid -> person')
ap.add_argument('--ray-range', type=float, default=0.3,
                help='m: ... and this close to the camera distance along the ray')
ap.add_argument('--abort-retries', type=int, default=3,
                help='times a goal Nav2 aborted is re-sent to the same spot before trying another side')
ap.add_argument('--abort-retry-delay', type=float, default=1.0, help='s to wait before re-sending it')
ap.add_argument('--around-step', type=float, default=30.0,
                help='deg between the alternative goal spots around the person')
ap.add_argument('--line-cost', type=int, default=58,
                help='global costmap value (0-100) the robot front line may not reach (58 ~ 0.18 m from an obstacle)')
ap.add_argument('--no-straight', action='store_true',
                help='always plan with NavigateToPose instead of driving the straight line when free')
ap.add_argument('--turn-speed', type=float, default=0.5, help='rad/s, max turning speed')
ap.add_argument('--half-width', type=float, default=0.15, help='m, half width of the corridor ahead')
ap.add_argument('--stable-frames', type=int, default=5, help='consecutive points needed for a goal')
ap.add_argument('--stable-spread', type=float, default=0.25, help='m, max spread of those points')
ap.add_argument('--resend', type=float, default=0.4, help='m the person must move to send a new goal')
ap.add_argument('--correction-file',
                default=os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config',
                                     'range_correction.json'),
                help='samples (stereo vs true distance) and the fitted range correction')
ap.add_argument('--correction-samples', type=int, default=10, help='number of last samples used')
ap.add_argument('--correction-min-samples', type=int, default=3,
                help='apply the correction only once this many samples exist (one near sample is magnified at 5 m)')
ap.add_argument('--correction-max-error', type=float, default=0.8,
                help='m: ignore a sample if the true distance differs more from the stereo one')
ap.add_argument('--sample-match', type=float, default=0.20,
                help='m: the nearest point ahead must be this close to the LiDAR person cluster')
ap.add_argument('--sample-max-angle', type=float, default=45.0,
                help='deg: only record a sample when the robot faces the person within this of the camera '
                     'ray direction (i.e. approached from the camera side)')
ap.add_argument('--no-correction', action='store_true', help='record samples but do not apply them')
ap.add_argument('--bump-drop', type=float, default=0.5,
                help='collision when the measured speed falls below this fraction of the commanded speed')
ap.add_argument('--bump-min-rpm', type=float, default=10.0,
                help='only check while the commanded forward speed is at least this (rpm)')
ap.add_argument('--bump-warmup', type=float, default=1.5, help='s of driving before the check starts')
ap.add_argument('--bump-hold', type=float, default=0.3, help='s the speed must stay that low')
ap.add_argument('--imu-jolt', type=float, default=4.5,
                help='m/s^2: accelerometer jolt (x, z vs baseline) taken as a collision (0 = off)')
ap.add_argument('--backup', type=float, default=0.25, help='m to back up after a collision')
ap.add_argument('--max-bumps', type=int, default=3, help='collisions per goal before giving up')
ap.add_argument('--no-bump', action='store_true', help='disable the encoder collision detection')
ap.add_argument('--dry-run', action='store_true', help='print goals, do not send them')
args = ap.parse_args()

STATUS = {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED', GoalStatus.STATUS_ABORTED: 'ABORTED',
          GoalStatus.STATUS_CANCELED: 'CANCELED'}


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class HandGoal(Node):
    def __init__(self):
        super().__init__('hand_goal')
        self.points = deque(maxlen=args.stable_frames)   # (time, x, y, raw stereo x) in map
        self.samples = self.load_samples()              # [{'stereo': m, 'true': m}, ...]
        self.goal_raw = None                            # raw stereo distance of the running goal
        self.last_target = None                         # person position of the last goal sent
        self.goal_handle = None
        self.active = False                             # a goal is being driven
        self.person = None                              # person position of the running goal
        self.face = None                                # person to turn towards after the goal
        self.sending = False
        self.scan, self.scan_time = None, 0.0
        self.approach_end = None                        # deadline while turning / creeping
        self.aligning = False                           # turning towards the person
        self.face_source = None
        self.goal = None                                # (x, y, yaw) in map of the running goal
        self.tried = []                                 # goal spots used for the current person
        self.retries = 0                                # re-sends of the current spot after an abort
        self.retry_timer = None
        self.mode = None                                # 'straight' (FollowPath) or 'plan' (NavigateToPose)
        self.costmap = None
        self.wheel = deque()                            # (time, measured fwd rpm, target fwd rpm)
        self.moving_since = None                        # first forward command of the current goal
        self.low_since = None
        self.bumped = False                             # goal cancelled because of a collision
        self.backing = None                             # (start x, start y, deadline) while backing up
        self.bump_count = 0
        self.bumps = []                                 # (x, y) obstacle points in map
        self.bump_pub = self.create_publisher(PointCloud2, '/bump_obstacles', 10)
        self.create_subscription(Float32MultiArray, '/wheel_rpm', self.on_wheel, 50)
        self.imu_base = None                            # slowly tracked (ax, az) at rest / cruising
        self.create_subscription(Imu, '/imu/data_raw', self.on_imu, qos_profile_sensor_data)
        self.create_timer(1.0, self.publish_bumps)
        self.create_service(Trigger, '/hand_goal/clear_bumps', self.on_clear_bumps)
        self.clear_costmaps = [self.create_client(ClearEntireCostmap, f'/{c}_costmap/clear_entirely_{c}_costmap')
                               for c in ('global', 'local')]
        self.create_timer(0.1, self.backup_step)
        self.cmd = self.create_publisher(Twist, '/cmd_vel_smoothed', 10)
        self.markers = self.create_publisher(MarkerArray, '/hand_goal/markers', 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/global_costmap/costmap', self.on_costmap, latched)
        self.create_timer(0.1, self.approach_step)
        self.create_timer(0.1, self.watch_goal)
        self.tf = tf2_ros.Buffer()
        self.tfl = tf2_ros.TransformListener(self.tf, self)
        self.ac = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.fp = ActionClient(self, FollowPath, 'follow_path')
        self.create_subscription(PointStamped, '/hand_raise/target_point', self.on_point, 10)
        print(f'waiting for /hand_raise/target_point (stop {args.stop:.2f} m before the person'
              f'{", DRY RUN" if args.dry_run else ""})', flush=True)
        self.print_correction()

    def load_samples(self):
        try:
            with open(args.correction_file) as f:
                return json.load(f).get('samples', [])
        except (OSError, ValueError):
            return []

    def correction(self):
        """c in 1/m: 1/Z_true = 1/Z_stereo - c (0 = no correction)."""
        recent = self.samples[-args.correction_samples:]
        if args.no_correction or len(recent) < args.correction_min_samples:
            return 0.0
        return statistics.median(1 / s['stereo'] - 1 / s['true'] for s in recent)

    def corrected(self, z):
        inv = 1 / z - self.correction()
        return 1 / inv if inv > 0.05 else z

    def print_correction(self):
        c = self.correction()
        wait = (f', not applied before {args.correction_min_samples} samples'
                if len(self.samples) < args.correction_min_samples and not args.no_correction else '')
        print(f'range correction: {len(self.samples)} samples{wait}, c {c:+.4f} 1/m '
              f'(stereo 3.00 m -> {self.corrected(3.0):.2f} m, 5.00 m -> {self.corrected(5.0):.2f} m)'
              f'{", NOT applied" if args.no_correction else ""}', flush=True)

    def add_sample(self, gap):
        """Robot faces the person gap m ahead: compare the true distance with the stereo one."""
        pose = self.robot_pose()
        if pose is None or self.goal_raw is None:
            return
        reach = args.front + gap                       # base_link -> person along the heading
        tx, ty = pose[0] + reach * math.cos(pose[2]), pose[1] + reach * math.sin(pose[2])
        true = tx + args.start_offset                  # forward distance from stereo_mid
        stereo, self.goal_raw = self.goal_raw, None
        if self.person_pts is None:
            print('range sample skipped: no LiDAR person cluster', flush=True)
            return
        match = float(np.hypot(self.person_pts[0] - tx, self.person_pts[1] - ty).min())
        if match > args.sample_match:
            print(f'range sample skipped: the obstacle ahead at ({tx:.2f}, {ty:.2f}) is {match:.2f} m from the '
                  f'LiDAR person cluster (> {args.sample_match:.2f} m): measured on something else', flush=True)
            return
        # the cameras see the person's front; the LiDAR only sees the same side when the robot looks
        # along the camera ray (from behind it sees the back: the body depth, 15-30 cm, would be added)
        ray = math.atan2(ty, tx + args.start_offset)
        off = abs(math.degrees(math.atan2(math.sin(pose[2] - ray), math.cos(pose[2] - ray))))
        if off > args.sample_max_angle:
            print(f'range sample skipped: robot looks at the person {off:.0f} deg off the camera ray '
                  f'(from {"behind" if off > 90 else "the side"}, LiDAR does not see the side the cameras see)',
                  flush=True)
            return
        if abs(true - stereo) > args.correction_max_error or (self.face and math.dist((tx, ty), self.face) >
                                                               args.correction_max_error):
            print(f'range sample ignored: stereo {stereo:.2f} m, LiDAR {true:.2f} m at ({tx:.2f}, {ty:.2f})'
                  ' (not the same person?)', flush=True)
            return
        self.samples.append({'stereo': round(stereo, 3), 'true': round(true, 3), 'time': time.time()})
        try:
            os.makedirs(os.path.dirname(args.correction_file), exist_ok=True)
            with open(args.correction_file, 'w') as f:
                json.dump({'samples': self.samples}, f, indent=1)
        except OSError as e:
            print(f'cannot save {args.correction_file}: {e}', flush=True)
        print(f'range sample: stereo {stereo:.2f} m, true (SLAM pose + LiDAR) {true:.2f} m, '
              f'error {stereo - true:+.2f} m', flush=True)
        self.print_correction()

    def robot_pose(self):
        try:
            t = self.tf.lookup_transform('map', 'base_link', Time())
        except tf2_ros.TransformException:
            return None
        return t.transform.translation.x, t.transform.translation.y, yaw(t.transform.rotation)

    def on_point(self, msg):
        now = time.time()
        # range correction along the ray from stereo_mid, then stereo_mid -> map: the map origin is
        # start_offset ahead of the baseline midpoint
        raw = msg.point.x
        k = self.corrected(raw) / raw if raw > 0 else 1.0
        self.points.append((now, raw * k - args.start_offset, msg.point.y * k, raw))
        if len(self.points) < args.stable_frames or now - self.points[0][0] > 3.0:
            return
        xs = [p[1] for p in self.points]
        ys = [p[2] for p in self.points]
        if max(xs) - min(xs) > args.stable_spread or max(ys) - min(ys) > args.stable_spread:
            return
        px, py = statistics.median(xs), statistics.median(ys)
        if self.last_target and math.dist((px, py), self.last_target) < args.resend:
            return                                     # same person, goal already sent
        if self.sending or self.active:
            return                                     # no following: finish the current goal first
        self.goal_raw = statistics.median(p[3] for p in self.points)
        self.send_goal(px, py)

    def send_goal(self, px, py):
        pose = self.robot_pose()
        rx, ry = (pose[0], pose[1]) if pose else (0.0, 0.0)
        dx, dy = px - rx, py - ry
        d = math.hypot(dx, dy)
        reach = args.stop + args.front                 # base_link stops this far from the person
        self.last_target = (px, py)
        if d <= reach + 0.05:
            print(f'person at ({px:.2f}, {py:.2f}) is already {d - args.front:.2f} m from the robot front',
                  flush=True)
            return
        ux, uy = dx / d, dy / d
        gx, gy, gyaw = px - ux * reach, py - uy * reach, math.atan2(uy, ux)
        self.tried = []                                # goal spots used for this person
        self.retries = 0
        if self.pose_blocked(gx, gy, gyaw, (px, py)):
            alt = self.free_spot((px, py), (rx, ry))
            if alt is None:
                print(f'person at ({px:.2f}, {py:.2f}): no free spot around them in the costmap', flush=True)
                self.last_target = None
                return
            print(f'goal ({gx:.2f}, {gy:.2f}) is blocked: approaching from another side', flush=True)
            gx, gy, gyaw = alt
        self.tried.append((gx, gy))
        print(f'person at map ({px:.2f}, {py:.2f}), {d:.2f} m from base_link'
              f'{"" if pose else " (no TF, assuming start pose)"} -> goal ({gx:.2f}, {gy:.2f}) '
              f'yaw {math.degrees(gyaw):.0f} deg', flush=True)
        self.draw(person=(px, py), robot=(rx, ry))
        if args.dry_run:
            return
        self.person = self.face = self.camera_person = (px, py)
        self.goal = (gx, gy, gyaw)
        self.bump_count = 0
        blocked = None if args.no_straight else self.line_blocked(
            (rx, ry, pose[2] if pose else gyaw), (gx, gy), gyaw, (px, py))
        if blocked is None and not args.no_straight and self.fp.wait_for_server(timeout_sec=2.0):
            print('straight line to the person is free: following it', flush=True)
            self.send_straight((rx, ry))
        else:
            if blocked is not None and blocked is not False:
                print(f'straight line blocked at ({blocked[0]:.2f}, {blocked[1]:.2f}): '
                      'planning around the obstacle', flush=True)
            self.send_plan()

    def pose_stamped(self, x, y, a):
        ps = PoseStamped()
        ps.header.frame_id = 'map'
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose.position.x, ps.pose.position.y = x, y
        ps.pose.orientation.z, ps.pose.orientation.w = math.sin(a / 2), math.cos(a / 2)
        return ps

    def send_straight(self, start):
        gx, gy, gyaw = self.goal
        n = max(2, int(math.dist(start, (gx, gy)) / 0.05) + 1)
        path = Path()
        path.header.frame_id = 'map'
        path.header.stamp = self.get_clock().now().to_msg()
        for i in range(n):
            f = i / (n - 1)
            path.poses.append(self.pose_stamped(start[0] + f * (gx - start[0]), start[1] + f * (gy - start[1]),
                                                gyaw))
        g = FollowPath.Goal()
        g.path = path
        g.controller_id = 'FollowPath'
        self.mode, self.sending = 'straight', True
        self.reset_bump_watch()
        self.fp.send_goal_async(g).add_done_callback(self.on_accepted)

    def send_plan(self):
        if not self.ac.wait_for_server(timeout_sec=2.0):
            print('navigate_to_pose not available: is Nav2 running on pix?', flush=True)
            self.last_target, self.active, self.bumped = None, False, False
            return
        g = NavigateToPose.Goal()
        g.pose = self.pose_stamped(*self.goal)
        self.mode, self.sending = 'plan', True
        self.reset_bump_watch()
        self.ac.send_goal_async(g).add_done_callback(self.on_accepted)

    def reset_bump_watch(self):
        self.wheel.clear()
        self.moving_since = self.low_since = None
        self.bumped = False

    def on_wheel(self, msg):
        """/wheel_rpm = [target_L, measured_L, command_L, target_R, measured_R, command_R]."""
        if (args.no_bump or len(msg.data) < 6 or not self.active or self.goal_handle is None
                or self.bumped or self.approach_end is not None or self.backing is not None):
            return
        now = time.time()
        meas = (msg.data[1] + msg.data[4]) / 2         # forward wheel speed, rpm
        tgt = (msg.data[0] + msg.data[3]) / 2
        if self.moving_since is None:
            if tgt > 5.0:
                self.moving_since = now
            return
        self.wheel.append((now, meas, tgt))
        while self.wheel and now - self.wheel[0][0] > 0.4:
            self.wheel.popleft()
        if now - self.moving_since < args.bump_warmup:
            return
        ref = min(w[2] for w in self.wheel)            # command the wheels had time to reach
        if ref >= args.bump_min_rpm and meas < args.bump_drop * ref:
            if self.low_since is None:
                self.low_since = now
            elif now - self.low_since >= args.bump_hold:
                self.on_bump(f'wheel speed {meas:.0f} rpm < {args.bump_drop:.0%} of commanded {ref:.0f} rpm')
        else:
            self.low_since = None

    def on_imu(self, msg):
        ax, az = msg.linear_acceleration.x, msg.linear_acceleration.z
        if self.imu_base is None:
            self.imu_base = (ax, az)
            return
        jolt = math.hypot(ax - self.imu_base[0], az - self.imu_base[1])
        if jolt < 2.0:                                 # follow slow changes (tilt, cruise), not shocks
            self.imu_base = (self.imu_base[0] + 0.01 * (ax - self.imu_base[0]),
                             self.imu_base[1] + 0.01 * (az - self.imu_base[1]))
        if (args.no_bump or args.imu_jolt <= 0 or jolt < args.imu_jolt or not self.active
                or self.goal_handle is None or self.bumped or self.moving_since is None
                or self.approach_end is not None or self.backing is not None):
            return
        self.on_bump(f'IMU jolt {jolt:.1f} m/s^2 > {args.imu_jolt:.1f}')

    def on_bump(self, why):
        self.bumped = True
        self.bump_count += 1
        self.cmd.publish(Twist())
        self.goal_handle.cancel_goal_async()
        pose = self.robot_pose()
        print(f'COLLISION: {why} (bump {self.bump_count}/{args.max_bumps})', flush=True)
        if pose is None:
            return
        c, s_ = math.cos(pose[2]), math.sin(pose[2])
        for dx in (0.03, 0.08):                        # a 5 cm deep strip across the robot front
            for k in range(-3, 4):
                dy = k * 0.05
                fx = args.front + dx
                self.bumps.append((pose[0] + fx * c - dy * s_, pose[1] + fx * s_ + dy * c))
        print(f'obstacle marked at ({pose[0] + (args.front + 0.05) * c:.2f}, '
              f'{pose[1] + (args.front + 0.05) * s_:.2f})', flush=True)
        self.publish_bumps()
        self.backing = (pose[0], pose[1], time.time() + 8.0)

    def backup_step(self):
        if self.backing is None:
            return
        pose = self.robot_pose()
        x0, y0, deadline = self.backing
        if pose is not None and math.dist(pose[:2], (x0, y0)) < args.backup and time.time() < deadline:
            msg = Twist()
            msg.linear.x = -0.08
            self.cmd.publish(msg)
            return
        self.cmd.publish(Twist())
        self.backing = None
        if self.bump_count >= args.max_bumps or self.goal is None:
            print(f'backed up; {self.bump_count} collisions on this goal: giving up', flush=True)
            self.active, self.bumped, self.last_target = False, False, None
            return
        if self.pose_blocked(*self.goal, self.camera_person):
            if not self.next_spot('goal spot blocked by the obstacle'):
                self.active, self.bumped, self.last_target = False, False, None
                return
        else:
            print(f'backed up {args.backup:.2f} m: planning the same goal around the obstacle', flush=True)
        self.send_plan()

    def on_clear_bumps(self, request, response):
        """Forget the obstacles marked by collisions and empty both costmaps."""
        n = len(self.bumps)
        self.bumps = []
        mk = Marker()
        mk.header.frame_id = 'map'
        mk.ns, mk.id, mk.action = 'hand_goal', 10, Marker.DELETE
        ms = MarkerArray()
        ms.markers.append(mk)
        self.markers.publish(ms)
        # bump_layer keeps re-marking the last cloud it received: replace it with an empty one first,
        # then empty the costmaps once that has arrived
        self.publish_bumps(force=True)
        ready = [c for c in self.clear_costmaps if c.service_is_ready()]

        def clear_now():
            self.clear_timer.cancel()
            for client in ready:
                client.call_async(ClearEntireCostmap.Request())
        self.clear_timer = self.create_timer(0.5, clear_now)
        response.success = True
        response.message = f'cleared {n} bump points, {len(ready)}/2 costmaps emptied'
        print(f'bump obstacles cleared by hand: {response.message}', flush=True)
        return response

    def publish_bumps(self, force=False):
        if not self.bumps and not force:
            return
        pc = PointCloud2()
        pc.header.frame_id = 'map'
        pc.header.stamp = self.get_clock().now().to_msg()
        pc.height, pc.width = 1, len(self.bumps)
        pc.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                     for i, n in enumerate('xyz')]
        pc.is_bigendian, pc.point_step, pc.is_dense = False, 12, True
        pc.row_step = 12 * len(self.bumps)
        pc.data = b''.join(struct.pack('<fff', x, y, 0.05) for x, y in self.bumps)
        self.bump_pub.publish(pc)
        mk = self.marker(10, Marker.CUBE_LIST, self.bumps, (1.0, 0.1, 0.1), 0.05)
        ms = MarkerArray()
        ms.markers.append(mk)
        self.markers.publish(ms)

    def on_costmap(self, msg):
        self.costmap = msg

    def pose_blocked(self, x, y, a, person, keep_out=0.22):
        """True if the footprint at (x, y, a) hits a lethal cell of the global costmap (cells within
        keep_out m of the person, i.e. the person themselves, are ignored)."""
        m = self.costmap
        if m is None:
            return False
        res, w, h = m.info.resolution, m.info.width, m.info.height
        ox, oy = m.info.origin.position.x, m.info.origin.position.y
        grid = np.asarray(m.data, dtype=np.int16).reshape(h, w)
        fx, fy = np.meshgrid(np.arange(-0.25, 0.046, 0.03), np.arange(-0.13, 0.131, 0.03))
        px = x + fx.ravel() * math.cos(a) - fy.ravel() * math.sin(a)
        py = y + fx.ravel() * math.sin(a) + fy.ravel() * math.cos(a)
        keep = np.hypot(px - person[0], py - person[1]) > keep_out
        cx = ((px[keep] - ox) / res).astype(int)
        cy = ((py[keep] - oy) / res).astype(int)
        inside = (cx >= 0) & (cx < w) & (cy >= 0) & (cy < h)
        return bool((grid[cy[inside], cx[inside]] >= 99).any())

    def free_spot(self, person, robot):
        """Goal (x, y, yaw) STOP m from the person, facing them, from the side nearest the robot that
        is free in the costmap and not tried yet; None if there is none."""
        reach = args.stop + args.front
        base = math.atan2(robot[1] - person[1], robot[0] - person[0])   # the robot's side
        spots = []
        k = 0
        while k * args.around_step <= 180.0:
            for sign in ((1,) if k == 0 or k * args.around_step == 180.0 else (1, -1)):
                b = base + sign * math.radians(k * args.around_step)
                x, y = person[0] + reach * math.cos(b), person[1] + reach * math.sin(b)
                spots.append((math.dist((x, y), robot), x, y, b + math.pi))
            k += 1
        for _, x, y, a in sorted(spots):
            a = math.atan2(math.sin(a), math.cos(a))
            if any(math.dist((x, y), t) < 0.1 for t in self.tried):
                continue
            if not self.pose_blocked(x, y, a, person):
                return x, y, a
        return None

    def next_spot(self, why):
        """Move the running goal to another free spot around the person; False if none is left."""
        pose = self.robot_pose()
        robot = pose[:2] if pose else self.goal[:2]
        alt = self.free_spot(self.camera_person, robot)
        if alt is None:
            print(f'{why}: no other free spot around the person, giving up', flush=True)
            return False
        self.retries = 0
        self.goal = alt
        self.tried.append(alt[:2])
        print(f'{why}: approaching from another side, goal ({alt[0]:.2f}, {alt[1]:.2f}) '
              f'yaw {math.degrees(alt[2]):.0f} deg', flush=True)
        self.draw(person=self.camera_person, robot=robot)
        return True

    def line_blocked(self, start, goal, a, person):
        """Is the straight drive from start (x, y, current yaw) to goal (x, y), heading a, free in the
        global costmap? None if free, the first blocked point (x, y) otherwise, False if there is no
        costmap to check. Cells within 0.45 m of the person (the person themselves) are ignored."""
        m = self.costmap
        if m is None:
            return False
        res, w, h = m.info.resolution, m.info.width, m.info.height
        ox, oy = m.info.origin.position.x, m.info.origin.position.y
        grid = np.asarray(m.data, dtype=np.int16).reshape(h, w)

        def cells(px, py):
            keep = np.hypot(px - person[0], py - person[1]) > 0.45
            cx = ((px[keep] - ox) / res).astype(int)
            cy = ((py[keep] - oy) / res).astype(int)
            inside = (cx >= 0) & (cx < w) & (cy >= 0) & (cy < h)
            return px[keep][inside], py[keep][inside], grid[cy[inside], cx[inside]]

        # (1) turn on the spot: footprint at every 5 deg between the current heading and a
        fx, fy = np.meshgrid(np.arange(-0.25, 0.046, 0.03), np.arange(-0.13, 0.131, 0.03))
        fx, fy = fx.ravel(), fy.ravel()
        x0, y0, a0 = start
        turn = math.atan2(math.sin(a - a0), math.cos(a - a0))
        now_x = x0 + fx * math.cos(a0) - fy * math.sin(a0)     # where the robot already is
        now_y = y0 + fx * math.sin(a0) + fy * math.cos(a0)
        for k in range(1, int(abs(turn) / math.radians(5)) + 2):
            b = a0 + math.copysign(min(abs(turn), k * math.radians(5)), turn)
            px = x0 + fx * math.cos(b) - fy * math.sin(b)
            py = y0 + fx * math.sin(b) + fy * math.cos(b)
            new = np.hypot(px[:, None] - now_x[None, :], py[:, None] - now_y[None, :]).min(axis=1) > 0.03
            qx, qy, c = cells(px[new], py[new])
            hit = c >= 99                                # lethal / inscribed
            if hit.any():
                j = int(np.argmax(hit))
                return float(qx[j]), float(qy[j])
        # (2) the line traced by the middle of the robot front, every 2.5 cm
        sx, sy = x0 + args.front * math.cos(a), y0 + args.front * math.sin(a)
        ex, ey = goal[0] + args.front * math.cos(a), goal[1] + args.front * math.sin(a)
        n = max(2, int(math.dist((sx, sy), (ex, ey)) / 0.025) + 1)
        f = np.linspace(0.0, 1.0, n)
        px, py = sx + f * (ex - sx), sy + f * (ey - sy)
        far = np.hypot(px - sx, py - sy) > 0.10          # the robot already stands at the start
        qx, qy, c = cells(px[far], py[far])
        hit = c >= args.line_cost                        # unknown (-1) counts as free
        if hit.any():
            j = int(np.argmax(hit))
            return float(qx[j]), float(qy[j])
        return None

    def marker(self, i, kind, pts, rgb, scale):
        mk = Marker()
        mk.header.frame_id = 'map'
        mk.header.stamp = self.get_clock().now().to_msg()
        mk.ns, mk.id, mk.type, mk.action = 'hand_goal', i, kind, Marker.ADD
        mk.pose.orientation.w = 1.0
        mk.scale.x = mk.scale.y = mk.scale.z = scale
        mk.color.r, mk.color.g, mk.color.b, mk.color.a = *rgb, 1.0
        if kind == Marker.SPHERE:
            mk.pose.position.x, mk.pose.position.y = pts[0]
        else:
            for x, y in pts:
                q = PointStamped().point
                q.x, q.y = x, y
                mk.points.append(q)
        return mk

    def draw(self, person=None, robot=None, lidar=None):
        """Camera ray stereo_mid -> person (green), base_link -> person (blue), LiDAR person (orange)."""
        ms = MarkerArray()
        if person is not None:
            ms.markers.append(self.marker(0, Marker.LINE_STRIP, [(-args.start_offset, 0.0), person],
                                          (0.1, 0.9, 0.1), 0.03))
            ms.markers.append(self.marker(2, Marker.SPHERE, [person], (0.1, 0.9, 0.1), 0.2))
        if robot is not None:
            ms.markers.append(self.marker(1, Marker.LINE_STRIP, [robot, person], (0.2, 0.4, 1.0), 0.03))
        if lidar is not None:
            ms.markers.append(self.marker(3, Marker.SPHERE, [lidar], (1.0, 0.5, 0.0), 0.2))
        self.markers.publish(ms)

    def on_accepted(self, future):
        self.sending = False
        gh = future.result()
        if not gh.accepted:
            print('goal rejected', flush=True)
            self.last_target = None
            return
        print('goal accepted', flush=True)
        self.goal_handle = gh
        self.active = True
        gh.get_result_async().add_done_callback(lambda f, gh=gh: self.on_result(gh, f))

    def on_scan(self, msg):
        self.scan, self.scan_time = msg, time.time()

    def scan_points(self, frame):
        """Valid points of the last scan as (x, y) arrays in frame, or None."""
        m = self.scan
        try:
            t = self.tf.lookup_transform(frame, m.header.frame_id, Time())
        except tf2_ros.TransformException:
            return None
        r = np.asarray(m.ranges, dtype=np.float64)
        a = m.angle_min + m.angle_increment * np.arange(len(r))
        ok = np.isfinite(r) & (r > m.range_min) & (r < m.range_max)
        lx, ly = r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])
        th = yaw(t.transform.rotation)
        x = t.transform.translation.x + lx * math.cos(th) - ly * math.sin(th)
        y = t.transform.translation.y + lx * math.sin(th) + ly * math.cos(th)
        return x, y

    def gap_ahead(self):
        """m from the robot front to the nearest LiDAR point in the corridor ahead, or None."""
        pts = self.scan_points('base_link')
        if pts is None:
            return None
        x, y = pts
        ahead = (x > args.front) & (np.abs(y) <= args.half_width)
        return float(x[ahead].min()) - args.front if ahead.any() else None

    def find_person(self):
        """Centre (map) of the LiDAR cluster on the camera ray stereo_mid -> self.camera_person,
        nearest the camera position, or None."""
        if self.scan is None or time.time() - self.scan_time > 0.5:
            return None
        pts = self.scan_points('map')
        if pts is None:
            return None
        x, y = pts
        pose = self.robot_pose()
        if pose is None:
            return None
        sx, sy = -args.start_offset, 0.0               # stereo_mid in map
        L = math.dist((sx, sy), self.camera_person)
        ux, uy = (self.camera_person[0] - sx) / L, (self.camera_person[1] - sy) / L
        along = (x - sx) * ux + (y - sy) * uy          # distance along the ray
        lat = np.abs((y - sy) * ux - (x - sx) * uy)     # distance off the ray
        ahead = (x - pose[0]) * math.cos(pose[2]) + (y - pose[1]) * math.sin(pose[2]) > args.front
        on_ray = (lat <= args.ray_width) & (np.abs(along - L) <= args.ray_range) & ahead
        if not on_ray.any():
            return None
        score = np.where(on_ray, lat + 0.5 * np.abs(along - L), np.inf)
        i = int(np.argmin(score))                      # seed: on the ray, nearest the camera position
        near = (np.hypot(x - x[i], y - y[i]) <= 0.2) & (lat <= args.ray_width + 0.1) & ahead
        self.person_pts = (x[near], y[near])            # kept to check the range sample against
        return float(x[near].mean()), float(y[near].mean())

    def start_approach(self):
        if args.dry_run or (args.approach <= 0 and args.align_tol <= 0):
            return
        self.approach_end = time.time() + 30.0
        self.aligning = args.align_tol > 0 and self.face is not None
        self.face_source = None                        # 'lidar' or 'camera' once looked up
        self.person_pts = None
        self.active = True                             # ignore new hand raises while moving

    def stop_approach(self, why):
        self.cmd.publish(Twist())
        self.approach_end = None
        self.aligning = False
        self.active = False
        print(why, flush=True)

    def align_step(self):
        """Turn in place towards self.face; True once facing it."""
        pose = self.robot_pose()
        if pose is None:
            return False
        err = math.atan2(self.face[1] - pose[1], self.face[0] - pose[0]) - pose[2]
        err = math.atan2(math.sin(err), math.cos(err))
        if abs(err) <= math.radians(args.align_tol):
            self.cmd.publish(Twist())
            print(f'turned to face the person ({math.degrees(err):.0f} deg off)', flush=True)
            return True
        msg = Twist()
        msg.angular.z = math.copysign(min(args.turn_speed, max(0.2, 1.2 * abs(err))), err)
        self.cmd.publish(msg)
        return False

    def approach_step(self):
        if self.approach_end is None:
            return
        if time.time() > self.approach_end:
            return self.stop_approach('approach: timeout, stopped')
        if self.aligning:
            if self.face_source is None:
                person = self.find_person()
                if person is None:
                    self.face_source = 'camera'
                    print(f'no LiDAR cluster on the camera ray near ({self.face[0]:.2f}, {self.face[1]:.2f}): '
                          'facing the camera position only', flush=True)
                else:
                    self.face_source = 'lidar'
                    print(f'LiDAR person on the camera ray at ({person[0]:.2f}, {person[1]:.2f}), '
                          f'{math.dist(person, self.face):.2f} m from the camera position '
                          f'({self.face[0]:.2f}, {self.face[1]:.2f})', flush=True)
                    self.face = person
                    self.draw(person=self.camera_person, lidar=person)
            if not self.align_step():
                return
            self.aligning = False
            if self.face_source == 'camera':
                return self.stop_approach('approach: person not confirmed by LiDAR, staying')
            if args.approach <= 0:
                return self.stop_approach('approach: off, done')
        if self.scan is None or time.time() - self.scan_time > 0.5:
            return self.stop_approach('approach: no recent /scan, stopped')
        gap = self.gap_ahead()
        if gap is None or gap > args.approach_max:
            return self.stop_approach(f'approach: no obstacle within {args.approach_max:.1f} m ahead, staying')
        err = gap - args.approach                      # > 0: too far, < 0: too close
        if abs(err) <= 0.01:
            self.stop_approach(f'approach: obstacle {gap:.2f} m ahead, done')
            return self.add_sample(gap)
        v = math.copysign(min(args.approach_speed, max(0.03, 0.5 * abs(err))), err)
        msg = Twist()
        msg.linear.x = v
        self.cmd.publish(msg)
        print(f'approach: obstacle {gap:.2f} m ahead, {"forward" if v > 0 else "back"} {abs(v):.2f} m/s',
              flush=True)

    def watch_goal(self):
        """While driving (either mode): stop as soon as the robot front is STOP_MAX m from the person."""
        if (args.stop_max <= 0 or not self.active or self.person is None or self.goal_handle is None
                or self.bumped or self.backing is not None):
            return
        pose = self.robot_pose()
        if pose is None:
            return
        fx, fy = pose[0] + args.front * math.cos(pose[2]), pose[1] + args.front * math.sin(pose[2])
        d = math.dist((fx, fy), self.person)
        if d <= args.stop_max:
            print(f'robot front {d:.2f} m from the person: stopping', flush=True)
            self.person = None
            self.goal_handle.cancel_goal_async()

    def retry_plan(self):
        self.retry_timer.cancel()
        self.destroy_timer(self.retry_timer)
        self.retry_timer = None
        if self.active and self.goal is not None:
            self.send_plan()

    def on_result(self, gh, future):
        if gh is not self.goal_handle:
            return                                     # preempted by a newer goal
        st = future.result().status
        if self.bumped:
            return                                     # collision: backup_step re-plans the goal
        self.active = False
        if st == GoalStatus.STATUS_CANCELED and self.person is None:
            self.start_approach()                      # stopped near the person (watch_goal)
            return
        if self.mode == 'straight' and st != GoalStatus.STATUS_SUCCEEDED:
            print(f'straight line {STATUS.get(st, st)} (blocked?): same goal, planning around', flush=True)
            return self.send_plan()
        print(f'goal {STATUS.get(st, st)}', flush=True)
        if st == GoalStatus.STATUS_ABORTED and self.goal is not None:
            # Most aborts are passing faults (stale map -> odom TF, a busy planner), not a blocked spot:
            # re-send the same goal a few times before giving this side up
            if self.retries < args.abort_retries:
                self.retries += 1
                print(f'Nav2 aborted the goal: retrying the same spot in {args.abort_retry_delay:.0f} s '
                      f'({self.retries}/{args.abort_retries})', flush=True)
                self.active = True
                self.retry_timer = self.create_timer(args.abort_retry_delay, self.retry_plan)
                return
            if self.next_spot('Nav2 aborted the goal again'):
                self.active = True
                return self.send_plan()
        if st != GoalStatus.STATUS_SUCCEEDED:
            self.last_target = None                    # allow a retry for the same person
        else:
            self.start_approach()


def main():
    rclpy.init()
    n = HandGoal()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        if n.approach_end is not None:
            n.cmd.publish(Twist())
        if n.goal_handle is not None:
            n.goal_handle.cancel_goal_async()
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

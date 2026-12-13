#!/usr/bin/env python3
"""Stereo distance of the person raising a hand: left camera (abc) + right camera (cam1).

The left pose detector says who raises a hand; the same person is looked up in the right
camera's detections (keypoints on the same image rows, similar size) and the median
horizontal disparity of their shared keypoints gives the distance

    Z = focal_px * baseline / (x_left - x_right + disparity_offset)

With a stereo calibration (calibration_file from stereo_calibrator) the keypoints are first
undistorted and rectified, so matching rows are equal and focal length / baseline come from
the rectified projection matrices. Without one, the cameras are assumed parallel and level,
focal_px is a nominal value and the offsets correct a small toe-in / height difference.

Only people raising a hand are measured: on the right, people who also raise a hand are
preferred as matches, and the published distance is the median of the raiser's last few
measurements (restarted when the raise ends or the distance jumps to another person).
The first person to raise a hand is the target and is followed until they lower it; then
the nearest person still raising a hand becomes the target. A target who keeps the hand raised
for lock_hold seconds is locked and published on point_topic (the robot's goal) for
lock_publish seconds. With follow_locked the lock is kept instead: the person is followed by box
overlap among all the people, hand raised or not, until out of sight for lock_lost seconds.

Subscribes:  /left/persons, /right/persons     hand_raise_msgs/PersonArray
Publishes:   /hand_raise/target                hand_raise_msgs/HandRaiseTarget (per left frame)
             /hand_raise/target_point          geometry_msgs/PointStamped (locked target in range)
"""
import math
import os
import time
from collections import deque

import cv2
import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import Point, PointStamped
from rclpy.node import Node

from hand_raise_msgs.msg import HandRaiseTarget, PersonArray

NAN = float('nan')


def iou(a, b):
    """Intersection over union of two x1 y1 x2 y2 boxes."""
    w = min(a[2], b[2]) - max(a[0], b[0])
    h = min(a[3], b[3]) - max(a[1], b[1])
    if w <= 0 or h <= 0:
        return 0.0
    inter = w * h
    return inter / ((a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter)


class StereoRange(Node):
    def __init__(self):
        super().__init__('stereo_range')
        self.declare_parameter('left_topic', '/left/persons')
        self.declare_parameter('right_topic', '/right/persons')
        self.declare_parameter('target_topic', '/hand_raise/target')
        self.declare_parameter('frame_id', 'left_camera_optical')
        self.declare_parameter('point_topic', '/hand_raise/target_point')  # confirmed target only
        self.declare_parameter('point_frame_id', 'stereo_mid')  # baseline midpoint, x fwd, y left, z up
        self.declare_parameter('calibration_file', '~/.ros/stereo_calib.yaml')
        self.declare_parameter('baseline', 0.43)          # m between the two camera centres
        self.declare_parameter('focal_px', 1357.0)        # IMX219 640x480 mode (nominal, calibrate)
        self.declare_parameter('cx', -1.0)                # principal point, -1 = image centre
        self.declare_parameter('cy', -1.0)
        self.declare_parameter('disparity_offset', 0.0)   # px added to x_left - x_right
        self.declare_parameter('row_offset', 0.0)         # px, y_left - y_right of the same point
        self.declare_parameter('row_tolerance', 0.12)     # max |row difference| / person height
        self.declare_parameter('min_keypoints', 4)        # shared confident keypoints to match
        self.declare_parameter('kpt_conf', 0.5)
        self.declare_parameter('min_distance', 2.0)
        self.declare_parameter('max_distance', 6.0)
        self.declare_parameter('max_age', 0.5)            # s, right detections older than this are ignored
        self.declare_parameter('confirm_frames', 3)       # consecutive left frames with a raised hand
        self.declare_parameter('smooth_frames', 7)        # median of the last N distances of the raiser
        self.declare_parameter('smooth_reset', 1.0)       # s without a match before the filter restarts
        self.declare_parameter('smooth_jump', 0.75)       # m, a bigger jump = another person: restart
        self.declare_parameter('not_raised_cost', 0.5)    # matching penalty for right people not raising
        self.declare_parameter('unmatched_cost', 1.0)     # cost of leaving a left raiser unmatched
        self.declare_parameter('track_iou', 0.3)          # box overlap that keeps following the target
        self.declare_parameter('release_frames', 3)       # frames without the target's raised hand to switch
        self.declare_parameter('lock_hold', 2.0)          # s of raised hand that locks the target
        self.declare_parameter('follow_locked', False)    # keep following the locked person
        self.declare_parameter('lock_publish', 1.5)       # s the locked position is published (no follow)
        self.declare_parameter('lock_lost', 3.0)          # s out of sight before a locked target is dropped
        self.declare_parameter('raise_gap', 1.0)          # s of missed raised-hand detections bridged
        self.declare_parameter('min_match_distance', 1.0) # m, disparities outside this depth range
        self.declare_parameter('max_match_distance', 10.0) # are wrong pairings

        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.frame_id = p('frame_id')
        self.baseline, self.focal = float(p('baseline')), float(p('focal_px'))
        self.cx, self.cy = float(p('cx')), float(p('cy'))
        self.d_offset, self.row_offset = float(p('disparity_offset')), float(p('row_offset'))
        self.row_tol, self.min_kpts = float(p('row_tolerance')), int(p('min_keypoints'))
        self.kpt_conf = float(p('kpt_conf'))
        self.min_d, self.max_d = float(p('min_distance')), float(p('max_distance'))
        self.max_age, self.confirm = float(p('max_age')), int(p('confirm_frames'))
        self.smooth = deque(maxlen=int(p('smooth_frames')))
        self.smooth_reset, self.smooth_jump = float(p('smooth_reset')), float(p('smooth_jump'))
        self.not_raised_cost, self.unmatched_cost = float(p('not_raised_cost')), float(p('unmatched_cost'))
        self.min_match_d, self.max_match_d = float(p('min_match_distance')), float(p('max_match_distance'))
        self.last_match_time = 0.0
        self.track_iou, self.release_frames = float(p('track_iou')), int(p('release_frames'))
        self.target_box = None                            # bbox of the followed raiser (left image)
        self.target_miss = 0
        self.raise_start = 0.0                            # when the current target started raising
        self.lock_hold, self.lock_lost = float(p('lock_hold')), float(p('lock_lost'))
        self.locked_box = None                            # bbox of the locked target (left image)
        self.locked_seen = self.locked_at = 0.0
        self.follow_locked, self.lock_publish = bool(p('follow_locked')), float(p('lock_publish'))
        self.raise_gap = float(p('raise_gap'))
        self.last_raise = 0.0                             # last frame with any raised hand
        self.calib = self.load_calibration(os.path.expanduser(p('calibration_file')))

        self.right = None
        self.right_time = 0.0
        self.raised_count = 0
        self.last_state = None
        self.pub = self.create_publisher(HandRaiseTarget, p('target_topic'), 10)
        self.point_frame = p('point_frame_id')
        self.point_pub = self.create_publisher(PointStamped, p('point_topic'), 10)
        self.create_subscription(PersonArray, p('right_topic'), self.on_right, 10)
        self.create_subscription(PersonArray, p('left_topic'), self.on_left, 10)
        self.get_logger().info(
            f'baseline {self.baseline:.3f} m, focal {self.focal:.0f} px, range '
            f'{self.min_d:.1f}-{self.max_d:.1f} m: {p("left_topic")} + {p("right_topic")} -> {p("target_topic")}')

    def load_calibration(self, path):
        """Rectification maps from stereo_calibrator; replaces the nominal geometry parameters."""
        if not os.path.isfile(path):
            self.get_logger().warn(f'no stereo calibration at {path}: using nominal focal_px / offsets')
            return None
        with open(path) as f:
            c = yaml.safe_load(f)
        m = {k: np.array(c[k], dtype=np.float64) for k in ('K1', 'D1', 'K2', 'D2', 'R1', 'R2', 'P1', 'P2')}
        self.focal = float(m['P1'][0, 0])
        self.baseline = float(-m['P2'][0, 3] / m['P2'][0, 0])
        self.cx, self.cy = float(m['P1'][0, 2]), float(m['P1'][1, 2])
        self.d_offset = self.row_offset = 0.0
        self.get_logger().info(
            f'stereo calibration {path} ({c.get("date")}, {c.get("pairs")} pairs, '
            f'stereo RMS {c.get("rms_stereo", float("nan")):.3f} px, {c["image_width"]}x{c["image_height"]})')
        return {'size': (int(c['image_width']), int(c['image_height'])),
                'left': (m['K1'], m['D1'], m['R1'], m['P1']),
                'right': (m['K2'], m['D2'], m['R2'], m['P2'])}

    def keypoints(self, person, side):
        """(17, 3) keypoints, rectified when a stereo calibration is loaded."""
        k = np.array(person.keypoints, dtype=np.float64).reshape(17, 3)
        if self.calib is not None:
            K, D, R, P = self.calib[side]
            k[:, :2] = cv2.undistortPoints(k[:, :2].reshape(-1, 1, 2), K, D, R=R, P=P).reshape(-1, 2)
        return k

    def on_right(self, msg):
        # Arrival time, not the header stamp: the two Pis' clocks are not synchronised
        self.right, self.right_time = msg, time.monotonic()

    def pair(self, left_person, right_person, prefer_raised=True):
        """Match cost of two detections: (cost, disparity, u, v) or None (u, v rectified, left)."""
        kl = self.keypoints(left_person, 'left')
        kr = self.keypoints(right_person, 'right')
        hl = left_person.bbox[3] - left_person.bbox[1]
        hr = right_person.bbox[3] - right_person.bbox[1]
        if hl <= 0 or hr <= 0 or not 0.7 < hr / hl < 1.43:
            return None
        shared = (kl[:, 2] > self.kpt_conf) & (kr[:, 2] > self.kpt_conf)
        if shared.sum() < self.min_kpts:
            return None
        d = float(np.median(kl[shared, 0] - kr[shared, 0])) + self.d_offset
        dy = float(np.median(kl[shared, 1] - kr[shared, 1])) - self.row_offset
        # A disparity outside the plausible depth range is a wrong pairing (e.g. 50 m)
        fb = self.focal * self.baseline
        if not fb / self.max_match_d <= d <= fb / self.min_match_d or abs(dy) > self.row_tol * hl:
            return None
        cost = abs(dy) / hl + abs(math.log(hr / hl))
        if prefer_raised and not right_person.hand_raised:
            # The raiser usually raises the hand in the right image too: prefer them over
            # a bystander on the same image rows
            cost += self.not_raised_cost
        return cost, d, float(np.median(kl[shared, 0])), float(np.median(kl[shared, 1]))

    def assign(self, left_people, right_people, prefer_raised=True):
        """One-to-one matching of the left raisers to right people with the lowest total cost.

        Each right person is used at most once and the left-to-right order of the matched people
        is the same in both images, so two people raising hands side by side are not swapped.
        Returns {left index: (disparity, u, v)}.
        """
        costs = [[self.pair(lp, rp, prefer_raised) for rp in right_people] for lp in left_people]
        x_left = [(lp.bbox[0] + lp.bbox[2]) / 2 for lp in left_people]
        x_right = [(rp.bbox[0] + rp.bbox[2]) / 2 for rp in right_people]
        best = (math.inf, {})

        def search(i, used, total, chosen):
            nonlocal best
            if total >= best[0]:
                return
            if i == len(left_people):
                best = (total, dict(chosen))
                return
            search(i + 1, used, total + self.unmatched_cost, chosen)       # leave i unmatched
            for j, c in enumerate(costs[i]):
                if c is None or j in used:
                    continue
                if any((x_left[i] - x_left[k]) * (x_right[j] - x_right[chosen_j]) < 0
                       for k, (chosen_j, _) in chosen.items()):
                    continue                                                  # order would flip
                chosen[i] = (j, c)
                search(i + 1, used | {j}, total + c[0], chosen)
                del chosen[i]

        search(0, frozenset(), 0.0, {})
        return {i: c[1:] for i, (_, c) in best[1].items()}

    def filtered(self, z):
        """Median of the raiser's recent distances; restarts after a gap or a jump (new person)."""
        now = time.monotonic()
        if now - self.last_match_time > self.smooth_reset or \
                (self.smooth and abs(z - float(np.median(self.smooth))) > self.smooth_jump):
            self.smooth.clear()
        self.last_match_time = now
        self.smooth.append(z)
        return float(np.median(self.smooth))

    def release_target(self):
        if self.target_box is not None:
            self.target_box = None
            self.target_miss = 0
            self.smooth.clear()

    def select_target(self, raised, matches):
        """Index in raised of the person to measure, or None while the target is briefly lost.

        The first person to raise a hand is locked and followed frame to frame by box overlap,
        even when others raise a hand or stand closer. When they lower the hand (missing from
        the raisers for release_frames frames) the nearest measured raiser becomes the target.
        """
        if self.target_box is not None:
            overlaps = [iou(p.bbox, self.target_box) for p in raised]
            if overlaps and max(overlaps) >= self.track_iou:
                self.target_miss = 0
                return int(np.argmax(overlaps))
            self.target_miss += 1
            if self.target_miss < self.release_frames:
                return None
            self.get_logger().info('target lowered the hand: switching to the nearest raiser')
            self.release_target()
        fb = self.focal * self.baseline
        if matches:
            i = min(matches, key=lambda k: fb / matches[k][0])        # nearest measured raiser
        else:
            i = max(range(len(raised)), key=lambda k: raised[k].bbox[3] - raised[k].bbox[1])
        self.smooth.clear()
        self.raise_start = time.monotonic()
        self.get_logger().info('new target: ' + (f'raiser at {fb / matches[i][0]:.2f} m' if i in matches
                                                  else 'raiser not seen by the right camera yet'))
        return i

    def measure(self, out, match, msg):
        """Fill distance and position of out from a (disparity, u, v) match."""
        d, u, v = match
        z = self.filtered(self.focal * self.baseline / d)
        cx = self.cx if self.cx >= 0 else msg.image_width / 2
        cy = self.cy if self.cy >= 0 else msg.image_height / 2
        out.matched, out.disparity, out.distance = True, d, z
        out.position = Point(x=(u - cx) * z / self.focal, y=(v - cy) * z / self.focal, z=z)
        out.in_range = self.min_d <= z <= self.max_d

    def on_left(self, msg):
        if self.calib is not None and self.calib['size'] != (msg.image_width, msg.image_height):
            self.get_logger().error(
                f'stereo calibration is for {self.calib["size"]}, images are '
                f'{msg.image_width}x{msg.image_height}: recalibrate', throttle_duration_sec=10.0)
        raised = [p for p in msg.persons if p.hand_raised]
        self.raised_count = self.raised_count + 1 if raised else 0
        out = HandRaiseTarget(header=msg.header, distance=NAN, disparity=NAN, position=Point())
        out.header.frame_id = self.frame_id
        now = time.monotonic()
        right_ok = self.right is not None and now - self.right_time < self.max_age
        locked = self.locked_box is not None

        if locked:
            # Locked target: followed among everybody, raised hand or not
            people = list(msg.persons)
            overlaps = [iou(p.bbox, self.locked_box) for p in people]
            i = int(np.argmax(overlaps)) if overlaps and max(overlaps) >= self.track_iou else None
            if i is None:
                if now - self.locked_seen > self.lock_lost:
                    self.get_logger().info(f'locked target out of sight for {self.lock_lost:.0f} s: released')
                    self.locked_box = None
                    self.release_target()
                    locked = False
            else:
                self.locked_box, self.locked_seen = people[i].bbox, now
            if locked and not self.follow_locked and now - self.locked_at > self.lock_publish:
                self.get_logger().info('target position sent: lock released')
                self.locked_box = None
                self.release_target()
                locked = False
            if locked:
                out.hand_raised = True
                out.bbox = self.locked_box
                matches = self.assign(people, list(self.right.persons), prefer_raised=False) \
                    if right_ok and i is not None else {}
                if i in matches:
                    self.measure(out, matches[i], msg)

        if not locked:
            out.hand_raised = self.raised_count >= self.confirm
            if raised:
                self.last_raise = now
            if out.hand_raised and not right_ok:
                self.get_logger().warn('no recent detections from the right camera', throttle_duration_sec=5.0)
            if not out.hand_raised and self.target_box is not None and now - self.last_raise <= self.raise_gap:
                # The detector misses the raised hand for a few frames now and then: keep the
                # target and its raise timer through short gaps
                out.hand_raised, out.bbox = True, self.target_box
            elif not out.hand_raised:
                self.release_target()
            else:
                matches = self.assign(raised, list(self.right.persons)) if right_ok else {}
                i = self.select_target(raised, matches)
                if i is None:
                    out.bbox = self.target_box             # target missing for a frame or two: hold
                else:
                    out.bbox = self.target_box = raised[i].bbox
                if i in matches:
                    self.measure(out, matches[i], msg)
                if self.target_box is not None and now - self.raise_start >= self.lock_hold:
                    self.locked_box, self.locked_seen, self.locked_at = self.target_box, now, now
                    locked = True
                    self.get_logger().info(f'hand raised for {self.lock_hold:.0f} s: target locked'
                                           + (f' at {out.distance:.2f} m' if out.matched else ''))

        self.pub.publish(out)
        if locked and out.matched and out.in_range:
            # left rectified optical frame -> baseline midpoint in ROS body axes (for the robot goal)
            q = out.position
            pt = PointStamped(header=out.header)
            pt.header.frame_id = self.point_frame
            pt.point = Point(x=q.z, y=-(q.x - self.baseline / 2), z=-q.y)
            self.point_pub.publish(pt)

        state = (out.hand_raised, out.matched, out.in_range)
        if state != self.last_state:
            self.last_state = state
            if not out.hand_raised:
                self.get_logger().info('no raised hand')
            elif not out.matched:
                self.get_logger().info('hand raised, not found in the right camera')
            else:
                self.get_logger().info(f'hand raised at {out.distance:.2f} m (disparity {out.disparity:.1f} px): '
                                       + ('IN RANGE' if out.in_range else 'out of range'))


def main():
    rclpy.init()
    node = StereoRange()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Stereo calibration of the two Pi cameras with a chessboard (runs on abc).

Hold the board still where both cameras see it, at many positions, distances and tilts.
A view is captured automatically when the board has been still for a few frames and
differs enough from the views already captured. With target_pairs pairs the node
calibrates each camera, then the stereo pair, and writes output_file (used by
stereo_range) plus the captured images, then exits.

Subscribes:  /left/camera/image_raw                (raw, same Pi)
             /right/camera/image_raw/compressed    (JPEG from cam1)
Publishes:   /calibration/preview/compressed       left | right with the detected corners
"""
import datetime
import os
import time

import cv2
import numpy as np
import rclpy
import yaml
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image

from stereo_hand_raise.pose_detector_node import image_to_bgr


class View:
    """Latest image and chessboard state of one camera."""

    def __init__(self):
        self.img = None
        self.stamp = 0.0
        self.corners = None
        self.still = 0
        self.saved = []      # corners of the captured views


def mean_shift(a, b):
    return float(np.mean(np.linalg.norm(a.reshape(-1, 2) - b.reshape(-1, 2), axis=1)))


class StereoCalibrator(Node):
    def __init__(self):
        super().__init__('stereo_calibrator')
        self.declare_parameter('left_topic', '/left/camera/image_raw')
        self.declare_parameter('right_topic', '/right/camera/image_raw/compressed')
        self.declare_parameter('boards', ['8x5', '9x6'])     # inner corners to try (cols x rows)
        self.declare_parameter('square', 0.042)              # m
        self.declare_parameter('target_pairs', 20)
        self.declare_parameter('still_frames', 3)            # consecutive frames with corners within still_px
        self.declare_parameter('still_px', 1.5)
        self.declare_parameter('min_change_px', 30.0)        # new view must differ this much from all saved
        self.declare_parameter('max_skew', 0.3)              # s between the left and right images
        self.declare_parameter('output_file', os.path.expanduser('~/.ros/stereo_calib.yaml'))
        self.declare_parameter('image_dir', os.path.expanduser('~/stereo_calib'))

        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.boards = [tuple(int(v) for v in b.lower().split('x')) for b in p('boards')]
        self.board = None                                    # locked once found
        self.square = float(p('square'))
        self.target = int(p('target_pairs'))
        self.still_frames, self.still_px = int(p('still_frames')), float(p('still_px'))
        self.min_change, self.max_skew = float(p('min_change_px')), float(p('max_skew'))
        self.output_file, self.image_dir = p('output_file'), p('image_dir')
        os.makedirs(self.image_dir, exist_ok=True)

        self.left, self.right = View(), View()
        self.pairs = []                                      # (left corners, right corners)
        self.size = None
        self.done = False
        self.create_subscription(Image, p('left_topic'), self.on_left, qos_profile_sensor_data)
        self.create_subscription(CompressedImage, p('right_topic'), self.on_right, qos_profile_sensor_data)
        self.preview_pub = self.create_publisher(CompressedImage, '/calibration/preview/compressed',
                                                 qos_profile_sensor_data)
        self.create_timer(0.2, self.tick)
        self.get_logger().info(
            f'boards {p("boards")} (inner corners), square {self.square * 100:.1f} cm, '
            f'{self.target} pairs -> {self.output_file}')

    def on_left(self, msg):
        self.left.img, self.left.stamp = image_to_bgr(msg), time.monotonic()

    def on_right(self, msg):
        img = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        if img is not None:
            self.right.img, self.right.stamp = img, time.monotonic()

    def find(self, img):
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        for board in ([self.board] if self.board else self.boards):
            ok, corners = cv2.findChessboardCornersSB(gray, board, flags=cv2.CALIB_CB_NORMALIZE_IMAGE)
            if ok:
                if self.board is None:
                    self.board = board
                    self.get_logger().info(f'chessboard found: {board[0]}x{board[1]} inner corners')
                return corners.astype(np.float32)
        return None

    def update(self, view):
        corners = self.find(view.img)
        if corners is None or view.corners is None or mean_shift(corners, view.corners) > self.still_px:
            view.still = 0
        else:
            view.still += 1
        view.corners = corners
        return corners is not None and view.still >= self.still_frames

    def new_pose(self, corners, saved):
        return all(mean_shift(corners, s) > self.min_change for s in saved)

    def tick(self):
        if self.done or self.left.img is None or self.right.img is None:
            return
        now = time.monotonic()
        if now - self.left.stamp > 1.0 or now - self.right.stamp > 1.0:
            self.get_logger().warn('waiting for images from both cameras', throttle_duration_sec=5.0)
            return
        left_img, right_img = self.left.img, self.right.img
        self.size = (left_img.shape[1], left_img.shape[0])
        still_l, still_r = self.update(self.left), self.update(self.right)
        in_sync = abs(self.left.stamp - self.right.stamp) < self.max_skew
        captured = False
        if still_l and still_r and in_sync and \
                self.new_pose(self.left.corners, [a for a, _ in self.pairs]):
            self.pairs.append((self.left.corners.copy(), self.right.corners.copy()))
            n = len(self.pairs)
            cv2.imwrite(os.path.join(self.image_dir, f'pair{n:02d}_left.png'), left_img)
            cv2.imwrite(os.path.join(self.image_dir, f'pair{n:02d}_right.png'), right_img)
            self.get_logger().info(f'captured pair {n}/{self.target}')
            captured = True
        self.publish_preview(left_img, right_img, captured)
        if len(self.pairs) >= self.target:
            self.done = True
            self.calibrate()

    def publish_preview(self, left_img, right_img, captured):
        views = []
        for img, view in ((left_img, self.left), (right_img, self.right)):
            img = img.copy()
            if view.corners is not None:
                cv2.drawChessboardCorners(img, self.board, view.corners, True)
            views.append(img)
        img = np.hstack(views)
        status = 'CAPTURED' if captured else ('hold still' if self.left.corners is not None
                                              and self.right.corners is not None else 'board not in both')
        cv2.putText(img, f'pairs {len(self.pairs)}/{self.target}  {status}', (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 0) if captured else (0, 200, 255), 2)
        ok, jpg = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if ok:
            self.preview_pub.publish(CompressedImage(format='jpeg', data=jpg.tobytes()))

    def calibrate(self):
        cols, rows = self.board
        obj = np.zeros((cols * rows, 3), np.float32)
        obj[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * self.square
        objs = [obj] * len(self.pairs)
        left = [a for a, _ in self.pairs]
        right = [b for _, b in self.pairs]
        # Narrow field of view: focal length and board distance are hard to separate per camera,
        # so the stereo step refines both cameras' intrinsics jointly (on synthetic data this cut
        # the distance error from ~2 % mean / 8 % worst with fixed intrinsics to 0.5 % / 1.4 %).
        flags = cv2.CALIB_FIX_K3 | cv2.CALIB_ZERO_TANGENT_DIST
        self.get_logger().info(f'calibrating with {len(self.pairs)} pairs ...')
        rms_l, k1, d1, _, _ = cv2.calibrateCamera(objs, left, self.size, None, None, flags=flags)
        rms_r, k2, d2, _, _ = cv2.calibrateCamera(objs, right, self.size, None, None, flags=flags)
        criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 200, 1e-7)
        rms_s, k1, d1, k2, d2, r, t, _, _ = cv2.stereoCalibrate(
            objs, left, right, k1, d1, k2, d2, self.size, criteria=criteria,
            flags=flags | cv2.CALIB_USE_INTRINSIC_GUESS)
        r1, r2, p1, p2, q, _, _ = cv2.stereoRectify(k1, d1, k2, d2, self.size, r, t,
                                                     flags=cv2.CALIB_ZERO_DISPARITY, alpha=0)
        baseline = float(np.linalg.norm(t))
        out = {
            'date': datetime.datetime.now().isoformat(timespec='seconds'),
            'image_width': self.size[0], 'image_height': self.size[1],
            'board_inner_corners': [cols, rows], 'square': self.square, 'pairs': len(self.pairs),
            'rms_left': float(rms_l), 'rms_right': float(rms_r), 'rms_stereo': float(rms_s),
            'baseline': baseline,
        }
        for name, m in (('K1', k1), ('D1', d1), ('K2', k2), ('D2', d2), ('R', r), ('T', t),
                        ('R1', r1), ('R2', r2), ('P1', p1), ('P2', p2), ('Q', q)):
            out[name] = np.asarray(m, dtype=float).tolist()
        os.makedirs(os.path.dirname(self.output_file), exist_ok=True)
        with open(self.output_file, 'w') as f:
            yaml.safe_dump(out, f, default_flow_style=None, sort_keys=False)
        self.get_logger().info(
            f'RMS reprojection error: left {rms_l:.3f} px, right {rms_r:.3f} px, stereo {rms_s:.3f} px')
        self.get_logger().info(
            f'fx left {k1[0, 0]:.1f} px, right {k2[0, 0]:.1f} px; baseline {baseline * 100:.1f} cm; '
            f'rectified focal {p1[0, 0]:.1f} px')
        self.get_logger().info(f'saved {self.output_file} (images in {self.image_dir})')
        raise SystemExit


def main():
    rclpy.init()
    node = StereoCalibrator()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

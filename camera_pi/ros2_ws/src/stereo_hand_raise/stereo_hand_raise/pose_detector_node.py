#!/usr/bin/env python3
"""YOLO pose (NCNN) on the local camera: people, keypoints and raised hands.

Subscribes:  camera/image_raw            sensor_msgs/Image (camera_ros, same Pi)
             /hand_raise/target          hand_raise_msgs/HandRaiseTarget (only to label the
                                         annotated image with the stereo distance)
Publishes:   persons                     hand_raise_msgs/PersonArray
             hand_raise/annotated/compressed  sensor_msgs/CompressedImage (publish_annotated)

Run it in the camera's namespace (/left on abc, /right on cam1). Only the newest frame
is processed: when inference is slower than the camera, older frames are dropped.
"""
import os
import time

import cv2
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import CompressedImage, Image

from hand_raise_msgs.msg import HandRaiseTarget, Person, PersonArray
from stereo_hand_raise.yolo_pose_ncnn import YoloPoseNcnn, draw_person, hand_raised

# camera_ros encodings -> (channels, OpenCV conversion to BGR or None)
ENCODINGS = {
    'bgr8': (3, None),
    'rgb8': (3, cv2.COLOR_RGB2BGR),
    'bgra8': (4, cv2.COLOR_BGRA2BGR),
    'rgba8': (4, cv2.COLOR_RGBA2BGR),
    'mono8': (1, cv2.COLOR_GRAY2BGR),
}


def image_to_bgr(msg):
    channels, conversion = ENCODINGS[msg.encoding]
    buf = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
    img = buf[:, :msg.width * channels].reshape(msg.height, msg.width, channels)
    return cv2.cvtColor(img, conversion) if conversion is not None else img


class PoseDetector(Node):
    def __init__(self):
        super().__init__('pose_detector')
        model_dir = os.path.join(get_package_share_directory('stereo_hand_raise'),
                                 'models', 'yolo11n-pose_ncnn_model')
        self.declare_parameter('model_dir', model_dir)
        self.declare_parameter('input_height', 480)      # must match the NCNN export size
        self.declare_parameter('input_width', 640)
        self.declare_parameter('threads', 4)
        self.declare_parameter('conf', 0.4)
        self.declare_parameter('iou', 0.5)
        self.declare_parameter('kpt_conf', 0.5)
        self.declare_parameter('raise_margin', 0.3)       # wrist above shoulder by 0.3 * torso
        self.declare_parameter('image_topic', 'camera/image_raw')
        self.declare_parameter('publish_annotated', False)
        self.declare_parameter('draw_only_raised', True)  # annotated image: hide people not raising a hand
        self.declare_parameter('annotated_quality', 70)
        self.declare_parameter('target_topic', '/hand_raise/target')

        p = lambda n: self.get_parameter(n).value  # noqa: E731
        mdir = p('model_dir')
        self.model = YoloPoseNcnn(os.path.join(mdir, 'model.ncnn.param'), os.path.join(mdir, 'model.ncnn.bin'),
                                  (int(p('input_height')), int(p('input_width'))), int(p('threads')))
        self.conf, self.iou = float(p('conf')), float(p('iou'))
        self.kpt_conf, self.margin = float(p('kpt_conf')), float(p('raise_margin'))
        self.publish_annotated = bool(p('publish_annotated'))
        self.draw_only_raised = bool(p('draw_only_raised'))
        self.quality = int(p('annotated_quality'))

        latest_only = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                                 reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, p('image_topic'), self.on_image, latest_only)
        self.persons_pub = self.create_publisher(PersonArray, 'persons', 10)
        self.annotated_pub = None
        self.target = None
        if self.publish_annotated:
            self.annotated_pub = self.create_publisher(
                CompressedImage, 'hand_raise/annotated/compressed', latest_only)
            self.create_subscription(HandRaiseTarget, p('target_topic'),
                                     lambda m: setattr(self, 'target', m), 10)

        self.frames, self.infer_ms, self.last_log = 0, 0.0, time.monotonic()
        self.get_logger().info(
            f'YOLO pose NCNN {mdir} ({p("input_width")}x{p("input_height")}, {p("threads")} threads) '
            f'on {self.resolve_topic_name(p("image_topic"))}')

    def on_image(self, msg):
        try:
            bgr = image_to_bgr(msg)
        except (KeyError, ValueError) as e:
            self.get_logger().error(f'unsupported image {msg.encoding} {msg.width}x{msg.height}: {e}',
                                    throttle_duration_sec=5.0)
            return
        t0 = time.monotonic()
        detections = self.model.detect(bgr, self.conf, self.iou)
        ms = (time.monotonic() - t0) * 1000.0

        out = PersonArray(header=msg.header, image_width=msg.width, image_height=msg.height,
                          inference_ms=ms)
        for score, box, kpts in detections:
            out.persons.append(Person(score=score, bbox=box.astype(np.float32).tolist(),
                                      keypoints=kpts.astype(np.float32).reshape(-1).tolist(),
                                      hand_raised=hand_raised(kpts, self.kpt_conf, self.margin)))
        self.persons_pub.publish(out)

        if self.annotated_pub is not None:
            self.publish_annotated_image(msg, bgr, out)

        self.frames += 1
        self.infer_ms += ms
        now = time.monotonic()
        if now - self.last_log >= 10.0:
            self.get_logger().info(f'{self.frames / (now - self.last_log):.1f} fps, '
                                   f'inference {self.infer_ms / max(1, self.frames):.0f} ms, '
                                   f'{len(out.persons)} people')
            self.frames, self.infer_ms, self.last_log = 0, 0.0, now

    def publish_annotated_image(self, msg, bgr, out):
        img = bgr.copy()
        target = self.target
        for person in out.persons:
            if self.draw_only_raised and not person.hand_raised:
                continue
            kpts = np.array(person.keypoints).reshape(17, 3)
            label = None
            if person.hand_raised and target is not None and target.matched and \
                    np.allclose(target.bbox, person.bbox, atol=1.0):
                label = f'HAND RAISED {target.distance:.2f} m ' + ('IN RANGE' if target.in_range else 'OUT')
            draw_person(img, person.bbox, kpts, person.hand_raised, self.kpt_conf, label)
        cv2.putText(img, f'{out.inference_ms:.0f} ms', (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 2)
        ok, jpg = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
        if ok:
            self.annotated_pub.publish(CompressedImage(header=msg.header, format='jpeg', data=jpg.tobytes()))


def main():
    rclpy.init()
    node = PoseDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

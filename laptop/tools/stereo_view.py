#!/usr/bin/env python3
"""Side-by-side viewer of the stereo hand-raise images (left = abc, right = cam1).

A plain OpenCV window instead of RViz: RViz's image panels go blank after the window has been
minimised on Windows. Press q or Esc in the window to quit.

  pixi run python tools\\stereo_view.py
"""
import time
import cv2
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage

TOPICS = {'left': '/left/hand_raise/annotated/compressed',
          'right': '/right/hand_raise/annotated/compressed'}
STALE = 2.0   # s without a frame before a side is shown as "no image"
HEIGHT = 480  # display height of each side


def blank(text):
    img = np.zeros((HEIGHT, HEIGHT, 3), np.uint8)
    cv2.putText(img, text, (20, HEIGHT // 2), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
    return img


def main():
    rclpy.init()
    n = rclpy.create_node('stereo_view')
    frames = {k: (None, 0.0) for k in TOPICS}

    def store(side):
        def cb(msg):
            img = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
            if img is not None:
                frames[side] = (img, time.time())
        return cb

    for side, topic in TOPICS.items():
        n.create_subscription(CompressedImage, topic, store(side), qos_profile_sensor_data)
    cv2.namedWindow('stereo', cv2.WINDOW_NORMAL)
    try:
        while True:
            rclpy.spin_once(n, timeout_sec=0.03)
            sides = []
            for side in TOPICS:
                img, t = frames[side]
                if img is None or time.time() - t > STALE:
                    sides.append(blank(f'{side}: no image'))
                else:
                    sides.append(cv2.resize(img, (round(img.shape[1] * HEIGHT / img.shape[0]), HEIGHT)))
            cv2.imshow('stereo', np.hstack(sides))
            if cv2.waitKey(1) & 0xFF in (ord('q'), 27):
                break
            if cv2.getWindowProperty('stereo', cv2.WND_PROP_VISIBLE) < 1:
                break                                  # window closed with the X button
    finally:
        cv2.destroyAllWindows()
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

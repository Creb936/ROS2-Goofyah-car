"""Measure the annotated detection images from both stereo cameras received on this PC."""
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage

rclpy.init()
n = rclpy.create_node('stereo_rx_test')
got = {'left': [], 'right': []}
for side in got:
    n.create_subscription(CompressedImage, f'/{side}/hand_raise/annotated/compressed',
                          lambda m, s=side: got[s].append(len(m.data)), qos_profile_sensor_data)
end = time.time() + 20
while time.time() < end and min(len(v) for v in got.values()) < 3:
    rclpy.spin_once(n, timeout_sec=0.1)
for v in got.values():
    v.clear()
end = time.time() + 5
while time.time() < end:
    rclpy.spin_once(n, timeout_sec=0.01)
for side, v in got.items():
    print('%s annotated on this PC: %.1f fps, %.0f KB/frame' % (side, len(v) / 5, (sum(v) / len(v) / 1024) if v else 0))

"""Measure the stereo calibration preview received on this PC."""
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage

rclpy.init()
n = rclpy.create_node('calib_rx_test')
got = []
n.create_subscription(CompressedImage, '/calibration/preview/compressed', lambda m: got.append(len(m.data)),
                      qos_profile_sensor_data)
end = time.time() + 20
while time.time() < end and len(got) < 3:
    rclpy.spin_once(n, timeout_sec=0.1)
got.clear()
end = time.time() + 5
while time.time() < end:
    rclpy.spin_once(n, timeout_sec=0.01)
print('calibration preview on this PC: %.1f fps, %.0f KB/frame' % (len(got) / 5, (sum(got) / len(got) / 1024) if got else 0))

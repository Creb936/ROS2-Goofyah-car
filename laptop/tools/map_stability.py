"""With the robot still: count /map publishers and measure how much map->odom moves."""
import math, time, rclpy, tf2_ros
from rclpy.time import Time
rclpy.init(); n = rclpy.create_node('map_stability')
buf = tf2_ros.Buffer(); tf2_ros.TransformListener(buf, n)
end = time.time() + 5
while time.time() < end: rclpy.spin_once(n, timeout_sec=0.05)
print('/map publishers:', [i.node_name for i in n.get_publishers_info_by_topic('/map')])
xs, ys, yaws = [], [], []
end = time.time() + 20
while time.time() < end:
    rclpy.spin_once(n, timeout_sec=0.05)
    try:
        t = buf.lookup_transform('map', 'odom', Time()).transform
        q = t.rotation
        xs.append(t.translation.x); ys.append(t.translation.y)
        yaws.append(math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))))
    except tf2_ros.TransformException:
        pass
if xs:
    print('map->odom over 20 s: x range %.1f mm, y range %.1f mm, yaw range %.2f deg (%d samples)' % (
        1000 * (max(xs) - min(xs)), 1000 * (max(ys) - min(ys)), max(yaws) - min(yaws), len(xs)))

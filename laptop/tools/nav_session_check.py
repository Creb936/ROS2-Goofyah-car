"""Check a saved-map navigation session: map source, AMCL pose and TF."""
import math, time, rclpy, tf2_ros
from rclpy.time import Time
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.qos import QoSProfile, DurabilityPolicy
rclpy.init(); n = rclpy.create_node('nav_session_check'); st = {}
qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
n.create_subscription(OccupancyGrid, '/map', lambda m: st.__setitem__('map', m.info), qos)
n.create_subscription(OccupancyGrid, '/global_costmap/costmap', lambda m: st.__setitem__('gc', m.info), qos)
n.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', lambda m: st.__setitem__('amcl', m), qos)
buf = tf2_ros.Buffer(); tf2_ros.TransformListener(buf, n)
end = time.time() + 15
while time.time() < end: rclpy.spin_once(n, timeout_sec=0.1)
yaw = lambda q: math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
print('/map publishers:', [i.node_name for i in n.get_publishers_info_by_topic('/map')])
for k, t in (('map', '/map'), ('gc', '/global_costmap/costmap')):
    i = st.get(k); print(f'{t:24s}', '%dx%d' % (i.width, i.height) if i else 'NOT RECEIVED')
a = st.get('amcl')
if a:
    p = a.pose.pose; c = a.pose.covariance
    print('AMCL pose: x=%.3f y=%.3f yaw=%.1f deg (std x %.2f m, y %.2f m, yaw %.1f deg)' % (
        p.position.x, p.position.y, yaw(p.orientation), math.sqrt(c[0]), math.sqrt(c[7]), math.degrees(math.sqrt(c[35]))))
else:
    print('AMCL pose: not received yet')
try:
    t = buf.lookup_transform('map', 'base_link', Time()).transform
    print('TF map->base_link: x=%.3f y=%.3f yaw=%.1f deg' % (t.translation.x, t.translation.y, yaw(t.rotation)))
except tf2_ros.TransformException as e:
    print('TF map->base_link MISSING:', type(e).__name__)

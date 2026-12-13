"""Check that the global and local costmaps are being published."""
import time, rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import QoSProfile, DurabilityPolicy
rclpy.init(); n = rclpy.create_node('costmap_check'); got = {}
for t in ('/map', '/global_costmap/costmap', '/local_costmap/costmap'):
    n.create_subscription(OccupancyGrid, t, lambda m, t=t: got.__setitem__(t, m.info), QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
end = time.time() + 20
while time.time() < end and len(got) < 3: rclpy.spin_once(n, timeout_sec=0.1)
for t in ('/map', '/global_costmap/costmap', '/local_costmap/costmap'):
    i = got.get(t); print(f'{t:26s} {"%dx%d" % (i.width, i.height) if i else "NOT RECEIVED"}')

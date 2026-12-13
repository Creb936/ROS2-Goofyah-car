"""Print the size of /map and both costmaps every time they change, for N seconds."""
import sys, time, rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import QoSProfile, DurabilityPolicy
secs = float(sys.argv[1]) if len(sys.argv) > 1 else 30
rclpy.init(); n = rclpy.create_node('costmap_watch'); last = {}; hist = {}
def cb(m, t):
    s = (m.info.width, m.info.height)
    hist.setdefault(t, []).append(s)
for t in ('/map', '/global_costmap/costmap', '/local_costmap/costmap'):
    n.create_subscription(OccupancyGrid, t, lambda m, t=t: cb(m, t), QoSProfile(depth=5, durability=DurabilityPolicy.TRANSIENT_LOCAL))
print('/map publishers:', [i.node_name for i in n.get_publishers_info_by_topic('/map')] or 'discovering...')
end = time.time() + secs
while time.time() < end: rclpy.spin_once(n, timeout_sec=0.1)
print('/map publishers:', [i.node_name for i in n.get_publishers_info_by_topic('/map')])
print('/global_costmap publishers:', [i.node_name for i in n.get_publishers_info_by_topic('/global_costmap/costmap')])
for t, h in hist.items():
    sizes = sorted(set(h))
    print(f'{t:26s} {len(h):3d} msgs, sizes seen: {", ".join("%dx%d" % s for s in sizes)}')

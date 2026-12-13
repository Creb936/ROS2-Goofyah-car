"""Record where the robot is on the map being saved, for AMCL's initial pose.

Usage: python save_pose_params.py <map_base_path_without_ext>
Writes <map>_nav2_params.yaml = config/nav2_params.yaml with the AMCL initial pose set to the
robot's current map->base_link pose, so a navigation session on this map starts localized
as long as the robot has not been moved.
"""
import math
import os
import sys
import time

import rclpy
import tf2_ros
import yaml
from rclpy.time import Time

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
out_base = sys.argv[1]

rclpy.init()
n = rclpy.create_node('save_pose_params')
buf = tf2_ros.Buffer()
tf2_ros.TransformListener(buf, n)
pose = None
end = time.time() + 15
while time.time() < end and pose is None:
    rclpy.spin_once(n, timeout_sec=0.1)
    try:
        t = buf.lookup_transform('map', 'base_link', Time()).transform
        q = t.rotation
        pose = (t.translation.x, t.translation.y,
                math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
    except tf2_ros.TransformException:
        pass
n.destroy_node()
rclpy.shutdown()
if pose is None:
    sys.exit('could not get map -> base_link')

p = yaml.safe_load(open(os.path.join(HERE, 'config', 'nav2_params.yaml')))
amcl = p['amcl']['ros__parameters']
amcl['set_initial_pose'] = True
amcl['laser_max_range'] = 12.0   # RPLIDAR A2M8
amcl['initial_pose'] = {'x': float(pose[0]), 'y': float(pose[1]), 'z': 0.0, 'yaw': float(pose[2])}
with open(out_base + '_nav2_params.yaml', 'w') as f:
    f.write(f'# nav2_params.yaml + AMCL initial pose where the robot was when {os.path.basename(out_base)} was saved\n')
    yaml.safe_dump(p, f, sort_keys=False, default_flow_style=None)
print('robot pose on the map: x=%.3f y=%.3f yaw=%.1f deg' % (pose[0], pose[1], math.degrees(pose[2])))

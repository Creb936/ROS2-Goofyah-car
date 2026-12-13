"""Count 'Message Filter dropping' / TF extrapolation log lines per node over a time window."""
import sys, time, collections
import rclpy
from rcl_interfaces.msg import Log
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
secs = float(sys.argv[1]) if len(sys.argv) > 1 else 60
rclpy.init(); n = rclpy.create_node('rosout_drops')
drops, extrap = collections.Counter(), collections.Counter()
def cb(m):
    if 'Message Filter dropping' in m.msg:
        drops[(m.name, m.msg.split('reason')[-1].strip(" '"))] += 1
    elif 'extrapolation' in m.msg:
        extrap[m.name] += 1
n.create_subscription(Log, '/rosout', cb, QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE))
end = time.time() + secs
while time.time() < end: rclpy.spin_once(n, timeout_sec=0.1)
print(f'over {secs:.0f} s:')
for (name, why), c in drops.most_common(): print(f'  drop  {name:28s} x{c:3d}  ({why})')
for name, c in extrap.most_common(): print(f'  TF extrapolation {name:20s} x{c}')
if not drops and not extrap: print('  no scan drops, no TF extrapolation errors')

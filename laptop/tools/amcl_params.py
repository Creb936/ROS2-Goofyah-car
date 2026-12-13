"""Read AMCL's initial-pose parameters from the running node."""
import time, rclpy
from rcl_interfaces.srv import GetParameters
rclpy.init(); n = rclpy.create_node('amcl_params_check')
names = ['set_initial_pose', 'initial_pose.x', 'initial_pose.y', 'initial_pose.yaw', 'laser_max_range', 'always_reset_initial_pose']
c = n.create_client(GetParameters, '/amcl/get_parameters')
if c.wait_for_service(timeout_sec=15):
    f = c.call_async(GetParameters.Request(names=names)); end = time.time() + 10
    while not f.done() and time.time() < end: rclpy.spin_once(n, timeout_sec=0.1)
    if f.done():
        for k, v in zip(names, f.result().values):
            val = {1: v.bool_value, 2: v.integer_value, 3: v.double_value, 4: v.string_value}.get(v.type, '(not set)')
            print(f'{k:26s} {val}')
else:
    print('amcl parameter service not available')

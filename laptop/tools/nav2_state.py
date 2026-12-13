"""Print the lifecycle state of the main Nav2 / SLAM nodes."""
import time
import rclpy
from lifecycle_msgs.srv import GetState

NODES = ['slam_toolbox', 'controller_server', 'planner_server', 'behavior_server', 'bt_navigator',
         'velocity_smoother', 'collision_monitor']
rclpy.init()
n = rclpy.create_node('nav2_state_check')
for name in NODES:
    c = n.create_client(GetState, f'/{name}/get_state')
    if not c.wait_for_service(timeout_sec=10.0):
        print(f'{name:18s} no service')
        continue
    f = c.call_async(GetState.Request())
    end = time.time() + 5
    while not f.done() and time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.1)
    print(f'{name:18s} {f.result().current_state.label if f.done() else "timeout"}')
n.destroy_node()
rclpy.shutdown()

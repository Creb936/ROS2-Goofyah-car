#!/usr/bin/env python3
"""Send the robot back to the map origin (its start pose) with Nav2 and wait for the result."""
import time
import rclpy
from rclpy.action import ActionClient
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus

rclpy.init()
n = rclpy.create_node('go_home')
ac = ActionClient(n, NavigateToPose, 'navigate_to_pose')
if not ac.wait_for_server(timeout_sec=15.0):
    raise SystemExit('navigate_to_pose not available')
g = NavigateToPose.Goal()
g.pose = PoseStamped()
g.pose.header.frame_id = 'map'
g.pose.header.stamp = n.get_clock().now().to_msg()
g.pose.pose.orientation.w = 1.0
f = ac.send_goal_async(g)
rclpy.spin_until_future_complete(n, f)
gh = f.result()
if not gh.accepted:
    raise SystemExit('goal rejected')
print('going home', flush=True)
r = gh.get_result_async()
rclpy.spin_until_future_complete(n, r, timeout_sec=120.0)
st = r.result().status if r.done() else None
print({GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED', GoalStatus.STATUS_ABORTED: 'ABORTED',
       GoalStatus.STATUS_CANCELED: 'CANCELED'}.get(st, f'status {st}'), flush=True)

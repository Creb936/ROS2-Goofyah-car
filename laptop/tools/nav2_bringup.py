#!/usr/bin/env python3
"""Bring the Nav2 lifecycle nodes up with generous timeouts (replaces lifecycle_manager autostart).

On Windows bt_navigator needs several seconds to load its behavior-tree plugins, longer
than the lifecycle manager's fixed service timeout, so its autostart aborts the whole
bringup ("bt_navigator/get_state ... async_send_request failed") and the costmaps are
never activated. This configures and then activates every node in the Nav2 order,
waiting up to TIMEOUT_S per step and retrying, and skips nodes already in the target state.
"""
import sys
import time

import rclpy
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState

NODES = ['controller_server', 'smoother_server', 'planner_server', 'route_server',
         'behavior_server', 'velocity_smoother', 'collision_monitor', 'bt_navigator',
         'waypoint_follower', 'docking_server']
TIMEOUT_S = 60.0
RETRIES = 3


def call(node, client, req, timeout):
    if not client.wait_for_service(timeout_sec=timeout):
        return None
    fut = client.call_async(req)
    end = time.time() + timeout
    while not fut.done() and time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    return fut.result() if fut.done() else None


def state_of(node, name):
    res = call(node, node.create_client(GetState, f'/{name}/get_state'), GetState.Request(), TIMEOUT_S)
    return res.current_state.id if res else None


def transition(node, name, transition_id, goal_state):
    client = node.create_client(ChangeState, f'/{name}/change_state')
    for attempt in range(1, RETRIES + 1):
        current = state_of(node, name)
        if current == goal_state:
            return True
        req = ChangeState.Request()
        req.transition.id = transition_id
        res = call(node, client, req, TIMEOUT_S)
        if res is not None and res.success:
            return True
        node.get_logger().warn(f'{name}: transition {transition_id} failed (attempt {attempt}), retrying')
        time.sleep(2.0)
    return False


def main():
    # Extra lifecycle nodes to bring up first, e.g. map_server amcl for a navigation session
    nodes = sys.argv[1:] + NODES
    rclpy.init()
    node = rclpy.create_node('nav2_bringup_helper')
    ok = True
    for name, tid, goal, label in (
            [(n, Transition.TRANSITION_CONFIGURE, State.PRIMARY_STATE_INACTIVE, 'configured') for n in nodes]
            + [(n, Transition.TRANSITION_ACTIVATE, State.PRIMARY_STATE_ACTIVE, 'active') for n in nodes]):
        t0 = time.time()
        if transition(node, name, tid, goal):
            node.get_logger().info(f'{name} {label} ({time.time() - t0:.1f} s)')
        else:
            node.get_logger().error(f'{name}: could not get {label}')
            ok = False
    if ok:
        node.get_logger().info('Managed nodes are active')
    node.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())

"""Laptop side of the split robot: SLAM Toolbox + Nav2 (+ RViz).

The Pi only runs the hardware stack (~/start_robot_hw.sh): /scan, /odom, IMU + EKF
(TF odom -> base_link), robot TF, and /cmd_vel -> ESP32 RPM. Everything here talks to
it over the Ethernet link; /cmd_vel produced by Nav2 goes back to the Pi.
"""
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    ExecuteProcess,
    DeclareLaunchArgument,
    EmitEvent,
    IncludeLaunchDescription,
    RegisterEventHandler,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.events import matches_action
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node, SetParameter
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def generate_launch_description():
    nav2_dir = get_package_share_directory('nav2_bringup')
    slam_params = os.path.join(
        get_package_share_directory('slam_toolbox'), 'config', 'mapper_params_online_async.yaml')

    params_file = LaunchConfiguration('params_file')
    rviz = LaunchConfiguration('rviz')

    # SLAM Toolbox: /scan + TF odom -> base_link from the Pi -> /map and TF map -> odom
    slam_node = LifecycleNode(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        namespace='',
        output='screen',
        parameters=[
            slam_params,
            {
                'use_sim_time': False,
                'map_frame': 'map',
                'odom_frame': 'odom',
                'base_frame': 'base_link',
                'scan_topic': '/scan',
                'resolution': 0.05,
                'max_laser_range': 12.0,
                'use_lifecycle_manager': False,
                # Data crosses the network: allow a little more TF latency
                'transform_timeout': 0.5,
                'tf_buffer_duration': 30.0,
                # Match scans often so odometry drift is corrected before it smears the map
                'minimum_travel_distance': 0.1,
                'minimum_travel_heading': 0.17,
                'minimum_time_interval': 0.2,
                'map_update_interval': 2.0,
                'do_loop_closing': True,
            },
        ],
    )

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_dir, 'launch', 'navigation_launch.py')),
        launch_arguments={
            'use_sim_time': 'false',
            # The lifecycle manager's fixed service timeout is too short for bt_navigator on
            # Windows; tools/nav2_bringup.py brings the nodes up instead
            'autostart': 'false',
            'params_file': params_file,
            # All Nav2 servers in one process: the Pi then sends /tf and /scan once to the
            # container instead of once per node (Wi-Fi traffic from the Pi was ~1.4 MB/s)
            'use_composition': 'True',
            'container_name': 'nav2_container',
        }.items(),
    )

    nav2_container = Node(
        package='rclcpp_components',
        executable='component_container_isolated',
        name='nav2_container',
        output='screen',
        parameters=[params_file, {'autostart': False}],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(HERE, 'config', 'nav2_params.yaml'),
            description='Nav2 parameters file',
        ),
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz'),

        slam_node,
        EmitEvent(event=ChangeState(
            lifecycle_node_matcher=matches_action(slam_node),
            transition_id=Transition.TRANSITION_CONFIGURE,
        )),
        RegisterEventHandler(OnStateTransition(
            target_lifecycle_node=slam_node,
            start_state='configuring',
            goal_state='inactive',
            entities=[EmitEvent(event=ChangeState(
                lifecycle_node_matcher=matches_action(slam_node),
                transition_id=Transition.TRANSITION_ACTIVATE,
            ))],
        )),

        # Give SLAM a moment to publish map -> odom before Nav2 starts
        nav2_container,

        TimerAction(period=5.0, actions=[
            # Tolerate a busy server missing a few heartbeats
            SetParameter(name='bond_timeout', value=10.0),
            nav2,
        ]),
        # Configure + activate the Nav2 nodes with long timeouts once they are up
        TimerAction(period=15.0, actions=[
            ExecuteProcess(
                cmd=[sys.executable, os.path.join(HERE, 'tools', 'nav2_bringup.py')],
                output='screen',
            ),
        ]),

        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', os.path.join(HERE, 'config', 'robot_nav2.rviz')],
            output='log',
            condition=IfCondition(rviz),
        ),
    ])

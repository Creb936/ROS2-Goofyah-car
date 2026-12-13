"""Navigation on a saved map (no SLAM): map_server + AMCL + Nav2 + RViz.

    ros2 launch launch/nav_map.launch.py map:=maps/map_X.yaml params_file:=maps/map_X_nav2_params.yaml

The robot hardware runs on the Pi (~/start_robot.sh). AMCL publishes map -> odom by matching
/scan against the saved map; its initial pose comes from the params file written when the map
was saved (set it again with "2D Pose Estimate" in RViz if the robot was moved).
"""
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def generate_launch_description():
    nav2_dir = get_package_share_directory('nav2_bringup')
    map_yaml = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    rviz = LaunchConfiguration('rviz')

    common = {
        'use_sim_time': 'false',
        # The lifecycle manager's fixed service timeout is too short on Windows;
        # tools/nav2_bringup.py brings the nodes up instead
        'autostart': 'false',
        'params_file': params_file,
        # One process for all servers: the Pi sends /tf and /scan once
        'use_composition': 'True',
        'container_name': 'nav2_container',
    }
    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_dir, 'launch', 'localization_launch.py')),
        launch_arguments={**common, 'map': map_yaml}.items(),
    )
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_dir, 'launch', 'navigation_launch.py')),
        launch_arguments=common.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument('map', description='Saved map yaml'),
        DeclareLaunchArgument('params_file', description='Nav2 params (with AMCL initial pose)'),
        DeclareLaunchArgument('rviz', default_value='true'),

        Node(package='rclcpp_components', executable='component_container_isolated',
             name='nav2_container', output='screen', parameters=[params_file, {'autostart': False}]),
        TimerAction(period=3.0, actions=[localization, navigation]),
        # map_server and amcl first, then the Nav2 servers
        TimerAction(period=15.0, actions=[
            ExecuteProcess(
                cmd=[sys.executable, os.path.join(HERE, 'tools', 'nav2_bringup.py'), 'map_server', 'amcl'],
                output='screen'),
        ]),
        Node(package='rviz2', executable='rviz2', name='rviz2', output='log',
             arguments=['-d', os.path.join(HERE, 'config', 'robot_nav2.rviz')],
             condition=IfCondition(rviz)),
    ])

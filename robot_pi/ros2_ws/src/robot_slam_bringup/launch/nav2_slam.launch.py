import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetParameter


def generate_launch_description():
    bringup_dir = get_package_share_directory('robot_slam_bringup')
    nav2_dir = get_package_share_directory('nav2_bringup')

    params_file = LaunchConfiguration('params_file')

    # 1. Sensors, odometry, TF, cmd_vel -> RPM and SLAM Toolbox (map -> odom)
    robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_dir, 'launch', 'robot_slam_bringup.launch.py')
        ),
        launch_arguments={'use_imu': LaunchConfiguration('use_imu')}.items(),
    )

    # 2. Nav2 navigation stack (no map_server/AMCL: SLAM provides /map)
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_dir, 'launch', 'navigation_launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'false',
            'autostart': 'true',
            'params_file': params_file,
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_imu',
            default_value='false',
            description='Run the MPU9250 + EKF',
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(bringup_dir, 'config', 'nav2_params.yaml'),
            description='Nav2 parameters file',
        ),
        robot,
        # Give LiDAR, odometry and SLAM time to publish TF before Nav2 starts
        # Let a busy server (e.g. planner resizing the SLAM costmap) miss a few
        # heartbeats before the lifecycle manager shuts the whole stack down
        TimerAction(period=5.0, actions=[
            SetParameter(name='bond_timeout', value=10.0),
            nav2,
        ]),
    ])

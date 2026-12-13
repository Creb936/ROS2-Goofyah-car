"""abc: stereo calibration with a chessboard (left camera + calibrator; no YOLO).

On cam1 first:  ros2 launch stereo_hand_raise right.launch.py detector:=false
Then on abc:    ros2 launch stereo_hand_raise calibrate.launch.py
Watch /calibration/preview/compressed in RViz. Result: ~/.ros/stereo_calib.yaml
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('stereo_hand_raise')
    return LaunchDescription([
        DeclareLaunchArgument('square', default_value='0.042', description='chessboard square size (m)'),
        DeclareLaunchArgument('target_pairs', default_value='20'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'camera_pose.launch.py')),
            launch_arguments={'side': 'left', 'detector': 'false'}.items(),
        ),
        Node(
            package='stereo_hand_raise', executable='stereo_calibrator', name='stereo_calibrator',
            output='screen',
            parameters=[{
                'square': ParameterValue(LaunchConfiguration('square'), value_type=float),
                'target_pairs': ParameterValue(LaunchConfiguration('target_pairs'), value_type=int),
            }],
        ),
    ])

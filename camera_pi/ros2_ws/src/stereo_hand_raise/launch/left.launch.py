"""abc (left camera): camera + YOLO pose NCNN + stereo distance to the person raising a hand.

    ros2 launch stereo_hand_raise left.launch.py
The right side runs on cam1:  ros2 launch stereo_hand_raise right.launch.py
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('stereo_hand_raise')
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=os.path.join(share, 'config', 'stereo.yaml')),
        DeclareLaunchArgument('publish_annotated', default_value='true'),
        DeclareLaunchArgument('threads', default_value='4'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'camera_pose.launch.py')),
            launch_arguments={'side': 'left',
                              'publish_annotated': LaunchConfiguration('publish_annotated'),
                              'threads': LaunchConfiguration('threads')}.items(),
        ),
        Node(
            package='stereo_hand_raise', executable='stereo_range', name='stereo_range',
            output='screen', parameters=[LaunchConfiguration('params_file')],
        ),
    ])

"""cam1 (right camera): camera + YOLO pose NCNN -> /right/persons for the stereo node on abc.

    ros2 launch stereo_hand_raise right.launch.py
    ros2 launch stereo_hand_raise right.launch.py detector:=false   (camera only, for calibration)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    share = get_package_share_directory('stereo_hand_raise')
    return LaunchDescription([
        DeclareLaunchArgument('publish_annotated', default_value='false'),
        DeclareLaunchArgument('threads', default_value='4'),
        DeclareLaunchArgument('detector', default_value='true'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'camera_pose.launch.py')),
            launch_arguments={'side': 'right',
                              'publish_annotated': LaunchConfiguration('publish_annotated'),
                              'threads': LaunchConfiguration('threads'),
                              'detector': LaunchConfiguration('detector')}.items(),
        ),
    ])

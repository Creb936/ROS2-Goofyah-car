"""One stereo side: Pi camera (camera_ros) + YOLO pose NCNN, in namespace /left or /right.

    ros2 launch stereo_hand_raise camera_pose.launch.py side:=right

Field of view: the full-sensor binned mode (1640x1232, 62 x 49 deg) is cropped on the ISP to a
centred square of fov_deg x fov_deg (ScalerCrop, in 3280x2464 sensor pixels; native focal length
2573 px from the chessboard calibration of 2026-12-10). The output is width x height (square).
fov_deg:=0 keeps the driver default (640x480 = centred 1280x960 crop, about 28 x 21 deg).
Changing the field of view needs a new stereo calibration.
"""
import math

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


SENSOR_W, SENSOR_H, SENSOR_F = 3280, 2464, 2573.0   # IMX219 native pixels, measured focal length


def camera_node(context):
    side = LaunchConfiguration('side').perform(context)
    width = int(LaunchConfiguration('width').perform(context))
    height = int(LaunchConfiguration('height').perform(context))
    fov = float(LaunchConfiguration('fov_deg').perform(context))
    params = {'width': width, 'height': height, 'frame_id': f'{side}_camera_optical'}
    if fov > 0:
        side_px = min(round(2 * SENSOR_F * math.tan(math.radians(fov) / 2)) // 2 * 2, SENSOR_H)
        params['sensor_mode'] = '1640:1232'
        params['ScalerCrop'] = [(SENSOR_W - side_px) // 2, (SENSOR_H - side_px) // 2, side_px, side_px]
    return [Node(package='camera_ros', executable='camera_node', name='camera', namespace=side,
                 output='screen', parameters=[params])]


def generate_launch_description():
    side = LaunchConfiguration('side')
    arg = lambda name, t: ParameterValue(LaunchConfiguration(name), value_type=t)  # noqa: E731
    return LaunchDescription([
        DeclareLaunchArgument('side', description='left (abc) or right (cam1)'),
        DeclareLaunchArgument('width', default_value='640'),
        DeclareLaunchArgument('height', default_value='640'),
        DeclareLaunchArgument('fov_deg', default_value='45',
                              description='horizontal = vertical field of view (square crop), 0 = default'),
        DeclareLaunchArgument('publish_annotated', default_value='false',
                              description='Publish hand_raise/annotated/compressed for RViz'),
        DeclareLaunchArgument('threads', default_value='4',
                              description='NCNN CPU threads (2 lowers the peak power draw)'),
        DeclareLaunchArgument('detector', default_value='true',
                              description='false = camera only (e.g. during stereo calibration)'),
        OpaqueFunction(function=camera_node),
        Node(
            package='stereo_hand_raise', executable='pose_detector', name='pose_detector',
            namespace=side, output='screen',
            parameters=[{'publish_annotated': arg('publish_annotated', bool),
                         'threads': arg('threads', int)}],
            condition=IfCondition(LaunchConfiguration('detector')),
        ),
    ])

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(
        get_package_share_directory('mpu9250_driver'), 'config', 'imu.yaml')

    return LaunchDescription([
        # MPU9250 -> imu/data_raw (+ imu/mag)
        Node(
            package='mpu9250_driver',
            executable='mpu9250_node',
            name='mpu9250',
            output='screen',
            parameters=[params],
        ),
        # Madgwick: imu/data_raw -> imu/data (with orientation)
        Node(
            package='imu_filter_madgwick',
            executable='imu_filter_madgwick_node',
            name='imu_filter',
            output='screen',
            parameters=[params],
        ),
    ])

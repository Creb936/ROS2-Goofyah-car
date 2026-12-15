import os
from pathlib import Path

from launch import LaunchDescription
from launch.actions import (
    GroupAction,
    DeclareLaunchArgument,
    EmitEvent,
    IncludeLaunchDescription,
    ExecuteProcess,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.events import matches_action
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    home = Path.home()

    urdf_path = home / 'ros2_ws/src/assembly_3.urdf'
    if not urdf_path.is_file():
        raise FileNotFoundError(f'Robot URDF not found: {urdf_path}')

    robot_description = urdf_path.read_text()

    slam_params = (
        '/opt/ros/jazzy/share/slam_toolbox/config/'
        'mapper_params_online_async.yaml'
    )

    cmd_vel_script = home / 'ros2_ws/src/tools/cmd_vel_to_rpm.py'
    if not cmd_vel_script.is_file():
        raise FileNotFoundError(
            f'cmd_vel_to_rpm.py not found: {cmd_vel_script}'
        )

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
                'minimum_travel_heading': 0.2,  # rad (default 0.5): correct heading during turns
                'use_lifecycle_manager': False,
            },
        ],
    )

    use_imu = LaunchConfiguration('use_imu')
    use_slam = LaunchConfiguration('use_slam')
    ekf_params = os.path.join(
        get_package_share_directory('robot_slam_bringup'), 'config', 'ekf.yaml')

    lidar_port = LaunchConfiguration('lidar_port')
    esp32_port = LaunchConfiguration('esp32_port')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_slam',
            default_value='true',
            description='Run SLAM Toolbox here (false when SLAM/Nav2 run on the laptop)',
        ),
        DeclareLaunchArgument(
            'use_imu',
            default_value='false',
            description='Run the MPU9250 + EKF (odom -> base_link from EKF)',
        ),

        DeclareLaunchArgument(
            'lidar_port',
            default_value=(
                '/dev/serial/by-id/'
                'usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0'
            ),
            description='USB serial port for RPLIDAR A2M8',
        ),

        DeclareLaunchArgument(
            'esp32_port',
            default_value=(
                '/dev/serial/by-id/'
                'usb-1a86_USB_Serial-if00-port0'
            ),
            description='USB serial port for ESP32',
        ),

        # 1. RPLIDAR A2M8
        Node(
            package='sllidar_ros2',
            executable='sllidar_node',
            name='sllidar_node',
            output='screen',
            parameters=[{
                'channel_type': 'serial',
                'serial_port': lidar_port,
                'serial_baudrate': 115200,
                'frame_id': 'laser',
                'inverted': False,
                'angle_compensate': True,
            }],
            # Raw scan; scan_body_filter publishes /scan without the points on the robot body
            remappings=[('scan', 'scan_raw')],
        ),

        # 1b. Drop LiDAR returns that fall on the robot itself (/scan_raw -> /scan)
        ExecuteProcess(
            cmd=['python3', str(home / 'ros2_ws/src/tools/scan_body_filter.py')],
            output='screen',
        ),

        # 2. ESP32 serial reader: encoder data and motor RPM commands
        Node(
            package='custom_odometry',
            executable='serial_reader',
            name='serial_reader',
            output='screen',
            parameters=[{
                'serial_port': esp32_port,
                'serial_baudrate': 115200,
                'serial_timeout': 0.05,
                'rpm_command_topic': '/esp32_rpm_command',
            }],
        ),

        # 3. Wheel odometry: /encoder_ticks -> /odom and odom -> base_link
        Node(
            package='custom_odometry',
            executable='wheel_odometry',
            name='wheel_odometry',
            output='screen',
            parameters=[{
                'wheel_diameter': 0.068,
                'wheel_separation': 0.2297,  # measured with the IMU (was 0.226)
                'encoder_cpr': 1982.0,
                'odom_frame': 'odom',
                'base_frame': 'base_link',
                # With the IMU the EKF owns odom -> base_link
                'publish_tf': PythonExpression(["'", use_imu, "' != 'true'"]),
            }],
        ),

        # 4. Robot TF, including the fixed base_link -> laser joint
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': robot_description,
                'use_sim_time': False,
            }],
        ),

        # 5. Convert /cmd_vel to ESP32 RPM commands
        ExecuteProcess(
            cmd=[
                'python3',
                str(cmd_vel_script),
                '--ros-args',
                '-p',
                'wheel_separation:=0.226',
            ],
            output='screen',
        ),

        # 5b. MPU9250 + Madgwick filter, and EKF fusing /odom with /imu/data
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('mpu9250_driver'),
                'launch', 'imu.launch.py')),
            condition=IfCondition(use_imu),
        ),
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[ekf_params],
            condition=IfCondition(use_imu),
        ),

        # 6. Online asynchronous SLAM (lifecycle node in Jazzy)
        GroupAction(
            condition=IfCondition(use_slam),
            actions=[
                slam_node,
                EmitEvent(
                    event=ChangeState(
                        lifecycle_node_matcher=matches_action(slam_node),
                        transition_id=Transition.TRANSITION_CONFIGURE,
                    ),
                ),
                RegisterEventHandler(
                    OnStateTransition(
                        target_lifecycle_node=slam_node,
                        start_state='configuring',
                        goal_state='inactive',
                        entities=[
                            EmitEvent(
                                event=ChangeState(
                                    lifecycle_node_matcher=matches_action(slam_node),
                                    transition_id=Transition.TRANSITION_ACTIVATE,
                                ),
                            ),
                        ],
                    ),
                ),
            ],
        ),
    ])

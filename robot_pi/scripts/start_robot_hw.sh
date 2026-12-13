#!/bin/bash
# Pi = hardware only: LiDAR, ESP32 (odom + cmd_vel -> RPM), MPU9250 + EKF, robot TF.
# SLAM Toolbox, Nav2 and RViz run on the laptop (~/robot_laptop/start_nav_laptop.sh).
# Log: ~/robot_hw.log
~/stop_robot.sh >/dev/null
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
# On a LAN with the laptop (router 192.168.0.x or the old ICS cable) multicast discovery
# reaches every laptop process, so no static peers.
unset ROS_STATIC_PEERS
setsid nohup ros2 launch robot_slam_bringup robot_slam_bringup.launch.py \
    use_slam:=false use_imu:=true "$@" > ~/robot_hw.log 2>&1 < /dev/null &
echo "hardware stack started (pid $!), peers '${ROS_STATIC_PEERS:-multicast}', log: ~/robot_hw.log"

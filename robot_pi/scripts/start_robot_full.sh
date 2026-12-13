#!/bin/bash
# ALL-ON-PI mode (SLAM + Nav2 on the Pi). Do NOT use together with start_nav on the laptop:
# two SLAM/Nav2 instances fight over /map, the costmaps and flood the Wi-Fi.
# Start Nav2 + SLAM in the background; log: ~/nav2_slam.log
~/stop_robot.sh >/dev/null
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
# Talk to the laptop over Ethernet (ICS 192.168.137.x) when plugged in, else Wi-Fi.
# Same LAN as the laptop (router 192.168.0.x): multicast discovery, no static peers
unset ROS_STATIC_PEERS
setsid nohup ros2 launch robot_slam_bringup nav2_slam.launch.py "$@" > ~/nav2_slam.log 2>&1 < /dev/null &
echo "started (pid $!), peers multicast, log: ~/nav2_slam.log"

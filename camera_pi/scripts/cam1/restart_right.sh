#!/bin/bash
# Restart the right (cam1) side of the stereo hand-raise detector. Log: ~/stereo_right.log
pkill -INT -f "^/usr/bin/python3 /opt/ros/jazzy/bin/ros2 launch stereo_hand_raise"
sleep 4
pkill -KILL -f "^/home/cam1/ros2_ws/install/camera_ros/"
pkill -KILL -f "^/usr/bin/python3 /home/cam1/ros2_ws/install/stereo_hand_raise/"
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
setsid -f nohup ros2 launch stereo_hand_raise right.launch.py threads:=2 "$@" > ~/stereo_right.log 2>&1 < /dev/null
echo "right side restarted, log: ~/stereo_right.log"

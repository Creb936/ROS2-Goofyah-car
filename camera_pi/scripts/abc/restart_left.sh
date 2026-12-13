#!/bin/bash
# Restart the left (abc) side of the stereo hand-raise detector. Log: ~/stereo_left.log
pkill -INT -f "^/usr/bin/python3 /opt/ros/jazzy/bin/ros2 launch stereo_hand_raise"
sleep 4
pkill -KILL -f "^/home/abc/ros2_ws/install/camera_ros/"
pkill -KILL -f "^/usr/bin/python3 /home/abc/ros2_ws/install/stereo_hand_raise/"
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
setsid -f nohup ros2 launch stereo_hand_raise left.launch.py threads:=2 "$@" > ~/stereo_left.log 2>&1 < /dev/null
echo "left side restarted, log: ~/stereo_left.log"

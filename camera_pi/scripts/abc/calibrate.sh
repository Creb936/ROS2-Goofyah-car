#!/bin/bash
# Stereo chessboard calibration on abc (stops the normal left side). cam1 must run
# "~/restart_right.sh detector:=false". Log: ~/stereo_calib.log, result: ~/.ros/stereo_calib.yaml
pkill -INT -f "^/usr/bin/python3 /opt/ros/jazzy/bin/ros2 launch stereo_hand_raise"
sleep 4
pkill -KILL -f "^/home/abc/ros2_ws/install/camera_ros/"
pkill -KILL -f "^/usr/bin/python3 /home/abc/ros2_ws/install/stereo_hand_raise/"
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
setsid -f nohup ros2 launch stereo_hand_raise calibrate.launch.py "$@" > ~/stereo_calib.log 2>&1 < /dev/null
echo "calibration started, log: ~/stereo_calib.log"

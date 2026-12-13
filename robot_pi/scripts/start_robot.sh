#!/bin/bash
# Robot hardware for the laptop setup (SLAM + Nav2 + RViz run on the laptop: start_nav.bat).
# Starts LiDAR, ESP32 (odom + closed-loop wheels), MPU9250 + EKF and the robot TF only.
# All-on-Pi mode (no laptop) is ~/start_robot_full.sh.
exec ~/start_robot_hw.sh "$@"

#!/bin/bash
# Stop the robot Nav2/SLAM stack and every node it started.
PATTERN='[r]os2 launch robot_slam_bringup|[s]llidar_node|[s]erial_reader|[w]heel_odometry|[c]md_vel_to_rpm|[s]can_body_filter|[r]obot_state_publisher|[a]sync_slam_toolbox|[m]pu9250_node|[i]mu_filter_madgwick|[e]kf_node|/opt/ros/jazzy/lib/nav2_|/opt/ros/jazzy/lib/opennav_'
pkill -INT -f "$PATTERN"
for i in $(seq 10); do pgrep -f "$PATTERN" >/dev/null || break; sleep 1; done
pkill -KILL -f "$PATTERN"
# The ESP32 keeps running the last RPM command when serial_reader dies, so send an explicit stop
ESP32_PORT=/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0
if [ -e "$ESP32_PORT" ]; then
    stty -F "$ESP32_PORT" 115200 raw -echo 2>/dev/null
    for i in 1 2 3; do printf "V 0.00 0.00\n" > "$ESP32_PORT"; sleep 0.1; done
fi
pgrep -fa "$PATTERN" || echo "robot stack stopped"

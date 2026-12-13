#!/bin/bash
# Pi Camera Module V2 (IMX219) -> ROS 2: /camera/image_raw (+ /compressed). Log: ~/camera.log
pkill -f "^/home/abc/ros2_ws/install/camera_ros/lib/camera_ros/camera_node"
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
setsid -f nohup ros2 run camera_ros camera_node --ros-args \
    -r __node:=camera -p width:=640 -p height:=480 -p frame_id:=camera_link "$@" \
    > ~/camera.log 2>&1 < /dev/null
echo "camera started, log: ~/camera.log"

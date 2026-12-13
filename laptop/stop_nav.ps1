# Stop every SLAM / Nav2 / RViz process of the robot on this PC (closing the window is not enough:
# on Windows the ROS nodes keep running after their launch process is gone).
$names = 'async_slam_toolbox_node', 'controller_server', 'planner_server', 'smoother_server',
         'behavior_server', 'bt_navigator', 'waypoint_follower', 'velocity_smoother',
         'collision_monitor', 'opennav_docking', 'route_server', 'lifecycle_manager', 'rviz2',
         'component_container_isolated', 'map_server', 'amcl'
$procs = Get-Process -ErrorAction SilentlyContinue | Where-Object { $names -contains $_.ProcessName }
$procs | Stop-Process -Force -ErrorAction SilentlyContinue
# ros2 launch itself runs as python from this project's pixi env
Get-CimInstance Win32_Process -Filter "Name='python.exe'" |
    Where-Object { $_.CommandLine -match 'ros2.*launch|nav2_bringup\.py' } |
    ForEach-Object { Stop-Process -Id $_.ProcessId -Force -ErrorAction SilentlyContinue }
Write-Host "stopped $(@($procs).Count) ROS node processes"

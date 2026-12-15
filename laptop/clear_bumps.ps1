# Clear the obstacles marked by collisions (bump_layer) by hand.
# With hand_goal running: its service /hand_goal/clear_bumps forgets them and empties both Nav2
# costmaps. Without it: the two costmaps are emptied directly (the LiDAR refills them in 1-2 s).
$ErrorActionPreference = 'Stop'
Set-Location $PSScriptRoot
$pixi = "$env:USERPROFILE\.pixi\bin\pixi.exe"
$robotNets = 'TP-Link_AF0A', 'Xế siêu vip pro', 'AETA_212'
$ip = (Get-NetConnectionProfile -ErrorAction SilentlyContinue | Where-Object { $robotNets -contains $_.Name } |
       ForEach-Object { Get-NetIPAddress -AddressFamily IPv4 -InterfaceIndex $_.InterfaceIndex -ErrorAction SilentlyContinue } |
       Where-Object { $_.IPAddress -like '192.168.0.*' } | Select-Object -First 1).IPAddress
if (-not $ip) { throw 'Not on the robot router network.' }
(Get-Content config\fastdds_template.xml) -replace '__IP__', $ip | Set-Content -Encoding UTF8 config\fastdds_robot.xml
$env:FASTDDS_DEFAULT_PROFILES_FILE = "$PSScriptRoot\config\fastdds_robot.xml"
Remove-Item Env:ROS_STATIC_PEERS -ErrorAction SilentlyContinue
$services = & $pixi run ros2 service list
if ($services -contains '/hand_goal/clear_bumps') {
    & $pixi run ros2 service call /hand_goal/clear_bumps std_srvs/srv/Trigger
} else {
    Write-Host 'hand_goal is not running: emptying the Nav2 costmaps directly'
    foreach ($c in 'global', 'local') {
        & $pixi run ros2 service call "/${c}_costmap/clear_entirely_${c}_costmap" nav2_msgs/srv/ClearEntireCostmap '{}'
    }
}

# Laptop side of the robot on native Windows: SLAM Toolbox + Nav2 + RViz2 (pixi / RoboStack Jazzy).
# Start the Pi hardware first (ssh pix@192.168.0.50 '~/start_robot_hw.sh').
#   .\start_nav.ps1            SLAM + Nav2 + RViz
#   .\start_nav.ps1 -NoRviz    without RViz
param([switch]$NoRviz)
$ErrorActionPreference = 'Stop'
Set-Location $PSScriptRoot
$pixi = "$env:USERPROFILE\.pixi\bin\pixi.exe"

# 0) Only one session at a time: two SLAM instances fight over /map and map->odom
& "$PSScriptRoot\stop_nav.ps1"

# 1) Interface on the robot router (Ethernet or Wi-Fi "Xế siêu vip pro")
$robotNets = 'TP-Link_AF0A', 'Xế siêu vip pro'
$ip = (Get-NetConnectionProfile -ErrorAction SilentlyContinue | Where-Object { $robotNets -contains $_.Name } |
       ForEach-Object { Get-NetIPAddress -AddressFamily IPv4 -InterfaceIndex $_.InterfaceIndex -ErrorAction SilentlyContinue } |
       Where-Object { $_.IPAddress -like '192.168.0.*' } | Select-Object -First 1).IPAddress
# AETA_212 (another Wi-Fi) also uses 192.168.0.x: only the robot router's interface is valid
# Fallback: Ethernet cable straight to the Pi with Internet Connection Sharing (192.168.137.x)
if (-not $ip) {
    $ip = (Get-NetIPAddress -AddressFamily IPv4 -ErrorAction SilentlyContinue |
           Where-Object { $_.IPAddress -like '192.168.137.*' } | Select-Object -First 1).IPAddress
}
if (-not $ip) { throw 'Not on the robot router network (192.168.0.x) nor the ICS cable (192.168.137.x).' }
(Get-Content config\fastdds_template.xml) -replace '__IP__', $ip | Set-Content -Encoding UTF8 config\fastdds_robot.xml
$env:FASTDDS_DEFAULT_PROFILES_FILE = "$PSScriptRoot\config\fastdds_robot.xml"
Remove-Item Env:ROS_STATIC_PEERS -ErrorAction SilentlyContinue
Write-Host "robot link: $ip (multicast discovery)"

# 2) Time reference for the Pi (laptop-timesync.service on the Pi follows this clock)
if (-not (Get-NetUDPEndpoint -LocalPort 7600 -ErrorAction SilentlyContinue)) {
    Start-Process -WindowStyle Hidden -FilePath $pixi -ArgumentList 'run', 'python', 'tools\time_server.py'
    Write-Host 'time server started (UDP 7600)'
}

# 3) SLAM + Nav2 + RViz
$rviz = if ($NoRviz) { 'false' } else { 'true' }
# Output stays in this window; every node also writes its own log to %USERPROFILE%\.ros\log
& $pixi run ros2 launch launch\laptop_nav.launch.py "rviz:=$rviz"

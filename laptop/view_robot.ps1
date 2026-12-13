# RViz2 only, for when SLAM + Nav2 run ON THE PI (~/start_robot_full.sh use_imu:=true on pix).
# Do not use together with start_nav.bat (that runs SLAM + Nav2 on this PC).
$ErrorActionPreference = 'Stop'
Set-Location $PSScriptRoot
$pixi = "$env:USERPROFILE\.pixi\bin\pixi.exe"
& "$PSScriptRoot\stop_nav.ps1"          # no SLAM / Nav2 on this PC in this mode
# AETA_212: the robot (pix Wi-Fi) and the laptop (Ethernet) share this router since 2026-12-11
$robotNets = 'TP-Link_AF0A', 'Xế siêu vip pro', 'AETA_212'
$ip = (Get-NetConnectionProfile -ErrorAction SilentlyContinue | Where-Object { $robotNets -contains $_.Name } |
       ForEach-Object { Get-NetIPAddress -AddressFamily IPv4 -InterfaceIndex $_.InterfaceIndex -ErrorAction SilentlyContinue } |
       Where-Object { $_.IPAddress -like '192.168.0.*' } | Select-Object -First 1).IPAddress
if (-not $ip) { throw 'Not on the robot router network.' }
(Get-Content config\fastdds_template.xml) -replace '__IP__', $ip | Set-Content -Encoding UTF8 config\fastdds_robot.xml
$env:FASTDDS_DEFAULT_PROFILES_FILE = "$PSScriptRoot\config\fastdds_robot.xml"
Remove-Item Env:ROS_STATIC_PEERS -ErrorAction SilentlyContinue
# Time reference for the Pi
if (-not (Get-NetUDPEndpoint -LocalPort 7600 -ErrorAction SilentlyContinue)) {
    Start-Process -WindowStyle Hidden -FilePath $pixi -ArgumentList 'run', 'python', 'tools\time_server.py'
}
Write-Host "robot link: $ip - RViz only (SLAM + Nav2 on the Pi)"
& $pixi run rviz2 -d config\robot_nav2.rviz

# RViz2 for the stereo hand-raise detector: annotated detections from abc (left) and cam1 (right).
# On the Pis first:  abc:  ros2 launch stereo_hand_raise left.launch.py
#                    cam1: ros2 launch stereo_hand_raise right.launch.py publish_annotated:=true
# Pass abc's IP: the robot router's DNS answers *.local with a fake address, so names are unreliable.
param([string]$PiIp = '192.168.0.147')
$ErrorActionPreference = 'Stop'
Set-Location $PSScriptRoot
$pixi = "$env:USERPROFILE\.pixi\bin\pixi.exe"
# Use the interface Windows routes to the Pi through; it must be on the Pi's LAN, not the default route
$route = Find-NetRoute -RemoteIPAddress $PiIp | Select-Object -First 2
$ip = $route[0].IPAddress
if (-not $ip -or $route[1].DestinationPrefix -eq '0.0.0.0/0') {
    throw "$PiIp is not on a directly connected network (would go through $ip). Is the Ethernet cable on the robot router?"
}
(Get-Content config\fastdds_template.xml) -replace '__IP__', $ip | Set-Content -Encoding UTF8 config\fastdds_stereo.xml
$env:FASTDDS_DEFAULT_PROFILES_FILE = "$PSScriptRoot\config\fastdds_stereo.xml"
Remove-Item Env:ROS_STATIC_PEERS -ErrorAction SilentlyContinue
Write-Host "Pi $PiIp via $ip"
& $pixi run rviz2 -d config\stereo.rviz

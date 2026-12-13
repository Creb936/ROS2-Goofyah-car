# View the camera of the new Raspberry Pi (dutheanh@raspberrypi) in RViz2.
# On the Pi first:  ~/ros2_jazzy/camera/start_camera.sh   (publishes /camera/image_raw/compressed)
param([string]$PiHost = '192.168.0.189')
$ErrorActionPreference = 'Stop'
Set-Location $PSScriptRoot
$pixi = "$env:USERPROFILE\.pixi\bin\pixi.exe"
# Use the interface Windows routes to the Pi through (Wi-Fi AETA_212 or Ethernet)
$ip = (Find-NetRoute -RemoteIPAddress $PiHost | Select-Object -First 1).IPAddress
if (-not $ip) { throw "No route to $PiHost" }
(Get-Content config\fastdds_template.xml) -replace '__IP__', $ip | Set-Content -Encoding UTF8 config\fastdds_camera.xml
$env:FASTDDS_DEFAULT_PROFILES_FILE = "$PSScriptRoot\config\fastdds_camera.xml"
Remove-Item Env:ROS_STATIC_PEERS -ErrorAction SilentlyContinue
Write-Host "Pi $PiHost via $ip"
& $pixi run rviz2 -d config\camera.rviz
